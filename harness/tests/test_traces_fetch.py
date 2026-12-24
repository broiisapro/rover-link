"""``traces fetch``: every file is checked, and nothing here uses the network."""

import http.client
import io
import zipfile

import pytest
from rover_link_harness.traces import fetch
from rover_link_harness.traces.manifest import Manifest, load_manifest, sha256_bytes

GOOD = b"0\n5\n100\n"
CSV = b"Timestamp,DL_bitrate\nnow,1\n"


def zip_of(files: dict[str, bytes]) -> bytes:
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w") as archive:
        for name, data in files.items():
            archive.writestr(name, data)
    return buffer.getvalue()


ARCHIVE = zip_of({"Dataset/car/a.csv": CSV})


def manifest(**changes) -> Manifest:
    plain = {
        "id": "plain",
        "kind": "mahimahi",
        "url": "https://example.org/plain.down",
        "sha256": sha256_bytes(GOOD),
        "license": "unconfirmed",
        "attribution": "someone",
        "mobility": "driving",
    }
    zipped = {
        "id": "zipped",
        "kind": "raca4g",
        "url": "https://example.org/all.zip",
        "archive_sha256": sha256_bytes(ARCHIVE),
        "member": "Dataset/car/a.csv",
        "sha256": sha256_bytes(CSV),
        "license": "CC-BY-4.0",
        "attribution": "someone",
        "mobility": "car",
    }
    second = {**zipped, "id": "zipped-again"}
    zipped.update(changes)
    return Manifest.model_validate({"traces": [plain, zipped, second], "synthetic": []})


class FakeWeb:
    def __init__(self, **bodies: bytes) -> None:
        self.bodies = {"plain.down": GOOD, "all.zip": ARCHIVE, **bodies}
        self.asked: list[str] = []

    def __call__(self, url: str) -> bytes:
        self.asked.append(url)
        body = self.bodies[url.rsplit("/", 1)[1]]
        if isinstance(body, Exception):
            raise body
        return body


def refuse(url: str) -> bytes:
    raise AssertionError(f"the network was used: {url}")


def test_downloads_unpacks_and_verifies(tmp_path, capsys):
    web = FakeWeb()
    assert fetch.main(False, data_dir=tmp_path, manifest=manifest(), download=web) == 0
    assert capsys.readouterr().out.splitlines()[-1] == "TRACES OK: 3/3 verified"
    assert (tmp_path / "plain.down").read_bytes() == GOOD
    assert (tmp_path / "zipped.csv").read_bytes() == CSV
    assert len(web.asked) == 2, "one archive is downloaded once"


def test_files_already_there_are_checked_not_downloaded(tmp_path, capsys):
    fetch.main(False, data_dir=tmp_path, manifest=manifest(), download=FakeWeb())
    assert fetch.main(False, data_dir=tmp_path, manifest=manifest(), download=refuse) == 0
    assert "TRACES OK: 3/3 verified" in capsys.readouterr().out


def test_a_damaged_file_is_downloaded_again(tmp_path):
    (tmp_path / "plain.down").write_bytes(b"damaged")
    assert fetch.main(False, data_dir=tmp_path, manifest=manifest(), download=FakeWeb()) == 0
    assert (tmp_path / "plain.down").read_bytes() == GOOD


def test_sha_mismatch_fails(tmp_path, capsys):
    web = FakeWeb(**{"plain.down": GOOD + b"101\n"})
    assert fetch.main(False, data_dir=tmp_path, manifest=manifest(), download=web) == 1
    out = capsys.readouterr().out
    assert "ERROR: plain: SHA-256 mismatch" in out
    assert "TRACES FAILED: 2/3 verified" in out
    assert "TRACES OK" not in out
    assert not (tmp_path / "plain.down").exists(), "a file that fails the check is not kept"


def test_archive_and_member_are_both_checked(tmp_path, capsys):
    changed = FakeWeb(**{"all.zip": zip_of({"Dataset/car/a.csv": CSV, "extra": b"x"})})
    assert fetch.main(False, data_dir=tmp_path, manifest=manifest(), download=changed) == 1
    assert "zipped: archive SHA-256 mismatch" in capsys.readouterr().out

    wrong = manifest(sha256="0" * 64)
    assert fetch.main(False, data_dir=tmp_path, manifest=wrong, download=FakeWeb()) == 1
    assert "zipped: SHA-256 mismatch" in capsys.readouterr().out


def test_missing_member_and_network_error_are_reported(tmp_path, capsys):
    web = FakeWeb(**{"plain.down": OSError("no route")})
    broken = manifest(member="Dataset/car/other.csv")
    assert fetch.main(False, data_dir=tmp_path, manifest=broken, download=web) == 1
    out = capsys.readouterr().out
    assert "ERROR: plain: download failed: OSError('no route')" in out
    assert "ERROR: zipped: Dataset/car/other.csv is not in the archive" in out
    assert "TRACES FAILED: 1/3 verified" in out


def test_a_cut_off_download_is_reported_and_asked_for_once(tmp_path, capsys):
    web = FakeWeb(**{"all.zip": http.client.IncompleteRead(b"half", 100)})
    assert fetch.main(False, data_dir=tmp_path, manifest=manifest(), download=web) == 1
    out = capsys.readouterr().out
    assert "ERROR: zipped: download failed: IncompleteRead" in out
    assert "ERROR: zipped-again: download failed: IncompleteRead" in out
    assert "TRACES FAILED: 1/3 verified" in out
    assert len(web.asked) == 2


def test_offline_uses_sample(tmp_path, capsys):
    assert fetch.main(True, data_dir=tmp_path, download=refuse) == 0
    out = capsys.readouterr().out.splitlines()
    assert out[-1] == "TRACES OK (offline): sample + synthetic"

    full = load_manifest()
    expected = [entry for entry in full.synthetic] + [t for t in full.traces if t.sample]
    assert {path.name for path in tmp_path.iterdir()} == {entry.filename for entry in expected}
    for entry in expected:
        assert sha256_bytes((tmp_path / entry.filename).read_bytes()) == entry.sha256


def test_locate_checks_the_file(tmp_path):
    entry = manifest().get("plain")
    with pytest.raises(FileNotFoundError, match="traces fetch"):
        fetch.locate(entry, data_dir=tmp_path)
    (tmp_path / "plain.down").write_bytes(b"damaged")
    with pytest.raises(FileNotFoundError, match="traces fetch"):
        fetch.locate(entry, data_dir=tmp_path)
    (tmp_path / "plain.down").write_bytes(GOOD)
    assert fetch.locate(entry, data_dir=tmp_path) == tmp_path / "plain.down"
