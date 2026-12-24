"""The trace manifest: pinned files, licences, and what may be in git."""

import hashlib
import subprocess
from collections import Counter

import numpy as np
import pytest
from pydantic import ValidationError
from rover_link_harness.traces.manifest import (
    REPO_ROOT,
    SAMPLE_DIR,
    UNCONFIRMED,
    Manifest,
    load_manifest,
    sha256_bytes,
)
from rover_link_harness.traces.synthetic import generate

MANIFEST = load_manifest()
SYNTHETIC_IDS = [entry.id for entry in MANIFEST.synthetic]
SAMPLES = [trace for trace in MANIFEST.traces if trace.sample]


def as_dict() -> dict:
    return MANIFEST.model_dump(mode="json", exclude_none=True)


def tracked_files() -> list[str]:
    result = subprocess.run(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
        cwd=REPO_ROOT,
        capture_output=True,
        check=True,
    )
    return [name for name in result.stdout.decode().split("\0") if name]


def test_mobility_is_the_folder_the_trace_came_from():
    """The files don't say how the phone moved; only the archive's folders do."""
    raca = [trace for trace in MANIFEST.traces if trace.kind == "raca4g"]
    assert raca and all(trace.member.split("/")[1] == trace.mobility for trace in raca)


def test_enough_traces_from_each_source():
    kinds = Counter(trace.kind for trace in MANIFEST.traces)
    assert kinds["mahimahi"] >= 6
    assert kinds["raca4g"] >= 6
    raca_modes = {trace.mobility for trace in MANIFEST.traces if trace.kind == "raca4g"}
    assert {"static", "pedestrian", "car", "train"} <= raca_modes


def test_each_recording_is_listed_once():
    hashes = [entry.sha256 for entry in MANIFEST.entries]
    assert len(set(hashes)) == len(hashes)
    # The -short files are cut out of the -driving files.
    assert not [trace.id for trace in MANIFEST.traces if "-short" in trace.url]


def test_downloads_are_pinned_to_one_version():
    for trace in MANIFEST.traces:
        assert "/master/" not in trace.url and "/main/" not in trace.url, trace.id


def test_every_trace_names_its_licence_and_source():
    for trace in MANIFEST.traces:
        assert trace.license in {UNCONFIRMED, "CC-BY-4.0"}, trace.id
        assert "20" in trace.attribution, trace.id
        assert trace.kind == "raca4g" or trace.license == UNCONFIRMED, trace.id


def test_unconfirmed_traces_are_not_in_git():
    pinned = {t.sha256: t.id for t in MANIFEST.traces if t.license == UNCONFIRMED}
    assert pinned
    for name in tracked_files():
        path = REPO_ROOT / name
        if not path.is_file():
            continue
        assert path.suffix not in {".up", ".down"}, f"{name} looks like a Mahimahi trace"
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        assert digest not in pinned, f"{name} is {pinned.get(digest)}, licence unconfirmed"


@pytest.mark.parametrize("trace", SAMPLES, ids=lambda trace: trace.id)
def test_committed_sample_is_the_pinned_file(trace):
    assert trace.license == "CC-BY-4.0"
    assert sha256_bytes(trace.sample_path.read_bytes()) == trace.sha256


def test_sample_folder_is_small_and_fully_listed():
    files = [path for path in SAMPLE_DIR.rglob("*") if path.is_file()]
    assert {path for path in files} == {trace.sample_path for trace in SAMPLES}
    assert sum(path.stat().st_size for path in files) <= 2 * 1024 * 1024


@pytest.mark.parametrize("trace_id", SYNTHETIC_IDS)
def test_synthetic_trace_matches_its_pin(trace_id):
    entry = MANIFEST.get(trace_id)
    data = generate(entry.seed, entry.duration_s, entry.outages)
    assert sha256_bytes(data) == entry.sha256


@pytest.mark.parametrize("trace_id", SYNTHETIC_IDS)
def test_synthetic_trace_has_outages_only_when_asked(trace_id):
    entry = MANIFEST.get(trace_id)
    stamps = np.array(generate(entry.seed, entry.duration_s, entry.outages).split(), dtype=int)
    assert (np.diff(stamps) >= 0).all()
    assert stamps[-1] == entry.duration_s * 1000
    longest_gap_ms = int(np.diff(stamps).max())
    # The slowest rate, 400 kbit/s, sends one 1500-byte packet every 30 ms.
    assert longest_gap_ms >= 1000 if entry.outages else longest_gap_ms <= 30


def test_synthetic_seed_changes_the_trace():
    assert generate(1, 10, True) == generate(1, 10, True)
    assert generate(1, 10, True) != generate(2, 10, True)


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"sha256": "abc"}, "sha256"),
        ({"url": "http://example.org/x"}, "url"),
        ({"license": UNCONFIRMED}, "licence"),
        ({"member": None}, "member"),
        ({"speed": 3}, "speed"),
        ({"id": "att-lte-driving-down"}, "more than once"),
    ],
)
def test_bad_entries_are_refused(change, message):
    data = as_dict()
    entry = next(trace for trace in data["traces"] if trace["kind"] == "raca4g")
    entry.update(change)
    with pytest.raises(ValidationError, match=message):
        Manifest.model_validate(data)


def test_unknown_id_is_an_error():
    with pytest.raises(KeyError, match="no trace 'nope'"):
        MANIFEST.get("nope")
