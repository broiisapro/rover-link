"""``rover-link traces fetch``: put the pinned traces into ``data/traces``.

Nothing is kept unless its SHA-256 matches the manifest. ``--offline`` uses
only the committed sample and the generated traces, so it needs no network.
"""

from __future__ import annotations

import http.client
import io
import os
import urllib.request
import zipfile
from collections.abc import Callable
from pathlib import Path

from rover_link_harness.traces.manifest import (
    REPO_ROOT,
    Manifest,
    SyntheticTrace,
    Trace,
    load_manifest,
    sha256_bytes,
)
from rover_link_harness.traces.synthetic import generate

DATA_DIR = REPO_ROOT / "data" / "traces"
TIMEOUT_S = 60

Download = Callable[[str], bytes]


class TraceError(Exception):
    """A trace that can't be used, with the reason."""


def download_url(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=TIMEOUT_S) as response:
        return response.read()


def _verified(path: Path, sha256: str) -> bool:
    return path.is_file() and sha256_bytes(path.read_bytes()) == sha256


def _check(data: bytes, sha256: str, what: str = "") -> None:
    actual = sha256_bytes(data)
    if actual != sha256:
        raise TraceError(f"{what}SHA-256 mismatch: expected {sha256}, got {actual}")


def _from_web(trace: Trace, download: Download) -> bytes:
    data = download(trace.url)
    if trace.member is None:
        return data
    _check(data, trace.archive_sha256, "archive ")
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        try:
            return archive.read(trace.member)
        except KeyError as exc:
            raise TraceError(f"{trace.member} is not in the archive") from exc


def _obtain(entry: Trace | SyntheticTrace, offline: bool, download: Download) -> bytes:
    if isinstance(entry, SyntheticTrace):
        return generate(entry.seed, entry.duration_s, entry.outages)
    if offline:
        return entry.sample_path.read_bytes()
    return _from_web(entry, download)


def _store(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    partial = path.with_name(path.name + ".part")
    partial.write_bytes(data)
    os.replace(partial, path)


def _once(download: Download) -> Download:
    """Ask for each address once in a run, even if it fails: six traces share an archive."""
    seen: dict[str, bytes | Exception] = {}

    def cached(url: str) -> bytes:
        if url not in seen:
            try:
                seen[url] = download(url)
            except (OSError, http.client.HTTPException) as exc:
                seen[url] = exc
        found = seen[url]
        if isinstance(found, Exception):
            raise TraceError(f"download failed: {found!r}") from found
        return found

    return cached


def locate(entry: Trace | SyntheticTrace, data_dir: Path | str = DATA_DIR) -> Path:
    """The verified local file of a trace, or an error saying how to get it."""
    path = Path(data_dir) / entry.filename
    if not _verified(path, entry.sha256):
        raise FileNotFoundError(f"{entry.id}: no verified file; run `rover-link traces fetch`")
    return path


def main(
    offline: bool = False,
    *,
    data_dir: Path | str = DATA_DIR,
    manifest: Manifest | None = None,
    download: Download = download_url,
) -> int:
    manifest = manifest or load_manifest()
    download = _once(download)
    entries = [
        entry
        for entry in manifest.entries
        if not offline or isinstance(entry, SyntheticTrace) or entry.sample
    ]
    verified = 0
    for entry in entries:
        path = Path(data_dir) / entry.filename
        try:
            if not _verified(path, entry.sha256):
                data = _obtain(entry, offline, download)
                _check(data, entry.sha256)
                _store(path, data)
        except (TraceError, OSError, zipfile.BadZipFile) as exc:
            print(f"ERROR: {entry.id}: {exc}")
            continue
        verified += 1

    if verified != len(entries):
        print(f"TRACES FAILED: {verified}/{len(entries)} verified")
        return 1
    if offline:
        print("TRACES OK (offline): sample + synthetic")
    else:
        print(f"TRACES OK: {verified}/{len(entries)} verified")
    return 0
