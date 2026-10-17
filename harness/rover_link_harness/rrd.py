"""Rerun recording checks (FR-1.21).

``REQUIRED_ENTITIES`` is the contract between the dashboard node and the
released recording: ``rover-link rrd-check <file>`` opens the file with the
pinned rerun-sdk and fails when any of the 12 entity paths (or a child of it)
has no data.

Entity presence is checked with the SDK's chunk reader
(``rerun.chunk.RrdReader``), which reads the recording's footers; the command
therefore also fails when the file is truncated or unreadable.
"""

from __future__ import annotations

from collections.abc import Iterable
from pathlib import Path

REQUIRED_ENTITIES: tuple[str, ...] = (
    "/rover/trajectory",
    "/rover/pose",
    "/link/rtt_ms",
    "/link/loss_pct",
    "/link/rx_kbps",
    "/link/rssi_dbm",
    "/classes/rx_hz",
    "/video/bitrate/target_kbps",
    "/video/bitrate/actual_kbps",
    "/video/decoded",
    "/video/stall",
    "/rover/estop_state",
)


def _is_internal(entity_path: str) -> bool:
    return any(part.startswith("__") for part in entity_path.split("/"))


def entity_paths(file: str | Path) -> list[str]:
    """Sorted entity paths that hold data in the recording's first store.

    Chunks for Rerun's own ``/__properties``-style entities are excluded, and
    so are empty (row-less) chunks.
    """
    from rerun.chunk import RrdReader

    reader = RrdReader(file)
    paths = {
        chunk.entity_path
        for chunk in reader.stream()
        if not chunk.is_empty and not _is_internal(chunk.entity_path)
    }
    return sorted(paths)


def missing_entities(present_paths: Iterable[str]) -> list[str]:
    """Required entities with no data, directly or in a child entity."""
    present = set(present_paths)
    missing = []
    for required in REQUIRED_ENTITIES:
        prefix = f"{required}/"
        if any(path == required or path.startswith(prefix) for path in present):
            continue
        missing.append(required)
    return missing


def main(file: str) -> int:
    """List the recording's entity paths and check the required ones."""
    path = Path(file)
    if not path.is_file():
        raise FileNotFoundError(f"recording not found: {file}")

    present = entity_paths(path)
    print(f"RRD entities ({len(present)}):")
    for entity_path in present:
        print(entity_path)

    missing = missing_entities(present)
    if missing:
        print(
            f"RRD CHECK FAILED: missing {len(missing)}/{len(REQUIRED_ENTITIES)} "
            f"entities: {', '.join(missing)}"
        )
        return 1
    print(f"RRD CHECK PASSED: {len(REQUIRED_ENTITIES)}/{len(REQUIRED_ENTITIES)} entities")
    return 0
