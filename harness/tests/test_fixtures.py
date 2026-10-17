import json
import subprocess
import sys
from pathlib import Path

import pytest
from rover_link_harness.schemas import STREAMS, SUMMARY_COLUMNS, ConditionJson

FIXTURES = Path(__file__).resolve().parent / "fixtures"
CELL = FIXTURES / "cell_known"
GENERATOR = FIXTURES / "make_cell_known.py"

SIDES = {
    "rover": {
        "teleop_rx.jsonl",
        "heartbeat_rx.jsonl",
        "telemetry_tx.jsonl",
        "science_tx.jsonl",
        "video_tx.jsonl",
        "bitrate.jsonl",
        "link_quality.jsonl",
        "estop_events.jsonl",
        "zenoh_events.jsonl",
    },
    "base": {
        "teleop_tx.jsonl",
        "telemetry_rx.jsonl",
        "science_rx.jsonl",
        "video_rx.jsonl",
        "link_quality.jsonl",
        "zenoh_events.jsonl",
    },
}


def test_streams_are_laid_out_per_side() -> None:
    assert set(SIDES["rover"]) | set(SIDES["base"]) == set(STREAMS)
    for side, names in SIDES.items():
        assert {path.name for path in (CELL / side).iterdir()} == names


@pytest.mark.parametrize(("side", "name"), [(side, name) for side in SIDES for name in SIDES[side]])
def test_stream_lines_validate(side: str, name: str) -> None:
    model = STREAMS[name]
    lines = (CELL / side / name).read_text().splitlines()

    for line in lines:
        assert line.strip()
        model.model_validate_json(line)


def test_condition_json_validates() -> None:
    ConditionJson.model_validate_json((CELL / "condition.json").read_text())


def test_expected_keys_are_summary_columns_or_derivation() -> None:
    expected = json.loads((CELL / "expected.json").read_text())

    assert set(expected) <= set(SUMMARY_COLUMNS) | {"_derivation"}
    assert isinstance(expected["_derivation"], dict)


def test_generator_reproduces_identical_bytes(tmp_path: Path) -> None:
    subprocess.run(
        [sys.executable, str(GENERATOR), "--out", str(tmp_path)],
        check=True,
        capture_output=True,
    )

    committed = {
        path.relative_to(CELL): path.read_bytes() for path in CELL.rglob("*") if path.is_file()
    }
    generated = {
        path.relative_to(tmp_path): path.read_bytes()
        for path in tmp_path.rglob("*")
        if path.is_file()
    }

    assert generated.keys() == committed.keys()
    for relative_path, content in committed.items():
        assert generated[relative_path] == content, relative_path


def test_tc_fixtures_are_json_lists() -> None:
    paths = sorted((FIXTURES / "tc").glob("*.json"))

    assert paths
    for path in paths:
        assert isinstance(json.loads(path.read_text()), list), path.name
