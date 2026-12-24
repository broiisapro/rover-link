"""The list of quiet session 1: do its sweeps measure what they say they measure?"""

from __future__ import annotations

import csv
import importlib
import json
import re
from pathlib import Path

import pytest
import yaml
from rover_link_harness.sweep import expand_cells, load_matrix

ROOT = Path(__file__).resolve().parents[2]
QUIET = ROOT / "configs" / "sweeps" / "quiet"
LIST = QUIET / "session-1.yaml"
SWEEPS = {path.stem.removeprefix("session-1-"): path for path in QUIET.glob("session-1-*.yaml")}

VIDEO = {"key3", "key1", "low1", "twice", "refresh"}
GOVERNOR = {"loss", "floor", "loss_floor"}
HEARTBEAT = {"hz20", "burst", "hz20_burst"}


def blocks() -> list[dict]:
    return yaml.safe_load(LIST.read_text())["blocks"]


def test_every_condition_compares_its_settings_with_plain_tuned():
    measured = {
        name: {cell.variant or cell.profile for cell in expand_cells(load_matrix(path))}
        for name, path in SWEEPS.items()
    }
    assert measured == {
        "c01": {"tuned"} | VIDEO,
        "c02": {"tuned"} | VIDEO | GOVERNOR,
        "c03": {"baseline", "tuned"} | VIDEO | GOVERNOR | HEARTBEAT,
        "c04": {"tuned"} | VIDEO | GOVERNOR,
    }


def test_a_setting_means_the_same_everywhere():
    seen: dict[str, dict] = {}
    for path in SWEEPS.values():
        matrix = load_matrix(path)
        assert (matrix.duration_s, matrix.warmup_s, len(matrix.conditions)) == (60, 5, 1)
        for variant in matrix.variants:
            assert variant.profile == "tuned"
            assert seen.setdefault(variant.name, variant.params) == variant.params, variant.name
    params = list(seen.values())
    assert all(params.count(entry) == 1 for entry in params), "two names for the same settings"


def test_conditions_are_those_of_the_quick_sweep():
    """The gates name these conditions, so they have to be the same ones."""
    quick = {c.id: c for c in load_matrix(ROOT / "configs/sweeps/quick.yaml").conditions}
    for name, path in SWEEPS.items():
        (condition,) = load_matrix(path).conditions
        assert condition.id.startswith(name)
        assert condition == quick[condition.id]


def node_source(node: str) -> str:
    (path,) = (ROOT / "ros_ws" / "src").glob(f"*/*/{node}.py")
    settings = path.with_name("settings.py")
    return path.read_text() + (settings.read_text() if settings.exists() else "")


def is_declared(node: str, name: str) -> bool:
    source = node_source(node)
    return bool(
        re.search(rf'declare_parameter\(\s*"{name}"', source)
        or re.search(rf"^    {name}: \w+ = ", source, re.MULTILINE)
    )


def test_every_setting_exists_in_its_node():
    """A misspelt one would measure the default under another name."""
    assert not is_declared("encoder_node", "key_int")
    used = {
        (node, name)
        for path in SWEEPS.values()
        for variant in load_matrix(path).variants
        for node, values in variant.params.items()
        for name in values
    }
    for block in blocks():
        for node, body in re.findall(r"'(\w+):\\n  ros__parameters:\\n([^']*)'", str(block)):
            used |= {(node, name) for name in re.findall(r"(\w+):", body)}
    assert len(used) == 9
    assert [setting for setting in sorted(used) if not is_declared(*setting)] == []


def test_tuned_has_the_options_off():
    """Plain tuned is what gradual refresh is compared with."""
    assert 'declare_parameter("intra_refresh", False)' in node_source("encoder_node")
    assert 'declare_parameter("heartbeat_burst", False)' in node_source("heartbeat_node")
    for name in ("loss_aware", "science_floor"):
        assert f"{name}: bool = False" in node_source("governor_node")


def test_the_list_runs_every_sweep_three_times_and_the_check_of_each_heartbeat_setting():
    by_name = {block["name"]: block for block in blocks()}
    for name, path in SWEEPS.items():
        assert by_name[name] == {
            "name": name,
            "sweep": path.relative_to(ROOT).as_posix(),
            "reps": 3,
        }
    variants = {v.name: v.params for v in load_matrix(SWEEPS["c03"]).variants}
    for name in HEARTBEAT:
        command = by_name[f"bypass-{name}".replace("_", "-")]["command"]
        text = re.search(r"printf '([^']*)'", command)[1].replace("\\n", "\n")
        assert yaml.safe_load(text) == {
            node: {"ros__parameters": values} for node, values in variants[name].items()
        }
        (file,) = re.findall(r"> (runs/\S+\.yaml)", command)
        assert f"RL_PARAMS_OVERRIDE=/{file} " in command
    # The last block reads what the others wrote, and is made again when they change.
    assert blocks()[-1]["name"] == "details"
    sweeps = [block["name"] for block in blocks() if "sweep" in block]
    assert blocks()[-1]["reads"] == sweeps


@pytest.fixture
def details(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    return importlib.import_module("quiet_session_details")


def write_cell(root: Path, rep: int, frames: list[dict], science: int = 0, setting="tuned") -> Path:
    """One finished cell of the block c04, measured from 100 to 200 ns."""
    folder = root / "c04" / "c04_l5_d100_r800" / setting.replace(":", "--") / f"rep{rep:02}"
    for side in ("rover", "base"):
        (folder / side).mkdir(parents=True)
    condition = {"condition_id": "c04_l5_d100_r800", "rep": rep}
    condition["profile"], _, variant = setting.partition(":")
    condition["variant"] = variant or None
    condition |= {"t_warm_ns": 100, "t_end_ns": 200}
    (folder / "condition.json").write_text(json.dumps(condition))
    (folder / "host_stats.json").write_text(
        json.dumps({"load_avg_samples": [2.5, 9.0], "load_avg_max": 9.0})
    )
    (folder / "rover" / "video_tx.jsonl").write_text("\n".join(map(json.dumps, frames)))
    samples = [{"seq": n, "t_sent_ns": 50 if n == 0 else 150} for n in range(science + 1)]
    samples.append(samples[-1])  # a duplicate
    (folder / "base" / "science_rx.jsonl").write_text("\n".join(map(json.dumps, samples)))
    for side, restarts in (("rover", rep - 1), ("base", 1)):
        events = [{"event": "session_lost", "t_ns": 20}]
        events += [{"event": "router_restarted", "t_ns": 30}] * restarts
        text = "".join(json.dumps(event) + "\n" for event in events)
        (folder / side / "zenoh_events.jsonl").write_text(text)
    return folder


def frame(seq: int, t_sent_ns: int, kbps: int, captured: int | None = None) -> dict:
    """A line of video_tx.jsonl. The second copy of a frame has the same capture time."""
    captured = t_sent_ns - 5 if captured is None else captured
    line = {"frame_seq": seq, "t_capture_ns": captured, "t_sent_ns": t_sent_ns}
    return line | {"bitrate_kbps": kbps, "stream": "full"}


def write_summary(root: Path, rows: list[dict]) -> None:
    key = {"condition_id": "c04_l5_d100_r800", "profile": "tuned"}
    rows = [key | {"rep": rep} | row for rep, row in enumerate(rows, 1)]
    with open(root / "c04" / "summary.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def table(root: Path, name: str) -> list[dict]:
    with open(root / "details" / name) as handle:
        return list(csv.DictReader(handle))


def test_details(details, tmp_path, capsys):
    def cell(rep: int, stall: float, low_frames: int, science: int, setting="tuned"):
        rates = [300] * low_frames + [400, *[800] * 9][: 10 - low_frames]
        # One frame and one sample from the warm-up, which must not count.
        frames = [frame(1, 50, 100)]
        frames += [frame(2 + i, 100 + i, rate) for i, rate in enumerate(rates)]
        write_cell(tmp_path, rep, frames, science, setting)
        return {
            "rep": rep,
            "profile": setting,
            "video_stall_pct": stall,
            "teleop_p95_ms": "",
            "failsafe_trips": rep - 1,
            "contended": rep == 3,
        }

    rows = [
        cell(1, 40, 0, 5),
        cell(2, 10, 5, 7),
        cell(3, 20, 10, 9),
        cell(1, 5, 1, 3, "tuned:low1"),
    ]
    write_summary(tmp_path, rows)

    details.main([str(tmp_path)])

    cells = table(tmp_path, "cells.csv")
    assert [(c["profile"], c["rep"]) for c in cells][:3] == [("tuned", str(n)) for n in (1, 2, 3)]
    second = cells[1]
    assert (second["video_low_300_pct"], second["video_low_400_pct"]) == ("50.0", "60.0")
    assert second["science_arrived"] == "7"
    assert [c["router_restarts"] for c in cells[:3]] == ["1", "2", "3"]
    assert (second["load_before"], second["load_max"]) == ("2.5", "9.0")
    assert second["video_stall_pct"] == "10"

    tuned, low1 = table(tmp_path, "medians.csv")
    assert (tuned["profile"], tuned["reps"], tuned["contended"]) == ("tuned", "3", "1")
    # The third repeat was contended, so it does not count.
    assert tuned["reps_counted"] == "2"
    assert float(tuned["video_stall_pct"]) == 25
    # The rule for the failsafe is about every repeat that counts, and a tie about their spread.
    assert float(tuned["failsafe_trips_max"]) == 1
    assert (float(tuned["video_stall_pct_min"]), float(tuned["video_stall_pct_max"])) == (10, 40)
    # An undelivered p95 is no number, and must not disappear in a median of the others.
    assert tuned["teleop_p95_ms"] == ""
    assert low1["reps"] == "1"
    assert "4 cells" in capsys.readouterr().out


def test_details_counts_a_frame_that_was_sent_twice_once(details, tmp_path):
    frames = [
        # Sent before the measured time; only its copy is in it.
        frame(1, 99, 300),
        frame(1, 101, 300, captured=94),
        frame(2, 110, 300),
        frame(3, 115, 800),
        frame(2, 118, 300, captured=105),
        frame(4, 120, 800),
        frame(5, 130, 800),
    ]
    write_cell(tmp_path, 1, frames)
    write_summary(tmp_path, [{"contended": False}])
    details.main([str(tmp_path)])
    (cell,) = table(tmp_path, "cells.csv")
    assert cell["video_low_300_pct"] == "25.0"
    assert cell["video_median_kbps"] == "800.0"


def test_details_keeps_the_frames_after_a_restart_of_the_encoder(details, tmp_path):
    """The numbers start from 1 again, and thumbnails have numbers of their own."""
    frames = [frame(1, 110, 800), frame(2, 120, 800), frame(3, 130, 800)]
    frames += [frame(1, 150, 300), frame(2, 160, 300), frame(2, 162, 300, captured=155)]
    frames += [frame(3, 170, 800) | {"stream": "thumbnail", "bitrate_kbps": 50}]
    frames += [frame(3, 170, 800), frame(4, 180, 800), frame(5, 190, 800)]
    write_cell(tmp_path, 1, frames)
    write_summary(tmp_path, [{"contended": False}])
    details.main([str(tmp_path)])
    (cell,) = table(tmp_path, "cells.csv")
    # 3 of 9 frames: two after the restart, and the thumbnail.
    assert cell["video_low_300_pct"] == "33.3"


@pytest.mark.parametrize(
    "name", ["rover/video_tx.jsonl", "base/science_rx.jsonl", "base/zenoh_events.jsonl"]
)
def test_details_reads_a_log_whose_last_line_is_half_written(details, tmp_path, name):
    """A node that is killed leaves such a line behind."""
    folder = write_cell(tmp_path, 1, [frame(1, 110, 300), frame(2, 120, 800)], science=3)
    write_summary(tmp_path, [{"contended": False}])
    with open(folder / name, "a") as handle:
        handle.write('\n{"frame_seq":3,"t_sen')

    details.main([str(tmp_path)])

    (cell,) = table(tmp_path, "cells.csv")
    assert cell["video_low_300_pct"] == "50.0"
    assert (cell["science_arrived"], cell["router_restarts"]) == ("3", "1")


def test_medians_leave_contended_repeats_out(details, tmp_path):
    rows = []
    for rep, (stall, contended) in enumerate([(30, False), (55, True), (60, True)], 1):
        write_cell(tmp_path, rep, [frame(1, 110, 300)])
        rows.append({"video_stall_pct": stall, "contended": contended})
    write_summary(tmp_path, rows)
    details.main([str(tmp_path)])
    (row,) = table(tmp_path, "medians.csv")
    names = ("video_stall_pct", "video_stall_pct_min", "video_stall_pct_max")
    assert [float(row[name]) for name in names] == [30, 30, 30]
    assert (row["reps"], row["contended"], row["reps_counted"]) == ("3", "2", "1")
    assert len(table(tmp_path, "cells.csv")) == 3


def test_a_median_of_no_repeats_is_not_a_number(details, tmp_path):
    write_cell(tmp_path, 1, [frame(1, 110, 300)])
    write_summary(tmp_path, [{"video_stall_pct": 55, "contended": True}])
    details.main([str(tmp_path)])
    (row,) = table(tmp_path, "medians.csv")
    assert (row["reps"], row["reps_counted"]) == ("1", "0")
    for name in ("video_stall_pct", "load_max", "router_restarts"):
        assert {row[name], row[f"{name}_min"], row[f"{name}_max"]} == {"none"}


def test_details_without_results_is_an_error(details, tmp_path):
    with pytest.raises(SystemExit, match="no results"):
        details.main([str(tmp_path)])
