"""What an outage of one radio does to video and teleop (``summary_phase2.csv``)."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import pandas as pd
import pytest
from rover_link_harness import analysis
from rover_link_harness.failover import (
    FAILOVER_COLUMNS,
    INTERFACE_BYTES,
    sampler_command,
    summarize_failover,
)
from rover_link_harness.metrics import summarize_cell
from rover_link_harness.schemas import ConditionJson, ConditionParams, NetworkEvent
from rover_link_harness.sweep import EVENTS_FILE

S = 1_000_000_000
MS = 1_000_000
WARM = 1_000 * S  # measuring starts here; every time below is seconds after it
FPS = 15


def at(seconds: float) -> int:
    return WARM + round(seconds * S)


class Cell:
    """A made-up 40 s cell: radio24 is out from 10 s to 25 s.

    Thumbnails show from 11.2 s and full video again from 26.5 s. Teleop takes
    40 ms, and 44 ms during the outage.
    """

    def __init__(self, folder: Path) -> None:
        self.folder = folder
        link = ConditionParams(loss_pct=0, loss_model="bernoulli", delay_ms=5, jitter_ms=0)
        self.condition = ConditionJson(
            condition_id="outage",
            profile="tuned-dual",
            rep=1,
            params=link,
            readback={"rover": {}, "base": {}},
            t_start_ns=WARM - 5 * S,
            t_warm_ns=WARM,
            t_end_ns=at(40),
            backend="netem",
            git_sha="x",
            image_id="x",
            seed=42,
            networks={"radio900": link, "radio24": link},
            events=[
                NetworkEvent(t_s=10, network="radio24", action="blackout"),
                NetworkEvent(t_s=25, network="radio24", action="restore"),
            ],
        )
        self.events = [self.event(10, "blackout"), self.event(25, "restore")]
        self.full = [i / FPS for i in range(40 * FPS) if i / FPS < 10 or i / FPS >= 26.5]
        self.thumbs = [11.2 + i / 5 for i in range(74)]  # until 25.8 s
        self.teleop = [(i, i / 20, 0.044 if 10 <= i / 20 < 25 else 0.040) for i in range(40 * 20)]
        self.copies: list[tuple[int, float, float]] = []
        # Video bytes per second, and the part of them that goes over radio900.
        self.video = [20_000 + 10_000 * (t * 7 % 5) for t in range(-5, 43)]
        self.small_sent = self.thumbs
        self.leak = 0.0
        self.cap = math.inf  # bytes per second that radio900 lets through

    def event(self, t: float, action: str, took: float = 0.3) -> dict:
        return {
            "t_s": t,
            "network": "radio24",
            "action": action,
            "t_begin_ns": at(t),
            "t_done_ns": at(t + took),
        }

    def write(self) -> Path:
        def jsonl(name, records):
            path = self.folder / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("".join(json.dumps(record) + "\n" for record in records))

        def frame(seq, t, stream):
            return {
                "frame_seq": seq,
                "t_recv_ns": at(t),
                "t_decoded_ns": at(t),
                "decode_ok": True,
                "displayable": True,
                "keyframe": False,
                "stream": stream,
            }

        # The warm-up has used the first 75 numbers; thumbnails start at 0.
        frames = [frame(i, t, "full") for i, t in enumerate(self.full, start=5 * FPS)]
        frames += [frame(i, t, "thumbnail") for i, t in enumerate(self.thumbs)]
        jsonl("base/video_rx.jsonl", sorted(frames, key=lambda f: f["t_recv_ns"]))
        jsonl("base/teleop_tx.jsonl", [{"seq": n, "t_sent_ns": at(t)} for n, t, _ in self.teleop])
        jsonl(
            "rover/teleop_rx.jsonl",
            [
                {"seq": n, "t_sent_ns": at(t), "t_recv_ns": at(t + d), "stale": False}
                for n, t, d in [*self.teleop, *self.copies]
            ],
        )
        # The counters start anywhere, and both radios carry more than video:
        # about 7.7 kB/s of small messages, and a science sample a second.
        sent = {"radio900": 5_000.0, "radio24": 900_000.0}
        samples, frames = [], []
        for n, size in enumerate(self.video):
            samples.append({"t_ns": at(n - 5), **{radio: int(b) for radio, b in sent.items()}})
            control = 7_700 + 150 * (n % 4 - 1.5) + self.leak * size
            sent["radio900"] += min(control, self.cap)
            sent["radio24"] += 34_000 + (1 - self.leak) * size
            frames += [
                {
                    "frame_seq": len(frames) + i,
                    "t_capture_ns": at(n - 5 + i / FPS),
                    "t_sent_ns": at(n - 5 + (i + 0.5) / FPS),
                    "bytes": size // FPS,
                    "keyframe": False,
                    "bitrate_kbps": 300,
                    "codec": "h264",
                }
                for i in range(FPS)
            ]
        frames += [
            {
                "frame_seq": i,
                "t_capture_ns": at(t),
                "t_sent_ns": at(t),
                "bytes": 1_500,
                "keyframe": True,
                "bitrate_kbps": 60,
                "codec": "h264",
                "stream": "thumbnail",
            }
            for i, t in enumerate(self.small_sent)
        ]
        jsonl("rover/video_tx.jsonl", frames)
        jsonl(INTERFACE_BYTES.format(side="rover"), samples)
        jsonl(EVENTS_FILE, self.events)
        (self.folder / "condition.json").write_text(self.condition.model_dump_json())
        return self.folder

    def row(self):
        return summarize_failover(self.write())


@pytest.fixture
def cell(tmp_path):
    folder = tmp_path / "outage" / "tuned-dual" / "rep01"
    folder.mkdir(parents=True)
    return Cell(folder)


def test_times_run_from_the_outage_to_the_first_picture(cell):
    row = cell.row()
    assert row.failover_ms == pytest.approx(1200)
    assert row.recovery_ms == pytest.approx(1500, abs=1000 / FPS)
    assert (row.condition_id, row.profile, row.rep) == ("outage", "tuned-dual", 1)


def test_times_run_from_when_it_happened_not_from_the_plan(cell):
    cell.events = [cell.event(10.4, "blackout"), cell.event(25.6, "restore")]
    row = cell.row()
    assert row.failover_ms == pytest.approx(800)
    assert row.recovery_ms == pytest.approx(900, abs=1000 / FPS)


def test_a_picture_that_cannot_be_shown_does_not_count(cell):
    folder = cell.write()
    path = folder / "base" / "video_rx.jsonl"
    records = [json.loads(line) for line in path.read_text().splitlines()]
    for record in records:
        if record["stream"] == "thumbnail" and record["t_recv_ns"] < at(12):
            record["displayable"] = False
    path.write_text("".join(json.dumps(record) + "\n" for record in records))
    assert summarize_failover(folder).failover_ms == pytest.approx(2000)


def test_no_picture_in_time_is_no_number(cell):
    """NaN, which every gate fails: not the time to a picture after the outage."""
    cell.thumbs = [25.5]
    assert math.isnan(cell.row().failover_ms)
    cell.full = [t for t in cell.full if t < 10]
    assert math.isnan(cell.row().recovery_ms)


def test_a_switch_that_came_before_the_outage_is_no_number(cell):
    """The rover gave up a radio that worked: that is not a switch in 0 ms."""
    cell.full = [t for t in cell.full if t < 4 or t > 26]
    cell.thumbs = [4 + i / 2 for i in range(44)]
    assert math.isnan(cell.row().failover_ms)
    # A video that wasn't there before the outage can't switch either.
    cell.thumbs = [t for t in cell.thumbs if t > 11]
    cell.full = [t for t in cell.full if t > 26]
    assert math.isnan(cell.row().failover_ms)


def test_a_switch_and_back_before_the_outage_changes_nothing(cell):
    cell.full = [t for t in cell.full if not 4 <= t < 6]
    cell.thumbs = [4.2, 4.7, 5.2, *cell.thumbs]
    assert cell.row().failover_ms == pytest.approx(1200)


def test_one_frame_is_not_yet_video(cell):
    cell.full = sorted([25.1, *cell.full])
    assert cell.row().recovery_ms == pytest.approx(1500, abs=1000 / FPS)
    cell.full = [t for t in cell.full if t < 26]
    assert math.isnan(cell.row().recovery_ms)


def test_teleop_is_compared_with_the_time_before_the_outage(cell):
    row = cell.row()
    assert row.teleop_p95_before_ms == pytest.approx(40)
    assert row.teleop_p95_outage_ms == pytest.approx(44)
    assert row.teleop_p95_ratio == pytest.approx(1.1)
    assert row.teleop_delivery_outage == 1.0


def test_failover_no_duplicate_delivery(cell):
    """A command that arrives over both radios during the switch is one command."""
    lost = {n for n, t, _ in cell.teleop if 10 <= t < 25 and n % 2}
    kept = [entry for entry in cell.teleop if entry[0] not in lost]
    cell.copies = [(n, t, d + 0.5) for n, t, d in kept if 10 <= t < 25]
    folder = cell.write()
    path = folder / "rover" / "teleop_rx.jsonl"
    lines = [line for line in path.read_text().splitlines() if json.loads(line)["seq"] not in lost]
    path.write_text("\n".join(lines) + "\n")

    row = summarize_failover(folder)

    # Counting copies would give 100 % delivered, and a p95 of the late copies.
    assert row.teleop_delivery_outage == pytest.approx(0.5, abs=0.01)
    assert row.teleop_p95_outage_ms == pytest.approx(44)


def test_almost_no_teleop_in_the_outage_is_no_number(cell):
    folder = cell.write()
    path = folder / "rover" / "teleop_rx.jsonl"
    lines = path.read_text().splitlines()
    kept = [line for line in lines if not at(10) <= json.loads(line)["t_sent_ns"] < at(25)]
    path.write_text("\n".join(kept) + "\n")
    row = summarize_failover(folder)
    assert math.isnan(row.teleop_p95_outage_ms) and math.isnan(row.teleop_p95_ratio)
    assert row.teleop_delivery_outage == 0


@pytest.mark.parametrize("leak", [0, 0.03, 0.1, 0.5, 1])
def test_video_share_comes_from_the_counters_while_both_radios_work(cell, leak):
    """Probes and headers on radio900 are not video, however little video there is."""
    cell.leak = leak
    assert cell.row().video_radio24_pct == pytest.approx(100 * (1 - leak), abs=0.5)
    cell.video = [size // 3 for size in cell.video]  # 7 to 20 kB/s
    assert cell.row().video_radio24_pct == pytest.approx(100 * (1 - leak), abs=3)


def test_small_pictures_on_two_working_radios_are_not_on_the_video_radio(cell):
    """They go over radio900, so the seconds with them count against the share."""
    cell.small_sent = [6 + i / 2 for i in range(39)]  # 4 of the 10 s before the outage
    assert cell.row().video_radio24_pct == pytest.approx(60, abs=1)
    cell.small_sent = [i / 2 for i in range(50)]
    assert cell.row().video_radio24_pct == 0


def test_less_traffic_with_more_video_is_no_share(cell):
    """Something else than video changed, so the counters say nothing about video."""
    cell.leak = -0.1
    assert math.isnan(cell.row().video_radio24_pct)


def test_a_share_that_cannot_be_told_is_no_share(cell):
    cell.video = [cell.video[0]] * len(cell.video)  # nothing to tell video from the rest by
    assert math.isnan(cell.row().video_radio24_pct)
    cell.video = [1_000 + 10 * (t % 3) for t in range(len(cell.video))]  # drowned in the rest
    assert math.isnan(cell.row().video_radio24_pct)


@pytest.mark.parametrize("leak", [0.3, 0.5, 1])
def test_a_full_control_radio_hides_no_leak(cell, leak):
    """At its cap it sends the same however much video there is, which looks like none."""
    slow = cell.condition.networks["radio900"].model_copy(update={"rate_kbit": 250})
    cell.condition.networks["radio900"] = slow
    cell.leak, cell.cap = leak, 250_000 / 8
    cell.video = [4 * size for size in cell.video]
    assert math.isnan(cell.row().video_radio24_pct)


def test_no_counters_is_no_share(cell):
    folder = cell.write()
    (folder / INTERFACE_BYTES.format(side="rover")).unlink()
    assert math.isnan(summarize_failover(folder).video_radio24_pct)


@pytest.mark.parametrize("events", [[], [("radio900", "blackout")]])
def test_a_cell_without_an_outage_of_the_video_radio(cell, events):
    cell.events = [cell.event(10, action) | {"network": radio} for radio, action in events]
    cell.small_sent = []
    row = cell.row()
    assert math.isnan(row.failover_ms) and math.isnan(row.recovery_ms)
    assert math.isnan(row.teleop_p95_ratio)
    # The time before the first change still shows where the video goes.
    assert row.video_radio24_pct > 99


def test_router_restarts_of_both_sides_are_counted(cell):
    folder = cell.write()
    assert summarize_failover(folder).router_restarts == 0
    for side, names in (
        ("rover", ["session_lost", "router_restarted"]),
        ("base", ["router_restarted", "session_restored", "router_restarted"]),
    ):
        lines = [json.dumps({"event": name, "t_ns": 1}) + "\n" for name in names]
        (folder / side / "zenoh_events.jsonl").write_text("".join(lines))
    assert summarize_failover(folder).router_restarts == 3


def test_stalls_are_about_full_video_only(cell):
    """Both streams count their frames from 0: one must not hide the other."""
    row = summarize_cell(cell.write())
    without = [t for t in cell.full]
    gap_s = 26.5 - max(t for t in without if t < 10)
    assert row.video_stall_pct == pytest.approx(100 * (gap_s - 1 / FPS) / 40, abs=0.3)
    assert row.video_displayable_fps == pytest.approx(len(cell.full) / 40)


def test_analyze_writes_the_second_table_only_for_two_radios(cell):
    folder = cell.write()
    (folder / "done.marker").write_text("done\n")
    root = folder.parents[2]
    analysis.analyze(root)
    table = pd.read_csv(root / "summary_phase2.csv")
    assert list(table.columns) == list(FAILOVER_COLUMNS)
    assert len(table) == 1 and table["failover_ms"][0] == pytest.approx(1200)
    assert "failover_ms" not in pd.read_csv(root / "summary.csv").columns

    data = json.loads((folder / "condition.json").read_text())
    data |= {"networks": None, "events": None, "profile": "tuned"}
    (folder / "condition.json").write_text(json.dumps(data))
    analysis.analyze(root)
    # An old table must not stay beside new results.
    assert not (root / "summary_phase2.csv").exists()


def test_the_sampler_writes_the_counters_and_ends(tmp_path):
    for name, value in (("ethA", 111), ("ethB", 222)):
        folder = tmp_path / "net" / name / "statistics"
        folder.mkdir(parents=True)
        (folder / "tx_bytes").write_text(f"{value}\n")
    out = tmp_path / "out.jsonl"
    command = sampler_command(
        str(out),
        {"radio900": "ethA", "radio24": "ethB"},
        seconds=0.25,
        every_s=0.1,
        root=str(tmp_path / "net"),
    )
    assert command[0] == "python3"
    subprocess.run([sys.executable, *command[1:]], check=True, timeout=10)
    samples = [json.loads(line) for line in out.read_text().splitlines()]
    assert 2 <= len(samples) <= 4
    assert {(s["radio900"], s["radio24"]) for s in samples} == {(111, 222)}
    assert samples == sorted(samples, key=lambda s: s["t_ns"])
