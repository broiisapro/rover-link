"""Write result folders of trace and scenario cells with known answers.

The link in here is a formula, not a simulation: a command that is sent while a
step is in force arrives ``latency_ms(step)`` later, or never when that is None.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Sequence
from pathlib import Path

from mcap.writer import Writer
from rover_link_harness.impair.netem import queue_bytes
from rover_link_harness.realism.sweep import Planned, first_step, write_plan
from rover_link_harness.traces.schedule import Step, write_schedule

T_START_NS = 1_700_000_000_000_000_000
T_ZERO_NS = T_START_NS + 5_000_000_000
MS = 1_000_000
BAG_TOPICS = ("/rl/rover/state", "/rl/link/quality/rover")

Latency = Callable[[Step], float | None]


def steps_from(parts: Sequence[tuple[float, float, int]], step_ms: int = 100) -> list[Step]:
    """Steps from ``(seconds, loss_pct, rate_kbit)`` parts, 100 ms of delay."""
    steps = []
    for seconds, loss, rate in parts:
        for _ in range(round(seconds * 1000 / step_ms)):
            t_ms = len(steps) * step_ms
            steps.append(Step(t_ms=t_ms, delay_ms=100, loss_pct=loss, rate_kbit=rate))
    return steps


def _write(path: Path, records: Sequence[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(record) + "\n" for record in records))


def _write_bag(folder: Path) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "bag_0.mcap", "wb") as stream:
        writer = Writer(stream)
        writer.start()
        for topic in BAG_TOPICS:
            channel = writer.register_channel(topic=topic, message_encoding="cdr", schema_id=0)
            writer.add_message(channel_id=channel, log_time=0, publish_time=0, data=b"\x00")
        writer.finish()


def write_cell(
    results: Path,
    name: str,
    steps: Sequence[Step],
    *,
    latency_ms: Latency,
    profile: str = "tuned",
    rep: int = 1,
    mobility: str = "car",
    range_kbit: tuple[int, int] | None = (200, 4000),
    trace_id: str | None = None,
    failsafe_s: Sequence[tuple[float, float | None]] = (),
    late_ms: dict[str, float] | None = None,
    player_ok: bool = True,
    load: float = 1.0,
    without: Sequence[str] = (),
) -> Path:
    """One finished cell of the plan; ``failsafe_s`` is when it engaged and let go again.

    ``without`` names files to leave out, as when a node never started.
    """
    cell = results / name / profile / f"rep{rep:02d}"
    duration_ms = steps[-1].t_ms + (steps[1].t_ms - steps[0].t_ms)

    def link(at_ms: float) -> Step:
        return next((s for s in reversed(steps) if s.t_ms <= at_ms), steps[0])

    sent, received = [], []
    # One picture came during the warm-up, so the receiver has run in any case.
    early = {"t_recv_ns": T_ZERO_NS - 1000 * MS, "t_decoded_ns": T_ZERO_NS - 1000 * MS}
    good = {"decode_ok": True, "displayable": True, "keyframe": False}
    frames = [{"frame_seq": 0, **early, **good}]
    for number in range(-20, duration_ms // 50):
        at_ms = number * 50
        t_sent_ns = T_ZERO_NS + at_ms * MS
        sent.append({"seq": number + 20, "t_sent_ns": t_sent_ns})
        needed = latency_ms(link(at_ms))
        if needed is not None:
            t_recv_ns = t_sent_ns + round(needed * MS)
            received.append({**sent[-1], "t_recv_ns": t_recv_ns, "stale": False})
    for number in range(duration_ms * 15 // 1000):
        at_ms = number * 1000 / 15
        if latency_ms(link(at_ms)) is not None:
            t_ns = T_ZERO_NS + round(at_ms * MS)
            frames.append(
                {"frame_seq": number + 1, "t_recv_ns": t_ns, "t_decoded_ns": t_ns, **good}
            )
    events = []
    for since, until in failsafe_s:
        events.append({"event": "failsafe_engaged", "t_ns": T_ZERO_NS + round(since * 1e9)})
        if until is not None:
            events.append({"event": "failsafe_rearmed", "t_ns": T_ZERO_NS + round(until * 1e9)})
    _write(cell / "base" / "teleop_tx.jsonl", sent)
    _write(cell / "rover" / "teleop_rx.jsonl", received)
    _write(cell / "base" / "video_rx.jsonl", frames)
    _write(cell / "rover" / "estop_events.jsonl", events)

    for side in ("rover", "base"):
        lines = [{"step": n, "due_ns": T_ZERO_NS + s.t_ms * MS} for n, s in enumerate(steps)]
        p95 = (late_ms or {}).get(side, 2.0)
        summary = {"summary": True, "steps_applied": len(steps), "failed": 0}
        lines.append({**summary, "late_p95_ms": p95, "player_ok": player_ok})
        _write(cell / side / "player_log.jsonl", lines)
        _write_bag(cell / f"bag_{side}")

    params = first_step(steps)
    shown = {
        "present": True,
        "kind": "netem",
        "delay_ms": params.delay_ms,
        "jitter_ms": 0.0,
        "loss_model": "bernoulli",
        "loss_pct": params.loss_pct,
        "ge": None,
        "rate_kbit": params.rate_kbit,
        "limit_pkts": 10_000,
        "queue_bytes": queue_bytes(params.rate_kbit),
    }
    condition = {
        "condition_id": name,
        "profile": profile,
        "rep": rep,
        "params": params.model_dump(),
        "readback": {"rover": shown, "base": shown},
        "t_start_ns": T_START_NS,
        "t_warm_ns": T_ZERO_NS,
        "t_end_ns": T_ZERO_NS + duration_ms * MS,
        "backend": "trace-player",
        "git_sha": "0" * 40,
        "image_id": "sha256:0",
        "seed": 42,
    }
    scaling = {} if range_kbit is None else {"min_kbit": range_kbit[0], "max_kbit": range_kbit[1]}
    source = {
        "kind": "scenario" if mobility == "scenario" else "trace",
        "trace_id": trace_id or name,
        "mobility_mode": mobility,
        "schedule": scaling,
        "duration_s": duration_ms / 1000,
        "steps": len(steps),
    }
    (cell / "condition.json").write_text(json.dumps(condition))
    (cell / "realism.json").write_text(json.dumps(source))
    (cell / "host_stats.json").write_text(json.dumps({"load_avg_max": load, "docker_stats": []}))
    write_schedule(steps, cell / "schedule.jsonl")
    (cell / "done.marker").write_text("")
    for name_left_out in without:
        (cell / name_left_out).unlink()
    limits = range_kbit or (None, None)
    write_plan(results, [Planned(name, profile, rep, mobility, *limits)])
    return cell
