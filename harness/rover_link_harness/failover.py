"""What an outage of the video radio does: ``summary_phase2.csv``.

One row for every cell with two radios. ``summary.csv`` keeps its columns; the
two tables share ``condition_id``, ``profile`` and ``rep``.

- ``failover_ms``: from the outage of ``radio24`` to the first thumbnail that can
  be shown. ``recovery_ms``: from the end of the outage to the first full frame
  that can be shown and has at least half of the usual frames in the second that
  starts with it: a single frame is not yet video. Both start when the change
  began to be made, as recorded by the sweep in ``network_events.jsonl``, not when
  it was planned. NaN when no such picture came before the outage, or the cell,
  was over. ``failover_ms`` is also NaN when the last picture before the outage
  wasn't a full frame: then the video had left a radio that still worked. With
  more than one outage in a cell, the first one counts.
- ``teleop_p95_before_ms`` and ``teleop_p95_outage_ms`` compare commands sent
  before the outage with those sent while it lasted. ``teleop_p95_ratio`` is the
  second divided by the first. As everywhere, a command counts once however often
  it arrives, by its first arrival, and below 5 % delivery there is no latency.
- ``video_radio24_pct``: how much of the video left the rover over ``radio24``
  before anything was changed. The interface counters give all bytes of a radio,
  and ``radio900`` always sends some 8 kB/s of probes, telemetry and headers, so
  a plain share would be too low whenever there is little video. Instead: how many
  more bytes did ``radio900`` send in the seconds with more video? None means that
  all video used ``radio24``. NaN when the video hardly changed, when that number is
  less certain than ``MAX_ERROR``, when ``radio900`` sent clearly less with more
  video, or when it was full at any time: then it sends the same however much video
  there is. Seconds in which the rover sent small pictures, which go over
  ``radio900``, count as seconds without ``radio24``.
- ``router_restarts``: how often a router had to be restarted in the cell, on both
  sides together. The times above then include the restart.

NaN fails every gate.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from pathlib import Path

import numpy as np
from pydantic import BaseModel, ConfigDict

from rover_link_harness.metrics import (
    _read_jsonl,
    delivery_ratio,
    latency_ms,
    percentile,
    profile_label,
    window,
)
from rover_link_harness.schemas import ConditionJson

VIDEO_RADIO = "radio24"
CONTROL_RADIO = "radio900"
FAILOVER_FILE = "summary_phase2.csv"
EVENTS_FILE = "network_events.jsonl"
INTERFACE_BYTES = "interface_bytes_{side}.jsonl"
# The gate asks for 95 %, so the leak has to be known to within 2 %.
MAX_ERROR = 0.02
# From this share of its rate on, a radio counts as full.
FULL = 0.9
VIDEO_FPS = 15
NAN = float("nan")

# Runs inside a container for the length of a cell. One process that reads two
# small files a second, instead of a `docker exec` every second.
SAMPLER = """
import json, sys, time
out, root, every, end = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
radios = dict(pair.split("=") for pair in sys.argv[5:])
start = time.monotonic()
tick = 0
with open(out, "w", buffering=1) as log:
    while tick * every <= end:
        time.sleep(max(0.0, start + tick * every - time.monotonic()))
        sample = {"t_ns": time.time_ns()}
        for radio, name in radios.items():
            with open(f"{root}/{name}/statistics/tx_bytes") as counter:
                sample[radio] = int(counter.read())
        log.write(json.dumps(sample) + "\\n")
        tick += 1
"""


def sampler_command(
    out: str,
    interfaces: Mapping[str, str],
    *,
    seconds: float,
    every_s: float = 1.0,
    root: str = "/sys/class/net",
) -> list[str]:
    """Record the bytes each radio has sent, for ``seconds``, then end."""
    pairs = [f"{radio}={name}" for radio, name in interfaces.items()]
    return ["python3", "-c", SAMPLER, out, root, f"{every_s:g}", f"{seconds:g}", *pairs]


class FailoverRow(BaseModel):
    model_config = ConfigDict(extra="forbid")

    condition_id: str
    profile: str
    rep: int
    failover_ms: float
    recovery_ms: float
    teleop_p95_before_ms: float
    teleop_p95_outage_ms: float
    teleop_p95_ratio: float
    teleop_delivery_outage: float
    video_radio24_pct: float
    router_restarts: int


FAILOVER_COLUMNS: tuple[str, ...] = tuple(FailoverRow.model_fields)


def _shown_ns(video_rx: list[dict], stream: str, from_ns: int, until_ns: int) -> list[int]:
    """When the displayable frames of a stream arrived, in order."""
    return sorted(
        record["t_recv_ns"]
        for record in video_rx
        if record.get("stream", "full") == stream
        and record["displayable"]
        and from_ns <= record["t_recv_ns"] < until_ns
    )


def _failover_ms(video_rx: list[dict], warm_ns: int, outage_ns: int, ends_ns: int) -> float:
    full = _shown_ns(video_rx, "full", warm_ns, outage_ns)
    small = _shown_ns(video_rx, "thumbnail", warm_ns, outage_ns)
    if not full or (small and small[-1] > full[-1]):
        return NAN
    shown = _shown_ns(video_rx, "thumbnail", outage_ns, ends_ns)
    return (shown[0] - outage_ns) / 1e6 if shown else NAN


def _recovery_ms(video_rx: list[dict], ends_ns: int, until_ns: int) -> float:
    shown = _shown_ns(video_rx, "full", ends_ns, until_ns)
    for first in shown:
        if sum(first <= t < first + 1_000_000_000 for t in shown) >= VIDEO_FPS / 2:
            return (first - ends_ns) / 1e6
    return NAN


def _video_share_pct(condition: ConditionJson, cell_dir: Path, t_hi_ns: int) -> float:
    samples = window(
        _read_jsonl(cell_dir / INTERFACE_BYTES.format(side="rover")),
        condition.t_warm_ns,
        t_hi_ns,
        key="t_ns",
    )
    if len(samples) < 4:
        return NAN
    sent = _read_jsonl(cell_dir / "rover" / "video_tx.jsonl")
    # Per second: the video sent in each size, and everything radio900 sent.
    video, small = (
        np.histogram(
            [record["t_sent_ns"] for record in frames],
            bins=[sample["t_ns"] for sample in samples],
            weights=[record["bytes"] for record in frames],
        )[0].astype(float)
        for frames in (
            [record for record in sent if record.get("stream", "full") == stream]
            for stream in ("full", "thumbnail")
        )
    )
    other = np.diff([float(sample[CONTROL_RADIO]) for sample in samples])
    seconds = np.diff([sample["t_ns"] / 1e9 for sample in samples])
    rate_kbit = (condition.networks or {})[CONTROL_RADIO].rate_kbit
    if rate_kbit and (other / seconds).max() > FULL * rate_kbit * 125:
        return NAN
    no_small = small == 0
    if not no_small.any():
        return 0.0
    if no_small.sum() < 3:
        return NAN
    video, other = video[no_small], other[no_small]
    video = video - video.mean()
    other = other - other.mean()
    spread = float(video @ video)
    if spread == 0:
        return NAN
    leak = float(video @ other) / spread
    rest = other - leak * video
    error = math.sqrt(float(rest @ rest) / (len(other) - 2) / spread)
    if error > MAX_ERROR or leak < -3 * MAX_ERROR:
        return NAN
    return 100.0 * float(no_small.mean()) * (1.0 - min(1.0, max(0.0, leak)))


def summarize_failover(cell_dir: Path) -> FailoverRow:
    """Read one cell with two radios and return its ``summary_phase2.csv`` row."""
    condition = ConditionJson.model_validate_json((cell_dir / "condition.json").read_bytes())
    events = _read_jsonl(cell_dir / EVENTS_FILE)
    healthy_until_ns = min([event["t_begin_ns"] for event in events], default=condition.t_end_ns)
    row = {
        "condition_id": condition.condition_id,
        "profile": profile_label(condition.profile, condition.variant),
        "rep": condition.rep,
        "video_radio24_pct": _video_share_pct(condition, cell_dir, healthy_until_ns),
        "router_restarts": sum(
            event["event"] == "router_restarted"
            for side in ("rover", "base")
            for event in _read_jsonl(cell_dir / side / "zenoh_events.jsonl")
        ),
    }
    row |= dict.fromkeys((name for name in FAILOVER_COLUMNS if name not in row), NAN)

    video_events = [event for event in events if event["network"] == VIDEO_RADIO]
    outage = next((event for event in video_events if event["action"] == "blackout"), None)
    if outage is None:
        return FailoverRow(**row)
    later = [event for event in video_events if event["t_begin_ns"] > outage["t_begin_ns"]]
    restore = later[0] if later else None
    outage_ends_ns = restore["t_begin_ns"] if restore else condition.t_end_ns

    video_rx = _read_jsonl(cell_dir / "base" / "video_rx.jsonl")
    row["failover_ms"] = _failover_ms(
        video_rx, condition.t_warm_ns, outage["t_begin_ns"], outage_ends_ns
    )
    if restore is not None:
        until_ns = later[1]["t_begin_ns"] if len(later) > 1 else condition.t_end_ns
        row["recovery_ms"] = _recovery_ms(video_rx, outage_ends_ns, until_ns)

    tx = _read_jsonl(cell_dir / "base" / "teleop_tx.jsonl")
    rx = _read_jsonl(cell_dir / "rover" / "teleop_rx.jsonl")
    # The moments while a change was being made belong to neither side.
    before = (condition.t_warm_ns, healthy_until_ns - 1)
    during = (outage["t_done_ns"], outage_ends_ns - 1)
    p95_before = percentile(latency_ms(tx, rx, *before), 95)
    p95_during = percentile(latency_ms(tx, rx, *during), 95)
    row["teleop_p95_before_ms"], row["teleop_p95_outage_ms"] = p95_before, p95_during
    if math.isfinite(p95_before) and p95_before > 0:
        row["teleop_p95_ratio"] = p95_during / p95_before
    row["teleop_delivery_outage"] = delivery_ratio(tx, rx, *during)
    return FailoverRow(**row)
