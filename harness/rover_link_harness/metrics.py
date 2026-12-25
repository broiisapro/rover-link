import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from mcap.reader import make_reader

from rover_link_harness.impair.netem import readback_matches
from rover_link_harness.schemas import ConditionJson, SummaryRow

BAG_REQUIRED_TOPICS = ("/rl/rover/state", "/rl/link/quality/rover")
CONTENDED_LOAD_AVG = 8.0
# A second copy of a frame is sent within half a frame interval of the original.
COPY_MAX_NS = 500_000_000


@dataclass(frozen=True)
class StallStats:
    pct: float
    per_min: float
    displayable_fps: float


def window(records: list[dict], t_lo_ns: int, t_hi_ns: int, key: str = "t_sent_ns") -> list[dict]:
    """Return records with ``t_lo_ns <= record[key] <= t_hi_ns``.

    The measurement window is ``[t_start + warmup, t_end]``; records outside it
    (including warm-up and post-``t_end`` sends) never count. Both edges are
    inclusive.
    """
    return [record for record in records if t_lo_ns <= record[key] <= t_hi_ns]


def latency_ms(tx: list[dict], rx: list[dict], t_lo_ns: int, t_hi_ns: int) -> np.ndarray:
    """Return ``t_recv_ns - t_sent_ns`` in milliseconds for delivered samples only.

    Only messages sent in the measurement window count. Duplicates are ignored
    by unique seq, and received seqs that were never sent are ignored. If the
    delivery ratio for the cell is below 0.05, return an empty array so callers
    can apply the NaN rule.

    The first receipt of a seq is its smallest ``t_recv_ns``; a receipt after
    ``t_hi_ns`` still counts as delivered (it arrived inside the collection
    grace period), and the latency uses the send stamp echoed on the rx record.
    """
    ratio = delivery_ratio(tx, rx, t_lo_ns, t_hi_ns)
    if np.isnan(ratio) or ratio < 0.05:
        return np.array([], dtype=float)

    sent = {record["seq"] for record in window(tx, t_lo_ns, t_hi_ns)}
    first_rx: dict[int, dict] = {}
    for record in rx:
        seq = record["seq"]
        if seq not in sent:
            continue
        previous = first_rx.get(seq)
        if previous is None or record["t_recv_ns"] < previous["t_recv_ns"]:
            first_rx[seq] = record

    latencies = [
        (record["t_recv_ns"] - record["t_sent_ns"]) / 1_000_000 for record in first_rx.values()
    ]
    return np.array(latencies, dtype=float)


def delivery_ratio(tx: list[dict], rx: list[dict], t_lo_ns: int, t_hi_ns: int) -> float:
    """Return ``|unique rx seq ∩ tx seq in window| / |tx seq in window|``.

    Duplicates are ignored and received seqs that were not sent in the window
    are ignored. Receipts are not windowed: a message sent in the window and
    received during the teardown grace period is delivered. NaN when the window
    contains no sends.
    """
    sent = {record["seq"] for record in window(tx, t_lo_ns, t_hi_ns)}
    if not sent:
        return float("nan")
    received = {record["seq"] for record in rx}
    return len(sent & received) / len(sent)


def percentile(x: np.ndarray, q: float) -> float:
    """Return ``numpy.percentile(x, q, method="linear")``, or NaN if ``x`` is empty."""
    if len(x) == 0:
        return float("nan")
    return float(np.percentile(x, q, method="linear"))


def displayable_ns(video_rx: list[dict]) -> list[int]:
    """When each displayable frame arrived for the first time, in order; copies left out.

    An encoder that starts again counts from 1 again, so an old number is a copy
    only when it comes within ``COPY_MAX_NS`` of the last frame with that number.
    """
    last_recv_ns: dict[int, int] = {}
    arrived_ns: list[int] = []
    for record in sorted(video_rx, key=lambda record: record["t_recv_ns"]):
        seq, t_ns = record["frame_seq"], record["t_recv_ns"]
        copy = seq in last_recv_ns and t_ns - last_recv_ns[seq] <= COPY_MAX_NS
        last_recv_ns[seq] = t_ns
        if record["displayable"] and not copy:
            arrived_ns.append(t_ns)
    return arrived_ns


def stall_stats(
    video_rx: list[dict], t_lo_ns: int, t_hi_ns: int, fps: float = 15.0, k: float = 3.0
) -> StallStats:
    """Return video stall percentage, stalls per minute and displayable fps.

    The nominal frame interval is ``T = 1 / fps``. A stall is any gap between
    consecutive displayable frames greater than ``k * T``. The start and the end of
    the window count as such frames: otherwise a video that stops for good, or
    never really starts, would have no stall at all. The stalled fraction is
    ``100 * sum(gap - T over stall gaps) / (t_hi_ns - t_lo_ns)``. Non-displayable
    frames never end a stall, and displayable fps is the number of displayable
    frames in the window divided by the measured duration.

    Frames are windowed by ``t_recv_ns`` and deduplicated by ``frame_seq``
    (first receipt, see ``displayable_ns``) because displayability is known only on
    the receive side. Receive time, not decode time, is the frame's stamp here: ``t_decoded_ns``
    is nullable in the schema and decoder queueing only delays it further, so
    arrival is the one wall-clock stamp of the display pipeline that always
    exists. When the receiver logged nothing at all, not even outside the window,
    it may not have run: the stalled fraction is NaN (gates treat NaN as FAIL).
    """
    frames = window(video_rx, t_lo_ns, t_hi_ns, key="t_recv_ns")
    duration_ns = t_hi_ns - t_lo_ns
    if duration_ns <= 0 or not video_rx:
        return StallStats(float("nan"), float("nan"), 0.0)

    displayable_recv_ns = displayable_ns(frames)
    frame_interval_ns = 1_000_000_000 / fps
    edges = [t_lo_ns, *displayable_recv_ns, t_hi_ns]
    stall_gaps = [
        later - earlier
        for earlier, later in zip(edges, edges[1:], strict=False)
        if later - earlier > k * frame_interval_ns
    ]
    stall_pct = 100.0 * sum(gap - frame_interval_ns for gap in stall_gaps) / duration_ns
    stalls_per_min = len(stall_gaps) / (duration_ns / 60_000_000_000)
    displayable_fps = len(displayable_recv_ns) / (duration_ns / 1_000_000_000)
    return StallStats(stall_pct, stalls_per_min, displayable_fps)


def _read_jsonl(path: Path) -> list[dict]:
    if not path.exists():
        return []
    lines = [line for line in path.read_text().splitlines() if line.strip()]
    records: list[dict] = []
    for index, line in enumerate(lines):
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            # A killed producer can leave the final write half-finished.
            if index == len(lines) - 1:
                break
            raise
    return records


def _read_json(path: Path) -> dict | None:
    if not path.exists():
        return None
    return json.loads(path.read_text())


def bag_topic_counts(bag_dir: Path) -> dict[str, int]:
    """Return per-topic message counts for the first MCAP file in ``bag_dir``.

    Counts come from the MCAP summary statistics when present, otherwise from a
    full message scan. Raises ``FileNotFoundError`` when the directory has no
    MCAP file and lets the reader raise on an unreadable file.
    """
    mcap_files = sorted(bag_dir.glob("*.mcap"))
    if not mcap_files:
        raise FileNotFoundError(f"no .mcap file in {bag_dir}")

    with open(mcap_files[0], "rb") as stream:
        reader = make_reader(stream)
        summary = reader.get_summary()
        if summary is not None and summary.statistics is not None:
            counts: dict[str, int] = {}
            for channel_id, count in summary.statistics.channel_message_counts.items():
                channel = summary.channels.get(channel_id)
                if channel is not None:
                    counts[channel.topic] = counts.get(channel.topic, 0) + count
            return counts

    counts = {}
    with open(mcap_files[0], "rb") as stream:
        for _, channel, _ in make_reader(stream).iter_messages():
            counts[channel.topic] = counts.get(channel.topic, 0) + 1
    return counts


def _bag_ok(cell_dir: Path) -> bool:
    for side in ("rover", "base"):
        try:
            counts = bag_topic_counts(cell_dir / f"bag_{side}")
        except Exception:
            return False
        if any(counts.get(topic, 0) <= 0 for topic in BAG_REQUIRED_TOPICS):
            return False
    return True


def _readback_ok(condition: ConditionJson) -> bool:
    readback = condition.readback or {}
    for side in ("rover", "base"):
        payload = readback.get(side)
        if not payload:
            return False
        if condition.networks is None:
            links = [(condition.params, payload)]
        else:
            links = [(params, payload.get(radio)) for radio, params in condition.networks.items()]
        if not all(shown and readback_matches(params, shown) for params, shown in links):
            return False
    return True


def _host_stats(cell_dir: Path) -> dict | None:
    return _read_json(cell_dir / "host_stats.json")


def router_restarts(cell_dir: Path) -> int:
    """How often a router had to be started again in the cell, on both sides together."""
    return sum(
        event["event"] == "router_restarted"
        for side in ("rover", "base")
        for event in _read_jsonl(cell_dir / side / "zenoh_events.jsonl")
    )


def router_exit(cell_dir: Path) -> str | None:
    """Which router ended without being asked to. It stays down for the rest of the cell."""
    for side in ("rover", "base"):
        for event in _read_jsonl(cell_dir / side / "zenoh_events.jsonl"):
            if event["event"] == "router_exited":
                return f"the router on {side} ended by itself with code {event.get('code')}"
    return None


def is_contended(cell_dir: Path) -> bool:
    """Whether the machine was too busy for a result, or nobody knows that it wasn't."""
    load = (_host_stats(cell_dir) or {}).get("load_avg_max")
    return load is None or not float(load) <= CONTENDED_LOAD_AVG


def _mean(values: list[float]) -> float:
    return float(np.mean(values)) if values else float("nan")


def profile_label(profile: str, variant: str | None) -> str:
    """What the profile column says: ``tuned``, or ``tuned:key3`` for a variant."""
    return profile if variant is None else f"{profile}:{variant}"


def cell_settings(cell: Any, warmup_s: float, duration_s: float) -> dict[str, Any]:
    """How a cell was measured, or is planned: all of it except the repetition.

    ``cell`` is a ``ConditionJson`` or a ``CellSpec``; they share these fields.
    """
    return {
        "condition_id": cell.condition_id,
        "profile": profile_label(cell.profile, cell.variant),
        "params": cell.params.model_dump(mode="json"),
        "params_override": cell.params_override,
        "networks": cell.networks
        and {radio: params.model_dump(mode="json") for radio, params in cell.networks.items()},
        "events": cell.events and [event.model_dump(mode="json") for event in cell.events],
        "warmup_s": float(warmup_s),
        "duration_s": float(duration_s),
    }


def _failsafe_trips(events: list[dict], t_lo_ns: int, t_hi_ns: int) -> int:
    """How often the failsafe engaged, counting one already engaged at the start.

    Without that, a rover that stood still for the whole cell had 0 trips.
    """
    engaged_before = False
    trips = 0
    for event in sorted(events, key=lambda event: event["t_ns"]):
        if event["event"] not in ("failsafe_engaged", "failsafe_rearmed"):
            continue
        engaged = event["event"] == "failsafe_engaged"
        if event["t_ns"] < t_lo_ns:
            engaged_before = engaged
        elif event["t_ns"] <= t_hi_ns:
            trips += engaged
    return trips + engaged_before


def summarize_cell(cell_dir: Path) -> SummaryRow:
    """Read one cell's streams and return its ``summary.csv`` row.

    Latency values are NaN when delivery is below 0.05; gates treat NaN as FAIL.
    Missing streams yield NaN (or 0 for the integer counters) instead of an
    error, and non-finite samples are skipped when aggregating the RTT and
    bitrate means (the link monitor logs NaN while it has no probe estimate).
    ``readback_ok`` requires a matching ``tc -j`` readback for both
    sides, ``bag_ok`` requires both bags to be readable with a non-empty
    ``/rl/rover/state`` and ``/rl/link/quality/rover``, and ``contended`` is
    ``load_avg_max > 8`` from ``host_stats.json``, or no load in that file.
    """
    condition = ConditionJson.model_validate_json((cell_dir / "condition.json").read_text())
    t_lo_ns = condition.t_warm_ns
    t_hi_ns = condition.t_end_ns

    teleop_tx = _read_jsonl(cell_dir / "base" / "teleop_tx.jsonl")
    teleop_rx = _read_jsonl(cell_dir / "rover" / "teleop_rx.jsonl")
    telemetry_tx = _read_jsonl(cell_dir / "rover" / "telemetry_tx.jsonl")
    telemetry_rx = _read_jsonl(cell_dir / "base" / "telemetry_rx.jsonl")
    science_tx = _read_jsonl(cell_dir / "rover" / "science_tx.jsonl")
    science_rx = _read_jsonl(cell_dir / "base" / "science_rx.jsonl")
    video_rx = _read_jsonl(cell_dir / "base" / "video_rx.jsonl")
    video_tx = _read_jsonl(cell_dir / "rover" / "video_tx.jsonl")
    # Thumbnails have frame numbers of their own, and stalls are about full video.
    video_rx = [record for record in video_rx if record.get("stream", "full") == "full"]
    video_tx = [record for record in video_tx if record.get("stream", "full") == "full"]
    bitrate = _read_jsonl(cell_dir / "rover" / "bitrate.jsonl")
    link_quality = _read_jsonl(cell_dir / "rover" / "link_quality.jsonl")
    estop_events = _read_jsonl(cell_dir / "rover" / "estop_events.jsonl")
    zenoh_events = _read_jsonl(cell_dir / "rover" / "zenoh_events.jsonl")
    zenoh_events += _read_jsonl(cell_dir / "base" / "zenoh_events.jsonl")

    teleop_latencies = latency_ms(teleop_tx, teleop_rx, t_lo_ns, t_hi_ns)
    science_latencies = latency_ms(science_tx, science_rx, t_lo_ns, t_hi_ns)
    stall = stall_stats(video_rx, t_lo_ns, t_hi_ns)

    rtt_samples = [
        float(record["rtt_p50_ms"]) for record in window(link_quality, t_lo_ns, t_hi_ns, key="t_ns")
    ]
    rtt_samples = [value for value in rtt_samples if math.isfinite(value)]
    bitrate_samples = [
        float(record["bitrate_kbps"]) for record in window(bitrate, t_lo_ns, t_hi_ns, key="t_ns")
    ]
    if not bitrate_samples:
        bitrate_samples = [
            float(record["bitrate_kbps"]) for record in window(video_tx, t_lo_ns, t_hi_ns)
        ]
    bitrate_samples = [value for value in bitrate_samples if math.isfinite(value)]
    crc_fail = sum(1 for record in window(science_rx, t_lo_ns, t_hi_ns) if not record["crc_ok"])

    return SummaryRow(
        condition_id=condition.condition_id,
        profile=profile_label(condition.profile, condition.variant),
        rep=condition.rep,
        loss_pct=float(condition.params.loss_pct),
        loss_model=condition.params.loss_model,
        delay_ms=int(condition.params.delay_ms),
        jitter_ms=int(condition.params.jitter_ms),
        rate_kbit=condition.params.rate_kbit,
        rtt_p50_ms=percentile(np.array(rtt_samples, dtype=float), 50),
        teleop_p50_ms=percentile(teleop_latencies, 50),
        teleop_p95_ms=percentile(teleop_latencies, 95),
        teleop_delivery=delivery_ratio(teleop_tx, teleop_rx, t_lo_ns, t_hi_ns),
        telemetry_delivery=delivery_ratio(telemetry_tx, telemetry_rx, t_lo_ns, t_hi_ns),
        science_delivery=delivery_ratio(science_tx, science_rx, t_lo_ns, t_hi_ns),
        science_p95_ms=percentile(science_latencies, 95),
        science_crc_fail=crc_fail,
        video_stall_pct=stall.pct,
        video_stalls_per_min=stall.per_min,
        video_displayable_fps=stall.displayable_fps,
        video_bitrate_mean_kbps=_mean(bitrate_samples),
        failsafe_trips=_failsafe_trips(estop_events, t_lo_ns, t_hi_ns),
        zenoh_reconnects=sum(
            1
            for record in window(zenoh_events, t_lo_ns, t_hi_ns, key="t_ns")
            if record["event"] == "session_lost"
        ),
        readback_ok=_readback_ok(condition),
        bag_ok=_bag_ok(cell_dir),
        backend=condition.backend,
        contended=is_contended(cell_dir),
    )
