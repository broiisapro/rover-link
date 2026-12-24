from typing import Any, Literal

from pydantic import BaseModel, ConfigDict


class TeleopTx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    seq: int
    t_sent_ns: int


class TeleopRx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    seq: int
    t_sent_ns: int
    t_recv_ns: int
    stale: bool


class HeartbeatRx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    seq: int
    t_sent_ns: int
    t_recv_ns: int


class TelemetryTx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    seq: int
    t_sent_ns: int
    bytes: int
    tier_hz: float


class TelemetryRx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    seq: int
    t_sent_ns: int
    t_recv_ns: int


class ScienceTx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    seq: int
    t_sent_ns: int
    bytes: int


class ScienceRx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    seq: int
    t_sent_ns: int
    t_recv_ns: int
    crc_ok: bool


class VideoTx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    frame_seq: int
    t_capture_ns: int
    t_sent_ns: int
    bytes: int
    keyframe: bool
    bitrate_kbps: int
    codec: str


class VideoRx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    frame_seq: int
    t_recv_ns: int
    t_decoded_ns: int | None
    decode_ok: bool
    displayable: bool
    keyframe: bool


class BitrateEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    t_ns: int
    bitrate_kbps: int
    reason: str


class LinkQualityEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    side: str
    t_ns: int
    rtt_p50_ms: float
    rtt_p95_ms: float
    probe_loss_pct: float
    rx_kbps: float
    rssi_dbm: float
    rssi_source: str


class EstopEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    event: Literal["failsafe_engaged", "failsafe_rearmed", "operator_estop", "operator_clear"]
    t_ns: int


class ZenohEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    event: Literal["session_lost", "session_restored", "router_restarted"]
    t_ns: int


STREAMS: dict[str, type[BaseModel]] = {
    "teleop_tx.jsonl": TeleopTx,
    "teleop_rx.jsonl": TeleopRx,
    "heartbeat_rx.jsonl": HeartbeatRx,
    "telemetry_tx.jsonl": TelemetryTx,
    "telemetry_rx.jsonl": TelemetryRx,
    "science_tx.jsonl": ScienceTx,
    "science_rx.jsonl": ScienceRx,
    "video_tx.jsonl": VideoTx,
    "video_rx.jsonl": VideoRx,
    "bitrate.jsonl": BitrateEvent,
    "link_quality.jsonl": LinkQualityEvent,
    "estop_events.jsonl": EstopEvent,
    "zenoh_events.jsonl": ZenohEvent,
}


class GEParams(BaseModel):
    model_config = ConfigDict(extra="forbid")

    p: float
    r: float
    h: float
    k: float


class ConditionParams(BaseModel):
    model_config = ConfigDict(extra="forbid")

    loss_pct: float
    loss_model: Literal["bernoulli", "gemodel"]
    ge: GEParams | None = None
    delay_ms: int
    jitter_ms: int
    rate_kbit: int | None = None
    limit_pkts: int | None = None


class ConditionJson(BaseModel):
    model_config = ConfigDict(extra="forbid")

    condition_id: str
    profile: str
    rep: int
    params: ConditionParams
    readback: dict[str, dict[str, Any] | list[Any]]
    t_start_ns: int
    t_warm_ns: int
    t_end_ns: int
    backend: str
    git_sha: str
    image_id: str
    seed: int


class ProbeResult(BaseModel):
    model_config = ConfigDict(extra="forbid")

    available: bool
    detail: str


class Readback(BaseModel):
    model_config = ConfigDict(extra="forbid")

    rover: Any
    base: Any
    ok: bool


class SummaryRow(BaseModel):
    model_config = ConfigDict(extra="forbid")

    condition_id: str
    profile: str
    rep: int
    loss_pct: float
    loss_model: str
    delay_ms: int
    jitter_ms: int
    rate_kbit: int | None
    rtt_p50_ms: float
    teleop_p50_ms: float
    teleop_p95_ms: float
    teleop_delivery: float
    telemetry_delivery: float
    science_delivery: float
    science_p95_ms: float
    science_crc_fail: int
    video_stall_pct: float
    video_stalls_per_min: float
    video_displayable_fps: float
    video_bitrate_mean_kbps: float
    failsafe_trips: int
    zenoh_reconnects: int
    readback_ok: bool
    bag_ok: bool
    backend: str
    contended: bool


SUMMARY_COLUMNS: tuple[str, ...] = (
    "condition_id",
    "profile",
    "rep",
    "loss_pct",
    "loss_model",
    "delay_ms",
    "jitter_ms",
    "rate_kbit",
    "rtt_p50_ms",
    "teleop_p50_ms",
    "teleop_p95_ms",
    "teleop_delivery",
    "telemetry_delivery",
    "science_delivery",
    "science_p95_ms",
    "science_crc_fail",
    "video_stall_pct",
    "video_stalls_per_min",
    "video_displayable_fps",
    "video_bitrate_mean_kbps",
    "failsafe_trips",
    "zenoh_reconnects",
    "readback_ok",
    "bag_ok",
    "backend",
    "contended",
)
