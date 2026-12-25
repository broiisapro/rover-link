from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

Radio = Literal["radio900", "radio24"]
VideoStream = Literal["full", "thumbnail"]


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
    stream: VideoStream = "full"
    fec_k: int | None = None
    fec_m: int | None = None


class VideoRx(BaseModel):
    model_config = ConfigDict(extra="forbid")

    frame_seq: int
    t_recv_ns: int
    t_decoded_ns: int | None
    decode_ok: bool
    displayable: bool
    keyframe: bool
    stream: VideoStream = "full"
    fec_k: int | None = None
    fec_m: int | None = None
    shards_rx: int | None = None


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

    event: Literal["session_lost", "session_restored", "router_restarted", "router_exited"]
    t_ns: int
    code: int | None = None  # exit code, only with router_exited


class RadioHealthEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    t_ns: int
    radio: Radio
    up: bool
    loss_pct: float
    rtt_ms: float
    rx_kbps: float
    last_reply_ns: int


class VideoModeEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    t_ns: int
    mode: VideoStream
    reason: str


class ModeEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    t_ns: int
    mode: Literal["TELEOP", "LINK_DEGRADED", "AUTONOMY_HOLD", "AUTONOMY_RETURN"]
    reason: str
    target_x: float
    target_y: float


class BreadcrumbEvent(BaseModel):
    model_config = ConfigDict(extra="forbid")

    t_ns: int
    x: float
    y: float
    rssi_dbm: float
    probe_loss_pct: float


# Logs every cell has.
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

# Logs a cell has only when the feature that writes them ran.
OPTIONAL_STREAMS: dict[str, type[BaseModel]] = {
    "radio_health.jsonl": RadioHealthEvent,
    "video_mode.jsonl": VideoModeEvent,
    "mode_events.jsonl": ModeEvent,
    "breadcrumbs.jsonl": BreadcrumbEvent,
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


class NetworkEvent(BaseModel):
    """A change to one radio during a cell, timed from the start of measuring."""

    model_config = ConfigDict(extra="forbid")

    t_s: float = Field(ge=0)
    network: Radio
    action: Literal["blackout", "restore", "apply"]
    params: ConditionParams | None = None

    @model_validator(mode="after")
    def _only_apply_has_params(self) -> "NetworkEvent":
        if (self.action == "apply") != (self.params is not None):
            raise ValueError("params goes with action 'apply', and only with it")
        return self


class ConditionJson(BaseModel):
    model_config = ConfigDict(extra="forbid")

    condition_id: str
    profile: str
    rep: int
    params: ConditionParams
    # Keyed by side; on two-radio runs each side is keyed by radio in turn.
    readback: dict[str, dict[str, Any] | list[Any]]
    t_start_ns: int
    t_warm_ns: int
    t_end_ns: int
    backend: str
    git_sha: str
    image_id: str
    seed: int
    variant: str | None = None
    params_override: dict[str, dict[str, Any]] | None = None
    networks: dict[Radio, ConditionParams] | None = None
    events: list[NetworkEvent] | None = None

    @model_validator(mode="after")
    def _two_radios_are_described_as_two(self) -> "ConditionJson":
        if (self.profile == "tuned-dual") != (self.networks is not None):
            raise ValueError("networks goes with profile 'tuned-dual', and only with it")
        if self.networks is None:
            if self.events:
                raise ValueError("events change one of two radios, so they need networks")
            return self
        if set(self.networks) != {"radio900", "radio24"}:
            raise ValueError("networks must describe radio900 and radio24")
        for side, radios in self.readback.items():
            # A radio may be missing: the analysis marks such a cell as not checked.
            if not isinstance(radios, dict) or not set(radios) <= set(self.networks):
                raise ValueError(f"readback of {side} must be keyed by radio")
        return self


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
