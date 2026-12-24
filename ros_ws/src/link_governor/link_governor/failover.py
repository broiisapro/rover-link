"""When to send small pictures instead of full video (FR-2.3).

On a profile with two radios, full video and science use the fast one. When
that radio goes down, video continues as small pictures over the other radio,
and returns once the fast one is back.

Both decisions come from the link monitor's health reports, which need an answer
from the base. What the rover itself still receives proves nothing: a link can
work in one direction only.

Going down is acted on at once, because the monitor has already waited for a
stretch without answers. Coming back takes ``recover_hold_ms`` of unbroken
health. A radio that fails again soon after a return was not really back, so the
next return takes twice as long, up to eight times.
"""

from __future__ import annotations

from dataclasses import dataclass

FULL = "full"
THUMBNAIL = "thumbnail"

# An outage this soon after a return counts as the same unstable radio.
RELAPSE_S = 10.0
MAX_HOLD_FACTOR = 8


@dataclass(frozen=True)
class VideoLink:
    """The link measurements the governor needs, for the radio video uses."""

    rtt_p50_ms: float
    rx_kbps: float


class FailoverControl:
    """Chooses the video mode from the health reports of both radios."""

    def __init__(self, video_radio: str, backup_radio: str, recover_hold_ms: int) -> None:
        self.video_radio = video_radio
        self.backup_radio = backup_radio
        self.recover_hold_s = recover_hold_ms / 1000.0
        self.mode = FULL
        self.reason = "start"
        self.video_rtt_ms = float("nan")
        self._hold_s = self.recover_hold_s
        self._up_since: dict[str, float | None] = {video_radio: None, backup_radio: None}
        self._video_radio_was_up = False
        self._returned_s: float | None = None

    def on_health(self, radio: str, up: bool, rtt_ms: float, now_s: float) -> bool:
        """Fold in one health report; True if the mode changed."""
        if radio not in self._up_since:
            return False
        if not up:
            self._up_since[radio] = None
        elif self._up_since[radio] is None:
            self._up_since[radio] = now_s
        if radio != self.video_radio:
            return False
        self.video_rtt_ms = float(rtt_ms)
        if up:
            self._video_radio_was_up = True
            if self.mode == THUMBNAIL and self._up_for(radio, now_s) >= self._hold_s:
                self._returned_s = now_s
                self._switch(FULL, f"{radio} up")
                return True
        elif self.mode == FULL and self._outage_is_real(now_s):
            relapse = self._returned_s is not None and now_s - self._returned_s < RELAPSE_S
            self._hold_s = (
                min(2.0 * self._hold_s, MAX_HOLD_FACTOR * self.recover_hold_s)
                if relapse
                else self.recover_hold_s
            )
            self._switch(THUMBNAIL, f"{radio} down")
            return True
        return False

    @property
    def backup_up(self) -> bool:
        return self._up_since[self.backup_radio] is not None

    def _outage_is_real(self, now_s: float) -> bool:
        """A radio counts as down before its first answer, which is no outage.

        While the base is still starting, neither radio gets an answer. Only
        when the other radio has been up for a while is this one really dead.
        """
        return self._video_radio_was_up or (
            self._up_for(self.backup_radio, now_s) >= self.recover_hold_s
        )

    def _up_for(self, radio: str, now_s: float) -> float:
        since = self._up_since[radio]
        return -1.0 if since is None else now_s - since

    def _switch(self, mode: str, reason: str) -> None:
        self.mode = mode
        self.reason = reason
