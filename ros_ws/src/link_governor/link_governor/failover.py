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

Without health reports nobody would notice an outage. Video then goes to the
small pictures as well: too little video costs quality, full video on the
control radio can cost control of the rover.

Times are seconds on a clock that is never set back.
"""

from __future__ import annotations

from dataclasses import dataclass

FULL = "full"
THUMBNAIL = "thumbnail"

# An outage this soon after a return counts as the same unstable radio.
RELAPSE_S = 10.0
MAX_HOLD_FACTOR = 8
# A radio that is down and has been silent for this long was lost. One that
# answered a moment ago is starting or coming back: it counts as up only after
# three answers in a row, a tenth of a second apart.
LOST_AFTER_S = 0.5
# Reports come five times a second.
REPORTS_MISSING_S = 3.0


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
        self._reported_s: float | None = None
        self._returned_s: float | None = None

    def on_health(
        self, radio: str, up: bool, rtt_ms: float, now_s: float, silent_s: float | None
    ) -> bool:
        """Fold in one health report; True if the mode changed.

        ``silent_s`` is the time since the radio's last answer, or None if the
        link monitor has not had one yet.
        """
        if radio not in self._up_since:
            return False
        if not up:
            self._up_since[radio] = None
        elif self._up_since[radio] is None:
            self._up_since[radio] = now_s
        if radio != self.video_radio:
            return False
        self._reported_s = now_s
        self.video_rtt_ms = float(rtt_ms)
        if up:
            if self.mode == THUMBNAIL and self._up_for(radio, now_s) >= self._hold_s:
                self._returned_s = now_s
                self._switch(FULL, f"{radio} up")
                return True
        elif self.mode == FULL and self._outage_is_real(now_s, silent_s):
            relapse = self._returned_s is not None and now_s - self._returned_s < RELAPSE_S
            self._hold_s = (
                min(2.0 * self._hold_s, MAX_HOLD_FACTOR * self.recover_hold_s)
                if relapse
                else self.recover_hold_s
            )
            self._switch(THUMBNAIL, f"{radio} down")
            return True
        return False

    def check(self, now_s: float) -> bool:
        """Call regularly: notices that the reports stopped. True if the mode changed.

        Before the first report nothing is known, and full video goes on.
        """
        if self._reported_s is None or now_s - self._reported_s <= REPORTS_MISSING_S:
            return False
        self._reported_s = None
        self._up_since = dict.fromkeys(self._up_since)
        if self.mode == THUMBNAIL:
            return False
        self._hold_s = self.recover_hold_s
        self._switch(THUMBNAIL, "no health reports")
        return True

    @property
    def heard(self) -> bool:
        """Whether the health of the video radio is known."""
        return self._reported_s is not None

    @property
    def backup_up(self) -> bool:
        return self._up_since[self.backup_radio] is not None

    def _outage_is_real(self, now_s: float, silent_s: float | None) -> bool:
        """A radio counts as down before its first answer, which is no outage.

        While the base or the link monitor is still starting, neither radio has
        had an answer. Only when the other radio has been up for a while is
        this one really dead.
        """
        lost = silent_s is not None and silent_s >= LOST_AFTER_S
        return lost or self._up_for(self.backup_radio, now_s) >= self.recover_hold_s

    def _up_for(self, radio: str, now_s: float) -> float:
        since = self._up_since[radio]
        return -1.0 if since is None else now_s - since

    def _switch(self, mode: str, reason: str) -> None:
        self.mode = mode
        self.reason = reason
