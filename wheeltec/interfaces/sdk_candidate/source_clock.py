"""Conservative source-time gate; no ROS, networking, time setting or sync proof."""
import time

from readonly_state import number


EPOCH_FLOOR_NS = 946684800 * 10**9


class SourceClockGuard:
    """Operator review + host continuity + Header window, never automatic trust.

    Host anomalies latch for this instance. Restart/review after fixing clocks;
    a later plausible date must not silently reapprove cached observations.
    Thresholds are trial configuration, not certified vehicle timing limits.
    """

    def __init__(self, *, reviewed=False, wall_time_ns=time.time_ns,
                 monotonic=time.monotonic, jump_tolerance_s=.5,
                 max_source_age_s=2., max_future_s=.1):
        if type(reviewed) is not bool:
            raise ValueError("reviewed must be an explicit bool")
        self.reviewed = reviewed
        self.wall_time_ns, self.monotonic = wall_time_ns, monotonic
        self.jump_tolerance_s = number(jump_tolerance_s)
        self.max_source_age_s, self.max_future_s = number(max_source_age_s), number(max_future_s)
        if min(self.jump_tolerance_s, self.max_source_age_s, self.max_future_s) <= 0:
            raise ValueError("clock thresholds must be positive")
        self._anchor = self._last_mono = self._wall = self._failure = None

    def _verdict(self, validity, reason):
        return dict(validity=validity, reason=reason, review_claimed=self.reviewed)

    def poll(self):
        if self._failure is not None:
            return self._verdict(False, self._failure)
        try:
            mono, wall = number(self.monotonic()), self.wall_time_ns()
            if type(wall) is not int or mono < 0 or wall < 0:
                raise ValueError("invalid clock reading")
        except Exception:
            self._failure = "clock_read_failed"
        else:
            self._wall = wall
            if wall < EPOCH_FLOOR_NS:
                self._failure = "host_clock_epoch_era"
            elif self._last_mono is not None and mono < self._last_mono:
                self._failure = "monotonic_clock_regressed"
            elif self._anchor is not None:
                anchor_mono, anchor_wall = self._anchor
                drift = (wall - anchor_wall) / 10**9 - (mono - anchor_mono)
                if abs(drift) >= self.jump_tolerance_s:
                    self._failure = "wall_clock_discontinuity"
            if self._anchor is None:
                self._anchor = mono, wall
            self._last_mono = mono
        if self._failure is not None:
            return self._verdict(False, self._failure)
        return self._verdict(True, None) if self.reviewed else self._verdict(None, "clock_review_required")

    def check_stamp(self, stamp_ns):
        verdict = self.poll()
        if verdict["validity"] is False:
            return verdict
        if type(stamp_ns) is not int or stamp_ns < 0:
            return self._verdict(False, "invalid_source_time")
        if stamp_ns < EPOCH_FLOOR_NS:
            return self._verdict(False, "source_clock_epoch_era")
        age = (self._wall - stamp_ns) / 10**9
        if age >= self.max_source_age_s:
            return self._verdict(False, "source_time_too_old")
        if age < -self.max_future_s:
            return self._verdict(False, "source_time_in_future")
        return verdict
