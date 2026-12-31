"""Longitudinal-only cruise limiter. No ROS dependencies or command ownership."""
from __future__ import annotations

from dataclasses import dataclass
import math
import time

from cruise_control import CruiseControl
from route_controller import ACCEL_MPS2, finite, min_front_range


@dataclass(frozen=True)
class Profile:
    laser_x: float = .11       # from rear axle, metres
    nose_x: float = .25
    half_width: float = .11    # 9 cm body + 2 cm each side
    slow_span: float = .30     # beyond the dynamic stop radius
    outward_deadband: float = .015
    release_gap: float = .06
    clear_frames: int = 3
    clear_beams: int = 3      # a lone distant echo cannot authorize a restart
    crawl: float = .035
    accel: float = ACCEL_MPS2
    max_age: float = .25


PROFILES = {"wheeltec-01": Profile(), "wheeltec-02": Profile()}


def distances(scan, k, profile):
    """Return legacy sector and predicted nose corridor ranges, both laser-relative."""
    a, step = scan.angle_min, scan.angle_increment
    if (scan.header.frame_id.lstrip("/") != "laser" or not finite(a)
            or not finite(step) or not 0 < abs(step) <= math.radians(5)
            or not finite(scan.range_min) or not finite(scan.range_max)
            or not 0 <= scan.range_min < scan.range_max):
        return None, None, 0
    low, high = max(.08, scan.range_min), min(6., scan.range_max)
    sector = min_front_range(scan.ranges, a, step, min_valid_m=low, max_valid_m=high)
    best = None
    beams = 0
    # Under constant curvature the nose centre traces a circle about (0, 1/k).
    # Compare scaled radii; restrict to the forward, near portion of that arc.
    radius = math.hypot(1., k * profile.nose_x)
    for i, r in enumerate(scan.ranges):
        if not finite(r) or not low <= r <= high:
            continue
        angle = a + i * step
        if beams < profile.clear_beams and math.cos(angle) >= math.cos(math.radians(18)):
            beams += 1
        if r > 1. or (best is not None and r >= best):
            continue
        x, y = r * math.cos(angle), r * math.sin(angle)
        if x <= 1e-6:
            continue
        x += profile.laser_x
        if abs(k) < .01 or x - profile.nose_x + k*profile.nose_x*y < 0:
            # Behind the start of the nose arc, don't extend it into a side wall.
            offset = abs(y)
        else:
            # Dot product with the initial nose radius: at most a quarter turn.
            if 1 - k*y + k*k*profile.nose_x*x < 0:
                continue
            offset = abs(math.hypot(k*x, 1-k*y) - radius) / abs(k)
        if offset <= profile.half_width:
            best = float(r)
    return sector, best, beams


class FollowingCruise(CruiseControl):
    """Use the existing arbiter unchanged; only reduce its final cruise output."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.profile = PROFILES[self.vid]
        self.legacy = getattr(self.args, "legacy_obstacle", False)
        self.stamp = self.expires = 0
        self.bad_scan = False
        self.sector = self.corridor = None
        self.limit_range = None
        self.curvature = self.clear = 0
        self.waiting = False
        self.last_tick = None
        self.phase = "inactive"

    def observe(self, scan, ros_ns):
        """Called once per ROS callback, including between two control ticks."""
        with self.lock:
            t = scan.header.stamp
            stamp = t.sec * 10**9 + t.nanosec
            age = (ros_ns - stamp) / 1e9
            now = time.monotonic()
            p = self.profile
            sector, corridor, beams = distances(scan, self.curvature, p)
            if sector is None or stamp <= 0 or stamp < self.stamp or not 0 <= age < p.max_age:
                self.bad_scan = True
                self.clear = self.expires = 0
                return
            if stamp == self.stamp:
                if sector != self.sector:
                    self.bad_scan = True  # inconsistent sector under one timestamp
                return  # never refresh expiry or count a repeated frame
            if self.stamp and now >= self.expires:
                self.clear = 0
                if self.mode == "cruising":
                    self.bad_scan = True
            self.stamp, self.expires = stamp, now + p.max_age - age
            # A closer return always wins. Require two open scans for a jump
            # away, and ignore small outward jitter. Never filter the stop path.
            if corridor is None:
                if self.corridor is None:
                    self.limit_range = None
            elif self.limit_range is None or corridor <= self.limit_range:
                self.limit_range = corridor
            else:
                confirmed = min(corridor, self.corridor or corridor)
                if confirmed >= self.limit_range + p.outward_deadband:
                    self.limit_range = confirmed
            self.sector, self.corridor = sector, corridor
            if self.mode == "cruising":
                if beams < p.clear_beams:
                    self.clear = 0
                self.check_range(new_frame=beams >= p.clear_beams)

    def check_range(self, *, new_frame):
        p = self.profile
        distance = self.sector
        if self.corridor is not None and not self.legacy:
            distance = min(distance, self.corridor)
        if distance <= self.stop_range + 1e-6:  # LaserScan uses float32
            self.waiting = True
            self.clear = 0
        elif self.waiting:
            gap = .04 if self.legacy else p.release_gap
            if distance < self.stop_range + gap:
                self.clear = 0
            elif new_frame:
                self.clear = min(p.clear_frames, self.clear + 1)

    def tick(self, pose, voltage, front, fault, sensors=None):
        with self.lock:
            if self.mode == "cruising" and not fault:
                if self.bad_scan or time.monotonic() >= self.expires or not finite(front):
                    fault = "scan_stale_or_invalid"
            self.bad_scan = False
            super().tick(pose, voltage, front, fault, sensors)

    def publish(self, vx, wz):
        # halt() changes mode before publishing zero. Never retain an auto command
        # across a stop, manual takeover or loss of the heartbeat.
        if self.mode != "cruising":
            self.last_tick = None
            self.curvature = self.clear = 0
            self.waiting = False
            self.phase = "inactive"
            return super().publish(vx, wz)

        p = self.profile
        now = time.monotonic()
        dt = .05 if self.last_tick is None else min(.1, max(0., now - self.last_tick))
        self.last_tick = now
        if vx > 0:
            self.curvature = wz / vx
        self.check_range(new_frame=False)  # recheck against this tick's braking radius
        if self.obstacle and not self.waiting:
            self.waiting = True
            self.clear = 0
        if (self.waiting and self.phase == "waiting" and self.clear >= p.clear_frames
                and not self.obstacle and self.sensors.get("stopped")):
            self.waiting = False
            self.clear = 0
        if self.waiting:
            if not self.reason:
                self.reason = "obstacle"
            self.paused = True
            self.tracker.reset_speed()
            self.phase = "waiting"
            return super().publish(0., 0.)
        if vx <= 0:
            self.phase = "paused"
            return super().publish(0., 0.)

        target = vx
        self.phase = "cruise"
        if not self.legacy:
            if self.limit_range is not None:
                space = self.limit_range - self.stop_range
                fraction = min(1., max(0., space / p.slow_span))
                cap = p.crawl + fraction * (self.tracker.v_cruise_mps - p.crawl)
                if cap < target:
                    target = cap
                    self.phase = "following" if fraction <= .5 else "slowing"
            ramp = self.output[0] + p.accel * dt
            if ramp < target:
                self.phase = "recovering"
                target = max(0., ramp)
        super().publish(target, wz * target / vx)

    def status(self):
        with self.lock:
            result = super().status()
            active = self.mode == "cruising" and time.monotonic() < self.expires
            result["following"] = dict(
                strategy="legacy" if self.legacy else "corridor",
                phase=self.phase if active else "inactive",
                corridor_m=self.corridor if active else None,
                clear_frames=self.clear if active else 0,
                target_mps=result["linear_x"] if active else None)
            if active and self.waiting:
                result["front_blocked"] = True
            return result
