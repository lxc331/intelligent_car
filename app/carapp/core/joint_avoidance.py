"""Vision-gated radar trigger and closed-loop joint-avoidance motion sequence."""
from dataclasses import dataclass
import math

if __package__:
    from .joint_curve import DEFAULT_CENTRE, LATE_LENGTH, LENGTH, local, quartic
    from .route_speed import JOINT_SPEED, approach_limit, brake_span
else:  # standalone car-side session
    from joint_curve import DEFAULT_CENTRE, LATE_LENGTH, LENGTH, local, quartic
    from route_speed import JOINT_SPEED, approach_limit, brake_span


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def joint_approach(distance, *, trigger_distance, slow_distance,
                   base_speed, minimum_speed=JOINT_SPEED):
    """Return (distance ceiling, deceleration) for a confirmed cone."""
    try:
        distance = float(distance)
        trigger_distance = float(trigger_distance)
        slow_distance = float(slow_distance)
        base_speed = float(base_speed)
        minimum_speed = float(minimum_speed)
    except (TypeError, ValueError, OverflowError):
        return None
    if not all(math.isfinite(value) for value in (
            distance, trigger_distance, slow_distance, base_speed, minimum_speed)):
        return None
    if distance <= 0. or min(base_speed, minimum_speed) <= 0.:
        return None
    target = min(base_speed, minimum_speed, JOINT_SPEED)
    # Keep the configured window at ordinary speeds. Only the approach can
    # start earlier; radar confirmation and the curve entry stay unchanged.
    span = max(slow_distance - trigger_distance, brake_span(base_speed, target))
    cap = approach_limit(distance - trigger_distance, span, base_speed, target)
    if cap is None:
        return None
    return cap, (base_speed**2 - target**2) / (2. * span)


def joint_approach_speed_limit(distance, *, trigger_distance, slow_distance,
                               base_speed, minimum_speed=JOINT_SPEED):
    """Desktop view of the same ceiling used by the live owner."""
    approach = joint_approach(distance, trigger_distance=trigger_distance,
                              slow_distance=slow_distance, base_speed=base_speed,
                              minimum_speed=minimum_speed)
    return approach[0] if approach else None


@dataclass(frozen=True)
class JointAvoidSettings:
    enabled: bool = True
    cone_frames: int = 3
    cone_hold: float = 1.5
    radar_distance: float = .57
    slow_distance: float = .90
    radar_confirm: float = .20
    cooldown: float = 3.
    linear_speed: float = JOINT_SPEED
    angular_speed: float = .65
    model: str = ""
    confidence: float = .25
    imgsz: int = 320

    def __post_init__(self):
        for name, value in (("cone_hold", self.cone_hold),
                            ("radar_distance", self.radar_distance),
                            ("slow_distance", self.slow_distance),
                            ("radar_confirm", self.radar_confirm),
                            ("cooldown", self.cooldown),
                            ("linear_speed", self.linear_speed),
                            ("angular_speed", self.angular_speed),
                            ("confidence", self.confidence)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError("联合避障参数无效：" + name)
        if isinstance(self.cone_frames, bool) or not isinstance(self.cone_frames, int):
            raise ValueError("红色锥桶确认帧数无效")
        if not 1 <= self.cone_frames <= 10:
            raise ValueError("红色锥桶确认帧数需在 1–10 帧")
        if not 0. <= self.cone_hold <= 5.:
            raise ValueError("红色锥桶保持时间需在 0–5 秒")
        if not .10 <= self.radar_distance <= .60:
            raise ValueError("雷达触发距离需在 0.10–0.60 米")
        if not self.radar_distance < self.slow_distance <= 1.:
            raise ValueError("雷达减速距离必须大于触发距离且不超过 1 米")
        if not .05 <= self.radar_confirm <= 1.:
            raise ValueError("雷达确认时间需在 0.05–1 秒")
        if not 0. <= self.cooldown <= 30.:
            raise ValueError("避障冷却时间需在 0–30 秒")
        if not .02 <= self.linear_speed <= .15:
            raise ValueError("避障线速度需在 0.02–0.15 m/s")
        if not .10 <= self.angular_speed <= 1.0:
            raise ValueError("避障角速度需在 0.10–1.0 rad/s")
        if not 0. < self.confidence <= 1.:
            raise ValueError("红色锥桶模型置信度需在 0–1")
        if isinstance(self.imgsz, bool) or not isinstance(self.imgsz, int) or not 128 <= self.imgsz <= 1280:
            raise ValueError("红色锥桶模型输入尺寸无效")


class VisualRadarGate:
    """Confirm a cone, then require a stable short-range radar reading."""

    def __init__(self, settings=None):
        self.settings = settings or JointAvoidSettings()
        self.reset()

    def reset(self):
        self._streak = 0
        self._frame_at = None
        self._seen_at = None
        self._confirmed = False
        self._hit_at = None
        self._triggered = False
        self._cooldown_until = 0.
        self._last_distance = None
        self._last_reason = "等待红色锥桶"

    def observe(self, *, cone_visible, front_distance, now,
                vision_fresh=True, radar_fresh=True, frame_at=None, trigger_enabled=True):
        if not self.settings.enabled:
            self._last_reason = "联合避障未启用"
            return False
        if not vision_fresh:
            self._streak = 0
        if vision_fresh and (frame_at is None or frame_at != self._frame_at):
            self._frame_at = frame_at
            if cone_visible:
                self._streak += 1
                self._seen_at = now if frame_at is None else frame_at
                if self._streak >= self.settings.cone_frames:
                    self._confirmed = True
            else:
                self._streak = 0
        if (self._confirmed and self._seen_at is not None
                and now - self._seen_at > self.settings.cone_hold):
            self._confirmed = False
        cone_active = bool(self._confirmed)
        self._last_distance = front_distance
        if self._triggered:
            self._last_reason = "避障流程执行中"
            return False
        if now < self._cooldown_until:
            self._hit_at = None
            self._last_reason = "避障完成，等待冷却"
            return False
        self._cooldown_until = 0.
        if not cone_active:
            self._hit_at = None
            self._last_reason = "等待红色锥桶确认"
            return False
        if not radar_fresh:
            self._hit_at = None
            self._last_reason = "雷达数据未就绪"
            return False
        try:
            distance = float(front_distance)
        except (TypeError, ValueError, OverflowError):
            distance = None
        if distance is None or not math.isfinite(distance) or distance <= 0.:
            self._hit_at = None
            self._last_reason = "正前方无有效雷达距离"
            return False
        if distance > self.settings.slow_distance:
            self._hit_at = None
            self._last_reason = "正前方距离 %.2f m" % distance
            return False
        if self._hit_at is None:
            self._hit_at = now
        if distance > self.settings.radar_distance:
            self._last_reason = "前方红色锥桶 %.2f m，减速接近" % distance
            return False
        elapsed = max(0., now - self._hit_at)
        if elapsed + 1e-9 < self.settings.radar_confirm:
            self._last_reason = "前方 %.2f m，确认 %.1f/%.1f 秒" % (
                distance, elapsed, self.settings.radar_confirm)
            return False
        if not trigger_enabled:
            self._last_reason = '前方红色锥桶，等待车端雷达确认'
            return False
        self._triggered = True
        self._last_reason = "前方 %.2f m，准备向左曲线避障" % distance
        return True

    def cancel_trigger(self):
        self._triggered = False
        self._hit_at = None

    def complete(self, now):
        self._triggered = False
        self._hit_at = None
        self._seen_at = None
        self._streak = 0
        self._confirmed = False
        self._cooldown_until = now + self.settings.cooldown
        self._last_reason = "联合避障完成，剩余路线恢复"

    def snapshot(self):
        return {
            "enabled": bool(self.settings.enabled),
            "triggered": self._triggered,
            "cone_streak": self._streak,
            "cone_active": bool(self._confirmed),
            "cone_at": self._seen_at,
            "front_distance": self._last_distance,
            "reason": self._last_reason,
            "cooldown": self._cooldown_until > 0.,
        }


@dataclass(frozen=True)
class JointMotionStep:
    kind: str
    value: float
    label: str


JOINT_MOTION_STEPS = (JointMotionStep("quartic", LENGTH, "向左沿四次曲线绕行"),)


class JointAvoidSequence:
    """Pose feedback in the entry frame; no time-based segments or settle stops."""

    def __init__(self, settings=None, steps=JOINT_MOTION_STEPS, *, centre=DEFAULT_CENTRE, late=False):
        self.settings = settings or JointAvoidSettings()
        self.centre = centre
        if tuple(steps) != JOINT_MOTION_STEPS:
            raise ValueError('联合避障只支持左绕四次曲线')
        self.late = late
        self.length = LATE_LENGTH if late else LENGTH
        self.steps = (JointMotionStep("quartic", self.length, JOINT_MOTION_STEPS[0].label),)
        self.reset()

    def reset(self):
        self.origin = None
        self.done = False
        self.failed = ''
        self.progress = 0.
        self.command = (0., 0., 0.)
        self._deadline = 0.
        self._last_at = None

    def _fail(self, reason):
        self.failed = reason
        self.command = (0., 0., 0.)
        return self.snapshot()

    @staticmethod
    def _valid(pose):
        return (isinstance(pose, (list, tuple)) and len(pose) == 3
                and all(isinstance(v, (float, int)) and math.isfinite(v) for v in pose))

    def begin(self, pose, now):
        self.reset()
        if not self._valid(pose):
            return self._fail('避障开始时没有有效定位')
        self.origin = tuple(pose)
        self._deadline = now + 2. * self.length / self.settings.linear_speed + 3.
        return self.update(pose, now)

    def extend_deadline(self, now):
        if self._last_at is not None:
            self._deadline += max(0., now - self._last_at)
            self._last_at = now

    def update(self, pose, now, speed_limit=None):
        if self.done or self.failed:
            return self.snapshot()
        if not self.origin or not self._valid(pose):
            return self._fail('避障过程中定位丢失')
        if now > self._deadline:
            return self._fail('避障曲线跟踪超时')
        x, y = local(self.origin, pose)
        if x < -.04 or x > self.length + .05 or x < self.progress * self.length - .05:
            return self._fail('避障纵向定位异常')
        target_y, heading, _ = quartic(x, self.centre, late=self.late)
        error = target_y - y
        yaw_error = wrap_angle(self.origin[2] + heading - pose[2])
        self.progress = min(1., max(self.progress, x / self.length))
        speed = self.settings.linear_speed
        if speed_limit is not None:
            speed = min(speed, speed_limit)
        # Feed forward the signed curvature, correcting tangent and cross-track
        # errors per metre, so an external speed cap does not change the arc.
        # The owner holds a command for 50 ms. Sample curvature halfway
        # through that interval instead of lagging a changing tangent.
        step = .05 * speed * math.cos(heading)
        if step > 0. and x + step >= self.length:
            # Only the part of the last command before the exit should turn.
            curvature = -heading / (.05 * speed)
        else:
            curvature = quartic(x + .5 * step, self.centre, late=self.late)[2]
        k = curvature + 18. * yaw_error + 80. * error * math.cos(heading)
        if x >= self.length:
            self.done = True
            k = 0.  # hand off at positive forward speed, tangent to the exit
        if abs(k) > 1e-8:
            speed = min(speed, self.settings.angular_speed / abs(k))
        if self._last_at is not None:
            self._deadline += max(0., now - self._last_at) * (1. - speed / self.settings.linear_speed)
        self._last_at = now
        self.command = (speed, 0., speed * k)
        return self.snapshot()

    def snapshot(self):
        phase = ('failed' if self.failed else 'done' if self.done else
                 'active' if self.origin else 'idle')
        return dict(done=self.done, failed=self.failed, phase=phase,
                    index=0 if self.origin else -1, count=1,
                    step=self.steps[0].label if self.origin else '',
                    command=self.command, progress=self.progress)
