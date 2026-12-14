"""Vision-gated radar trigger and closed-loop joint-avoidance motion sequence."""
from dataclasses import dataclass
import math


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def joint_approach_speed_limit(distance, *, trigger_distance, slow_distance,
                               base_speed, minimum_speed=.02):
    """Linearly reduce speed between the slow and trigger distances."""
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
    if distance > slow_distance:
        return None
    if distance <= trigger_distance:
        return minimum_speed
    span = slow_distance - trigger_distance
    if span <= 0:
        return minimum_speed
    ratio = max(0., min(1., (distance - trigger_distance) / span))
    return max(minimum_speed, min(base_speed, base_speed * ratio))


@dataclass(frozen=True)
class JointAvoidSettings:
    enabled: bool = True
    cone_frames: int = 3
    cone_hold: float = 1.5
    radar_distance: float = .35
    slow_distance: float = .48
    radar_confirm: float = .20
    cooldown: float = 3.
    linear_speed: float = .06
    angular_speed: float = .35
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
        self._seen_at = None
        self._confirmed = False
        self._hit_at = None
        self._triggered = False
        self._cooldown_until = 0.
        self._last_distance = None
        self._last_reason = "等待红色锥桶"

    def observe(self, *, cone_visible, front_distance, now,
                vision_fresh=True, radar_fresh=True):
        if not self.settings.enabled:
            self._last_reason = "联合避障未启用"
            return False
        if vision_fresh:
            if cone_visible:
                self._streak += 1
                self._seen_at = now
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
        if distance is None or not math.isfinite(distance):
            self._hit_at = None
            self._last_reason = "正前方无有效雷达距离"
            return False
        if distance > self.settings.radar_distance:
            self._hit_at = None
            self._last_reason = "正前方距离 %.2f m" % distance
            return False
        if self._hit_at is None:
            self._hit_at = now
        elapsed = max(0., now - self._hit_at)
        if elapsed + 1e-9 < self.settings.radar_confirm:
            self._last_reason = "前方 %.2f m，确认 %.1f/%.1f 秒" % (
                distance, elapsed, self.settings.radar_confirm)
            return False
        self._triggered = True
        self._last_reason = "前方 %.2f m 无法通过，启动联合避障" % distance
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
            "front_distance": self._last_distance,
            "reason": self._last_reason,
            "cooldown": self._cooldown_until > 0.,
        }


@dataclass(frozen=True)
class JointMotionStep:
    kind: str
    value: float
    label: str


JOINT_MOTION_STEPS = (
    JointMotionStep("rotate", math.radians(50.), "原地逆时针旋转50°"),
    JointMotionStep("forward", .40, "前进0.40m"),
    JointMotionStep("rotate", -math.radians(50.), "原地顺时针旋转50°"),
    JointMotionStep("forward", .35, "前进0.35m"),
    JointMotionStep("rotate", -math.radians(50.), "原地顺时针旋转50°"),
    JointMotionStep("forward", .33, "前进0.33m"),
    JointMotionStep("rotate", math.radians(50.), "原地逆时针旋转50°"),
)


class JointAvoidSequence:
    """Closed-loop step controller driven by map/base pose samples."""

    def __init__(self, settings=None, steps=JOINT_MOTION_STEPS):
        self.settings = settings or JointAvoidSettings()
        self.steps = tuple(steps)
        self.angle_tolerance = .025
        self.distance_tolerance = .012
        self.settle_seconds = .25
        self.step_timeout = 15.
        self.reset()

    def reset(self):
        self.index = -1
        self.phase = "idle"
        self.done = False
        self.failed = ""
        self._target_yaw = 0.
        self._origin = None
        self._axis = (1., 0.)
        self._deadline = 0.
        self._settle_at = 0.

    def begin(self, pose, now):
        self.reset()
        if pose is None or len(pose) < 3:
            self.failed = "避障开始时没有有效定位"
            return self.snapshot()
        self._enter(0, pose, now)
        return self.snapshot()

    def _enter(self, index, pose, now):
        self.index = index
        self.phase = "active"
        self._deadline = now + self.step_timeout
        step = self.steps[index]
        if step.kind == "rotate":
            self._target_yaw = wrap_angle(float(pose[2]) + step.value)
        else:
            self._origin = (float(pose[0]), float(pose[1]), float(pose[2]))
            self._axis = (math.cos(pose[2]), math.sin(pose[2]))
            self._target_yaw = float(pose[2])

    def _finish_step(self, now):
        self.phase = "settling"
        self._settle_at = now + self.settle_seconds

    def extend_deadline(self, now):
        """Keep an active step alive while an external safety hold is present."""
        if self.phase == "active":
            self._deadline = max(self._deadline, now + self.step_timeout)

    def update(self, pose, now):
        if self.done or self.failed:
            return self.snapshot()
        if pose is None or len(pose) < 3:
            self.failed = "避障过程中定位丢失"
            return self.snapshot()
        if self.phase == "settling":
            if now < self._settle_at:
                return self.snapshot()
            if self.index + 1 >= len(self.steps):
                self.done = True
                self.phase = "done"
                return self.snapshot()
            self._enter(self.index + 1, pose, now)
        if now > self._deadline:
            self.failed = "避障动作超时"
            return self.snapshot()
        step = self.steps[self.index]
        if step.kind == "rotate":
            error = wrap_angle(self._target_yaw - float(pose[2]))
            if abs(error) <= self.angle_tolerance:
                self._finish_step(now)
                return self.snapshot()
            magnitude = max(.10, min(self.settings.angular_speed, abs(error) * 1.5))
            command = (0., 0., math.copysign(magnitude, error))
        else:
            dx = float(pose[0]) - self._origin[0]
            dy = float(pose[1]) - self._origin[1]
            progress = dx * self._axis[0] + dy * self._axis[1]
            if progress >= step.value - self.distance_tolerance:
                self._finish_step(now)
                return self.snapshot()
            heading_error = wrap_angle(self._target_yaw - float(pose[2]))
            angular = max(-.12, min(.12, heading_error * 1.4))
            linear = 0. if abs(heading_error) > .18 else self.settings.linear_speed
            command = (linear, 0., angular)
        self._last_command = command
        return self.snapshot()

    def snapshot(self):
        step = self.steps[self.index] if 0 <= self.index < len(self.steps) else None
        return {
            "done": self.done,
            "failed": self.failed,
            "phase": self.phase,
            "index": self.index,
            "count": len(self.steps),
            "step": step.label if step else "",
            "command": getattr(self, "_last_command", None) if self.phase == "active" else (0., 0., 0.),
            "progress": 0. if self.index < 0 else self.index / float(len(self.steps)),
        }
