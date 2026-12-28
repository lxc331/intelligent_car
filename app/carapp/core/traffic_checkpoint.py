"""Route-driven checkpoints fed by the sandbox traffic-light broadcast."""
from dataclasses import dataclass
import math
import time

from carapp.core.signal_receiver import (corrected_lamp_message, lamp_state,
                                         travel_axis)
from carapp.core.traffic_scene import limit_twist

GREEN_COUNTDOWN_STOP_SECONDS = 2.


@dataclass(frozen=True)
class TrafficCheckpoint:
    node_id: int
    x: float
    y: float

    def __post_init__(self):
        if isinstance(self.node_id, bool) or not isinstance(self.node_id, int):
            raise ValueError("红绿灯检查点节点编号无效")
        if not all(isinstance(value, (int, float)) and math.isfinite(value)
                   for value in (self.x, self.y)):
            raise ValueError("红绿灯检查点坐标无效")


def checkpoints_for_nodes(network, node_ids):
    """Ordered checkpoints from road-network nodes marked ``traffic_light``."""
    if network is None:
        return ()
    result = []
    for node_id in tuple(node_ids or ()):
        node = network.node(int(node_id))
        if getattr(node, "traffic_light", False):
            result.append(TrafficCheckpoint(node.id, node.x, node.y))
    return tuple(result)


@dataclass(frozen=True)
class TrafficCheckpointSettings:
    enabled: bool = True
    approach_distance: float = .20
    stop_distance: float = .10
    red_speed: float = .08
    settle_seconds: float = .3
    signal_timeout: float = 1.2

    def __post_init__(self):
        for name, value in (
                ("approach_distance", self.approach_distance),
                ("stop_distance", self.stop_distance),
                ("red_speed", self.red_speed),
                ("settle_seconds", self.settle_seconds),
                ("signal_timeout", self.signal_timeout)):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value)):
                raise ValueError("红绿灯检查点参数无效：" + name)
        if not .2 <= self.approach_distance <= 3.:
            raise ValueError("红绿灯检查点观察距离需在 0.2–3.0 m")
        if not .02 <= self.stop_distance <= min(.3, self.approach_distance):
            raise ValueError("红绿灯检查点停车距离需在 0.02–0.3 m")
        if not .02 <= self.red_speed <= .15:
            raise ValueError("红绿灯检查点减速需在 0.02–0.15 m/s")
        if not 0. <= self.settle_seconds <= 2.:
            raise ValueError("红绿灯检查点云台稳定时间需在 0–2 秒")
        if not .2 <= self.signal_timeout <= 3.:
            raise ValueError("红绿灯检查点广播超时需在 0.2–3 秒")

    @classmethod
    def from_config(cls, navigation=None, traffic=None):
        values = dict((navigation or {}).get("traffic_checkpoint") or {})
        def number(key, fallback):
            try:
                value = float(values.get(key, fallback))
            except (TypeError, ValueError, OverflowError):
                return fallback
            return value if math.isfinite(value) else fallback
        return cls(
            enabled=bool(values.get("enabled", True)),
            approach_distance=number("approach_distance", .20),
            stop_distance=number("stop_distance", .10),
            red_speed=number("red_speed", .08),
            settle_seconds=number("settle_seconds", .3),
            signal_timeout=number("signal_timeout", values.get("frame_timeout", 1.2)))


class TrafficCheckpointPolicy:
    """Approach one ordered checkpoint at a time and hold only at its stop line."""

    def __init__(self, settings=None):
        self.settings = settings or TrafficCheckpointSettings()
        self._cycle = None
        self._checkpoints = ()
        self._index = 0
        self._observing_since = None
        self._engaged = False
        self._red_latched = False
        self._axis = None
        self._last = self._empty()

    @staticmethod
    def _empty():
        return dict(enabled=False, blocked=False, observing=False,
                    speed_limit=None, reason="", checkpoint_node=None,
                    distance=None, at_checkpoint=False, red=False,
                    green=False, clear=False, signal_ready=False, signal_age=None,
                    signal_axis=None, signal_color=None, signal_countdown=None)

    def start(self, checkpoints):
        self._cycle = None
        parsed = tuple(checkpoints or ())
        if any(not isinstance(item, TrafficCheckpoint) for item in parsed):
            raise ValueError("红绿灯检查点数据无效")
        self._checkpoints = parsed
        self._index = 0
        self._observing_since = None
        self._engaged = False
        self._red_latched = False
        self._axis = None
        self._last = self._empty()
        return self

    def clear(self):
        self._cycle = None
        self._checkpoints = ()
        self._index = 0
        self._observing_since = None
        self._engaged = False
        self._red_latched = False
        self._axis = None
        self._last = self._empty()

    def cycle(self, stations, length, laps):
        """Match each visit to the car's unwrapped route distance, not just XY."""
        if not stations or len(stations) != len(self._checkpoints):
            raise ValueError("检查点与单圈路程不匹配")
        self._cycle = (stations, length, laps)
        self._lap = 0
        self._distance = 0.

    def _next(self):
        self._index += 1
        if self._cycle and self._index == len(self._checkpoints):
            self._lap += 1
            self._index = 0

    def sync_distance(self, distance):
        if not self._cycle or self._engaged:
            return
        self._distance = max(self._distance, distance)
        stations, length, laps = self._cycle
        # A listener enabled mid-run must not wait for already passed signals.
        lap = int(max(0., distance - .25) / length)
        if lap > self._lap:
            self._lap, self._index = lap, 0
        while self._lap * length + stations[self._index] < distance - .25:
            self._next()

    @property
    def active(self):
        if self._cycle:
            stations, length, laps = self._cycle
            at = self._lap * length + stations[self._index]
            return bool(self.settings.enabled and (not laps or at <= laps * length))
        return bool(self.settings.enabled and self._index < len(self._checkpoints))

    @property
    def axis(self):
        """The traffic axis latched for the current checkpoint, if any."""
        return self._axis

    def snapshot(self):
        return dict(self._last)

    @staticmethod
    def _age(value):
        return value if isinstance(value, (int, float)) and math.isfinite(value) else None

    def _hold_without_pose(self):
        if self._engaged:
            self._last = dict(
                enabled=True, blocked=True, observing=True,
                speed_limit=None,
                reason="红绿灯检查点：定位暂时不可用，保持停车",
                checkpoint_node=self._checkpoints[self._index].node_id,
                distance=None, at_checkpoint=False,
                red=bool(self._last.get("red")),
                green=bool(self._last.get("green")),
                clear=bool(self._last.get("clear")),
                signal_ready=bool(self._last.get("signal_ready")),
                signal_age=self._last.get("signal_age"),
                signal_axis=self._axis,
                signal_color=self._last.get("signal_color"),
                signal_countdown=self._last.get("signal_countdown"))
        else:
            self._last = self._empty()
        return self.snapshot()

    def update(self, pose, signal=None, now=None):
        signal = signal or {}
        now = 0. if now is None else float(now)
        if not self.active:
            self._observing_since = None
            self._last = self._empty()
            return self.snapshot()
        if pose is None:
            # Once a checkpoint is engaged, a temporary localization dropout
            # must not release a red-light hold and let the car move again.
            return self._hold_without_pose()
        try:
            x, y = float(pose[0]), float(pose[1])
        except (IndexError, TypeError, ValueError):
            return self._hold_without_pose()
        if not math.isfinite(x) or not math.isfinite(y):
            return self._hold_without_pose()
        checkpoint = self._checkpoints[self._index]
        if self._cycle and not self._engaged:
            stations, length, _ = self._cycle
            if self._lap * length + stations[self._index] - self._distance > .8:
                self._last = self._empty()
                return self.snapshot()
        distance = math.hypot(checkpoint.x - x, checkpoint.y - y)
        if distance <= self.settings.approach_distance:
            if not self._engaged:
                self._engaged = True
                self._axis = signal.get("axis") if signal.get("axis") in ("h", "v") else None
            if self._observing_since is None:
                self._observing_since = now
        elif not self._engaged:
            self._observing_since = None
            self._last = self._empty()
            return self.snapshot()
        age = self._age(signal.get("age"))
        signal_ready = (
            now - self._observing_since >= self.settings.settle_seconds
            and not signal.get("error")
            and bool(signal.get("available"))
            and age is not None
            and age <= self.settings.signal_timeout)
        red = bool(signal.get("red"))
        green = bool(signal.get("green"))
        clear = bool(signal.get("clear"))
        countdown = signal.get("countdown")
        at_checkpoint = distance < self.settings.stop_distance
        if self._red_latched:
            if not signal_ready or not clear:
                if not signal_ready:
                    reason = "红绿灯检查点：等待有效广播，停车"
                elif red:
                    reason = "红绿灯检查点：广播红灯/黄灯，停车"
                elif green and countdown is None:
                    reason = "红绿灯检查点：绿灯倒计时未就绪，停车"
                elif green:
                    reason = "红绿灯检查点：绿灯倒计时不足，停车"
                else:
                    reason = "红绿灯检查点：广播灯态未知，停车"
                self._last = dict(
                    enabled=True, blocked=True, observing=True,
                    speed_limit=None, reason=reason,
                    checkpoint_node=checkpoint.node_id, distance=distance,
                    at_checkpoint=at_checkpoint, red=red, green=green, clear=clear,
                    signal_ready=signal_ready, signal_age=age,
                    signal_axis=signal.get("axis"), signal_color=signal.get("color"),
                    signal_countdown=countdown)
                return self.snapshot()
            self._next()
            self._observing_since = None
            self._engaged = False
            self._red_latched = False
            old_axis = self._axis
            self._axis = None
            if self._index >= len(self._checkpoints):
                self._last = self._empty()
            else:
                self._last = dict(
                    enabled=True, blocked=False, observing=False,
                    speed_limit=None, reason="红绿灯检查点：已通过",
                    checkpoint_node=checkpoint.node_id,
                    distance=distance, at_checkpoint=at_checkpoint,
                    red=False, green=green, clear=True,
                    signal_ready=True, signal_age=age,
                    signal_axis=old_axis, signal_color=signal.get("color"),
                    signal_countdown=countdown)
            return self.snapshot()
        blocked = False
        speed_limit = None
        reason = "红绿灯检查点：正在观察"
        if at_checkpoint:
            if not signal_ready:
                blocked = True
                reason = "红绿灯检查点：等待有效广播，停车"
            elif red:
                blocked = True
                self._red_latched = True
                reason = "红绿灯检查点：广播红灯/黄灯，停车"
            elif clear:
                self._next()
                self._observing_since = None
                self._engaged = False
                old_axis = self._axis
                self._axis = None
                if self._index >= len(self._checkpoints):
                    self._last = self._empty()
                else:
                    self._last = dict(enabled=True, blocked=False, observing=False,
                                      speed_limit=None, reason="红绿灯检查点：已通过",
                                      checkpoint_node=checkpoint.node_id,
                                      distance=distance, at_checkpoint=True, red=False,
                                      green=green, clear=True, signal_ready=True, signal_age=age,
                                      signal_axis=old_axis,
                                      signal_color=signal.get("color"),
                                      signal_countdown=countdown)
                return self.snapshot()
            elif green and countdown is None:
                blocked = True
                self._red_latched = True
                reason = "红绿灯检查点：绿灯倒计时未就绪，停车"
            elif green:
                blocked = True
                self._red_latched = True
                reason = "红绿灯检查点：绿灯倒计时不足，停车"
            else:
                blocked = True
                reason = "红绿灯检查点：广播灯态未知，停车"
        elif self._engaged and distance > self.settings.approach_distance:
            # The pose may jump past the checkpoint after a short localization
            # delay. Keep the checkpoint engaged until a valid clear signal.
            if signal_ready and clear:
                self._next()
                self._observing_since = None
                self._engaged = False
                old_axis = self._axis
                self._axis = None
                if self._index >= len(self._checkpoints):
                    self._last = self._empty()
                else:
                    self._last = dict(
                        enabled=True, blocked=False, observing=False,
                        speed_limit=None, reason="红绿灯检查点：已通过",
                        checkpoint_node=checkpoint.node_id,
                        distance=distance, at_checkpoint=False,
                        red=False, green=green, clear=True,
                        signal_ready=True, signal_age=age,
                        signal_axis=old_axis, signal_color=signal.get("color"),
                        signal_countdown=countdown)
                return self.snapshot()
            blocked = True
            self._red_latched = bool(signal_ready and (red or green))
            if signal_ready and red:
                reason = "红绿灯检查点：广播红灯/黄灯，停车"
            elif signal_ready and green and countdown is None:
                reason = "红绿灯检查点：绿灯倒计时未就绪，停车"
            elif signal_ready and green:
                reason = "红绿灯检查点：绿灯倒计时不足，停车"
            else:
                reason = "红绿灯检查点：无法确认放行，停车"
        else:
            # The whole approach zone is a listening and low-speed zone. Waiting
            # for the first valid broadcast must not keep the car at cruise speed
            # until it is already at the stop line.
            speed_limit = self.settings.red_speed
            if signal_ready and red:
                reason = "前方红绿灯检查点：红灯/黄灯，低速接近并监听"
            elif signal_ready and green:
                reason = "前方红绿灯检查点：绿灯，低速接近并监听"
            else:
                reason = "前方红绿灯检查点：正在监听广播，低速接近"
        self._last = dict(enabled=True, blocked=blocked, observing=True,
                          speed_limit=speed_limit, reason=reason,
                          checkpoint_node=checkpoint.node_id, distance=distance,
                          at_checkpoint=at_checkpoint, red=red, green=green, clear=clear,
                          signal_ready=signal_ready, signal_age=age,
                          signal_axis=self._axis, signal_color=signal.get("color"),
                          signal_countdown=countdown)
        return self.snapshot()


class TrafficCheckpointObserver:
    """Read the shared sandbox broadcast for one ordered checkpoint route."""

    def __init__(self, snapshot, settings=None, clock=None):
        self.policy = TrafficCheckpointPolicy(settings)
        self.snapshot_source = snapshot
        self.clock = clock or time.monotonic

    def start(self, checkpoints):
        self.policy.start(checkpoints)

    def clear(self):
        self.policy.clear()

    def update(self, pose, now=None):
        now = self.clock() if now is None else now
        return self.policy.update(pose, self._signal(pose), now)

    def _signal(self, pose):
        try:
            snapshot = self.snapshot_source() or {}
        except Exception as exc:
            return dict(available=False, error=str(exc), age=None)
        state = corrected_lamp_message(snapshot.get("state") or {})
        axis = self.policy.axis or self._axis(pose)
        color = lamp_state(state.get(axis))
        countdown = self._countdown(state.get("countdown"))
        clear = (color == "green" and countdown is not None
                 and countdown > GREEN_COUNTDOWN_STOP_SECONDS)
        return dict(
            available=bool(state) and bool(color) and not snapshot.get("stale"),
            error=snapshot.get("error") or "",
            age=snapshot.get("age"),
            axis=axis,
            color=color or "",
            red=color in ("red", "yellow"),
            green=color == "green",
            clear=clear,
            countdown=countdown)

    @staticmethod
    def _countdown(value):
        try:
            countdown = float(value)
        except (TypeError, ValueError, OverflowError):
            return None
        if isinstance(value, bool) or not math.isfinite(countdown) or countdown < 0.:
            return None
        return int(math.ceil(countdown))

    @staticmethod
    def _axis(pose):
        try:
            yaw = float(pose[2])
        except (IndexError, TypeError, ValueError, OverflowError):
            return "h"
        return travel_axis(yaw)

    def snapshot(self):
        return self.policy.snapshot()

    def guard_motion(self, publish):
        return publish(bool(self.snapshot().get("blocked")))

    def guard_twist(self, vx, vy, wz, publish):
        state = self.snapshot()
        if state.get("blocked"):
            return publish(0., 0., 0.)
        limit = state.get("speed_limit")
        if limit is None:
            return publish(vx, vy, wz)
        return publish(*limit_twist(vx, vy, wz, limit))

    def close(self):
        self.clear()
