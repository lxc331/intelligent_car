"""Sandbox FollowPath steering phases. Also uploaded without the desktop package."""
import math
import time

if __package__:
    from .route_speed import ACCEL
    from .road_steering import (BLEND_DISTANCE, LOOKAHEAD, MAX_LOOKAHEAD, lookahead_target,
                                predict_return, straight_section)
else:
    from route_speed import ACCEL
    from road_steering import (BLEND_DISTANCE, LOOKAHEAD, MAX_LOOKAHEAD, lookahead_target,
                               predict_return, straight_section)


CONTROL_HZ = 20.
START_ANGLE = math.radians(45.)
ALIGN_ANGLE = .15
# Keep the start and moving thresholds in sync with the controller.
TRACK_ANGLE = START_ANGLE
ANGULAR_LIMIT = .45
PREVIEW_STEP = .01


def curve_radius(speed):
    # Match the active linear target to the yaw budget, including in bends.
    # A fixed 0.30 m floor slows even a feasible 0.10 m/s arc a second time.
    return max(.20, speed / ANGULAR_LIMIT)


def _preview_point(path, index, pose, lookahead):
    """Bearing and actual distance to RPP's first forward circle crossing."""
    x, y, yaw = pose
    a = complex(path[index][0] - x, path[index][1] - y)
    for i in range(index + 1, len(path)):
        if abs(a) >= lookahead:
            break
        b = complex(path[i][0] - x, path[i][1] - y)
        if abs(b) >= lookahead:
            # a is inside the circle, so the positive root lies on this segment.
            delta = b - a
            proj = (a.conjugate() * delta).real
            norm = abs(delta) ** 2
            a += delta * ((math.sqrt(proj*proj + norm*(lookahead**2 - abs(a)**2)) - proj) / norm)
            break
        a = b
    # Let the goal checker and RPP handle final yaw, including a goal behind us.
    distance = abs(a)
    if distance <= .06:
        return None, distance
    return math.remainder(math.atan2(a.imag, a.real) - yaw, math.tau), distance


def heading_error(path, index, pose, lookahead=LOOKAHEAD):
    return _preview_point(path, index, pose, lookahead)[0]


class RoadTracking:
    """Use the same preview in RPP and the heading guard. Never create motion."""
    period = 1. / CONTROL_HZ
    curve_radius = staticmethod(curve_radius)
    angular_limit = ANGULAR_LIMIT

    def __init__(self):
        self.begin()
        self._angle = _FollowParameter('rotate_to_heading_min_angle', START_ANGLE)
        # Until the first acknowledgement, do not lengthen the preview
        # on a short straight that may end before the change can be undone.
        self._preview = _FollowParameter('lookahead_dist', LOOKAHEAD, latency=.30)
        self._step_at = 0.

    def begin(self, moving=False):
        # The parameter belongs to the controller, not to an action. Keep any
        # outstanding write serialized across cancellation and a new goal.
        self.tracking = moving
        self.starting = not moving
        self.target = LOOKAHEAD
        self.odometry = None
        self.error = self.curve_limit = self._limited_at = None

    def observe(self, error):
        if error is not None:
            self.tracking = abs(error) <= self.threshold
            if self.tracking:
                self.starting = False

    def filter_command(self, path, index, pose, command, *, now=None):
        previous, self.curve_limit = self.curve_limit, None
        self.error = None
        if pose is None or not all(map(math.isfinite, pose[:3])):
            return (0., 0., 0.)
        error, distance = _preview_point(path, index, pose, self.lookahead)
        # A longer straight preview must not hide a large near-field error.
        if self.lookahead > LOOKAHEAD and error is not None:
            near = heading_error(path, index, pose)
            if near is not None and abs(near) > self.threshold:
                error = near
        self.error = error
        self.observe(error)
        # Never let an old parameter value drive a misaligned start forward.
        if error is not None and not self.tracking:
            self.target = LOOKAHEAD
            return (0., 0., command[2])
        if error is None or command[0] <= 0.:
            return command
        # A straight handoff can still have a small lateral offset. Leave its
        # acceleration to the handoff ramp unless steering or a large correction
        # is needed. Never bypass a limit that is already easing out.
        if not command[2] and previous is None and abs(error) <= TRACK_ANGLE / 2.:
            return command

        # RPP already regulates speed, but the downstream smoother can still
        # be carrying the old straight-line speed as the required yaw rises.
        # Bound translation, not yaw: scaling both would keep cutting the bend.
        curvature = 2. * abs(math.sin(error)) / distance
        limit = ANGULAR_LIMIT / curvature if curvature > 0. else math.inf
        now = time.monotonic() if now is None else now
        if previous is not None:
            dt = min(.20, max(0., now - self._limited_at))
            limit = min(limit, previous + ACCEL * dt)
        if limit >= command[0]:
            return command
        self.curve_limit, self._limited_at = limit, now
        return limit, command[1], command[2]

    @property
    def threshold(self):
        if self.starting:
            return START_ANGLE
        return TRACK_ANGLE if self.tracking else ALIGN_ANGLE

    @property
    def applied(self):
        return self._angle.applied

    @property
    def lookahead(self):
        return self._preview.confirmed

    def steer(self, bends, index, pose, cruise, forward, turn, now):
        """Shape only an active straight-road pursuit command, before smoothing."""
        # Leave enough travel for all preview writes even when the service
        # takes several control cycles to acknowledge a single centimetre.
        steps = round((MAX_LOOKAHEAD - LOOKAHEAD) / PREVIEW_STEP)
        blend = max(BLEND_DISTANCE, cruise * steps * (self._preview.latency + self.period))
        section = straight_section(bends, index, pose, blend) if pose and bends else None
        if section is None or not self.tracking:
            self.target = LOOKAHEAD
            return turn
        left, offset, heading = section
        self.target = lookahead_target(cruise, left, offset, heading, blend)
        if (not self.odometry or left <= self.lookahead
                or self._preview.applied is None or forward <= 0.):
            return turn
        at, velocity, rate = self.odometry
        return predict_return(forward, turn, velocity, rate, offset, heading, self.lookahead, now - at)

    def sync(self, client, now):
        # Independent acknowledgements: a delayed preview must not hold up a
        # rotate-to-heading change. Preview changes by 1 cm per 100 ms.
        self._angle.sync(client, now, self.threshold)
        if self._preview.sync(client, now, self.target, earliest=self._step_at, step=PREVIEW_STEP):
            self._step_at = now + .10


class _FollowParameter:
    """One async write at a time; never assume a requested value is live."""

    def __init__(self, name, initial, latency=0.):
        self.name = 'FollowPath.' + name
        self.applied = self.confirmed = initial
        self.pending = None
        self.retry_at = 0.
        self.latency = latency

    def _request(self, target):
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=target)
        param = Parameter(name=self.name, value=value)
        return SetParameters.Request(parameters=[param])

    def sync(self, client, now, target, *, earliest=0., step=None):
        if self.pending is not None:
            future, requested, sent_at = self.pending
            if not future.done() and now < sent_at + 2.:
                return False
            self.pending = None
            self.latency = max(now - sent_at, .8 * self.latency)
            try:
                results = future.result().results if future.done() else ()
                if len(results) == 1 and results[0].successful:
                    self.applied = self.confirmed = requested
                else:
                    self.applied = None
            except Exception:
                self.applied = None
            if self.applied is None:
                self.retry_at = now + .5
        if self.applied == target or now < self.retry_at or now + 1e-9 < earliest:
            return False
        if step is not None:
            change = max(-step, min(step, target - self.confirmed))
            target = round(self.confirmed + change, 2)
        try:
            if client.service_is_ready():
                future = client.call_async(self._request(target))
                self.pending = future, target, now
                return True
        except Exception:
            self.applied = None
            self.retry_at = now + .5
        return False
