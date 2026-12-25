"""Sandbox FollowPath steering phases. Also uploaded without the desktop package."""
import math

if __package__:
    from .road_steering import (BLEND_DISTANCE, LOOKAHEAD, MAX_LOOKAHEAD, lookahead_target,
                                predict_return, straight_section)
else:
    from road_steering import (BLEND_DISTANCE, LOOKAHEAD, MAX_LOOKAHEAD, lookahead_target,
                               predict_return, straight_section)


CONTROL_HZ = 20.
START_ANGLE = math.radians(30.)
ALIGN_ANGLE = .15
# An accepted 29–30° start must not switch back to rotation on the next tick.
TRACK_ANGLE = START_ANGLE
ANGULAR_LIMIT = .35
PREVIEW_STEP = .01


def curve_radius(speed):
    # Match the active linear target to the yaw budget, including in bends.
    # A fixed 0.30 m floor slows even a feasible 0.10 m/s arc a second time.
    return max(.20, speed / ANGULAR_LIMIT)


def heading_error(path, index, pose, lookahead=LOOKAHEAD):
    """Bearing of RPP's first forward lookahead-circle crossing, in base frame."""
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
    if abs(a) <= .06:
        return None
    return math.remainder(math.atan2(a.imag, a.real) - yaw, math.tau)


class RoadTracking:
    """Use the same preview in RPP and the heading guard. Never create motion."""
    period = 1. / CONTROL_HZ
    curve_radius = staticmethod(curve_radius)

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

    def observe(self, error):
        if error is not None:
            self.tracking = abs(error) <= self.threshold
            if self.tracking:
                self.starting = False

    def filter_command(self, path, index, pose, command):
        if pose is None:
            return (0., 0., 0.)
        error = heading_error(path, index, pose, self.lookahead)
        # A longer carrot can hide a >30° error at the original 14 cm.
        # Retain that alignment interlock, but use the live preview for
        # normal corrections and let RPP handle final goal rotation.
        if self.lookahead > LOOKAHEAD and error is not None:
            near = heading_error(path, index, pose)
            if near is not None and abs(near) > TRACK_ANGLE:
                error = near
        self.observe(error)
        # Never let an old parameter value drive a misaligned start forward.
        if error is not None and not self.tracking:
            self.target = LOOKAHEAD
            return (0., 0., command[2])
        return command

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
