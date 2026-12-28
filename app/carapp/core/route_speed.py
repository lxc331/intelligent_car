"""Route-relative speed limits, also used in the standalone navigation owner."""
from bisect import bisect_right
import math


BEND_SPEED = .15
JOINT_SPEED = .12
SLOW_SPEED = BEND_SPEED  # Compatibility for existing route-speed imports.
ACCEL = .20
DECEL = .25
PREVIEW_SECONDS = .15
CHORD = .12
TURN_ANGLE = math.radians(8.)
TURN_MARGIN = .05
SHORT_STRAIGHT = .25


def checked_turn_profile(profile, points):
    """A profile is indexed by outgoing segment, never by nearest map position."""
    if profile is None:
        return None
    if (not isinstance(profile, str) or len(profile) != len(points) - 1
            or any(tag not in 'LRSA?' for tag in profile)):
        raise ValueError('路线转向分类与路径段不匹配')
    return profile


def brake_span(cruise, target=BEND_SPEED):
    """Allow time for sampling and a constant deceleration to the target."""
    return max(0., (cruise**2 - target**2) / (2. * DECEL)) + cruise * PREVIEW_SECONDS


def approach_limit(remaining, span, cruise, target=BEND_SPEED):
    """v² = v_end² + 2*a*distance: linear speed *in time*, not in metres."""
    if remaining > span + 1e-9:
        return None
    if remaining <= 0. or cruise <= target:
        return min(cruise, target)
    return min(cruise, math.sqrt(target**2 + (cruise**2 - target**2) * remaining / span))


class SpeedRamp:
    """One per goal. A second hazard can only tighten an active approach."""

    def __init__(self):
        self.speed = self.at = None
        self.braking = False

    def resume(self, now, speed):
        self.speed, self.at = speed, now
        self.braking = False

    def limit(self, now, cruise, *, bend=None, approach=None, cone=None, other=None, command=None):
        """Apply a distance ceiling and ramp between samples on the owner clock.

        Never synthesize motion: this only bounds the existing Nav2 command.
        A late detection or a tighter interlock always overrides the time ramp.
        """
        span = brake_span(cruise)
        target = min(cruise, BEND_SPEED)
        ceiling = rate = None
        if approach is not None and cruise > target:
            # A labelled approach is linear in metres, not elapsed time.
            ceiling = target + (cruise - target) * approach
        elif bend is not None and cruise > target and bend <= span + 1e-9:
            ceiling = approach_limit(bend, span, cruise)
            rate = (cruise**2 - target**2) / (2. * span)
        if cone is not None:
            cap, cone_rate = cone
            if ceiling is None or cap < ceiling:
                ceiling, rate = cap, cone_rate
                target = min(cruise, JOINT_SPEED, cap)
        dt = 0. if self.at is None else max(0., min(.20, now - self.at))
        if ceiling is None and self.speed is None:
            return other
        if ceiling is None:
            cap = min(cruise, self.speed + ACCEL * dt)
        elif self.speed is None:
            cap = ceiling
        elif rate is None:
            # Recover from a slow launch or a tighter limit on this road.
            cap = min(ceiling, self.speed + ACCEL * dt)
        elif self.speed < target:
            # After a tighter checkpoint clears inside a bend, ease back to
            # bend speed instead of retaining the checkpoint cap to the exit.
            cap = min(ceiling, target, self.speed + ACCEL * dt)
        else:
            # No bursts between adjacent bends, or while a cone is still ahead.
            cap = min(ceiling, max(target, self.speed - (rate * dt if self.braking else 0.)))
        if other is not None:
            cap = min(cap, other)
        if command is not None:
            # Recover from a tighter Nav2 curve limit, not a stale cruise cap.
            cap = min(cap, max(target, command))
        self.braking = ceiling is not None
        self.speed, self.at = min(cruise, cap), now
        if not self.braking and self.speed >= cruise:
            self.speed = self.at = None
        return cap


class RouteBends:
    """Find turns once per path. Query by local route progress, not nearest lap."""

    def __init__(self, path, profile=None, *, approach_offset=0., approach_tail=None):
        self.profile = checked_turn_profile(profile, path)
        self.xy = xy = [complex(*point[:2]) for point in path]
        self.stations = stations = [0.]
        for a, b in zip(xy, xy[1:]):
            stations.append(stations[-1] + abs(b - a))
        self.starts, self.ends, self.approaches = [], [], []
        approach = None
        for i in range(len(path) - 1):
            s = stations[i]
            if profile is not None:
                if profile[i] == 'A':
                    if approach is None:
                        approach = s if i else -approach_offset
                elif profile[i] in 'LR':
                    self._add(s, stations[i+1], approach)
                    approach = None
                    continue
                else:
                    approach = None
                # Only unknown segments (old archives, connectors, off-graph
                # strokes) need angle detection. A known straight is decisive.
                if profile[i] in 'SA' and (not i or profile[i-1] != '?'):
                    continue
            if not i:
                continue
            before = xy[i] - self._at(s - CHORD)
            after = self._at(s + CHORD) - xy[i]
            turn = after * before.conjugate()
            if abs(turn) < 1e-9 or abs(math.atan2(turn.imag, turn.real)) < TURN_ANGLE:
                continue
            self._add(s, s)
        if approach is not None and approach_tail is not None:
            entry = stations[-1] + approach_tail
            self._add(entry, entry, approach)

    def _add(self, start, end, approach=None):
        if self.ends and start - TURN_MARGIN <= self.ends[-1] + SHORT_STRAIGHT:
            self.ends[-1] = end + TURN_MARGIN
        else:
            self.starts.append(start - TURN_MARGIN)
            self.ends.append(end + TURN_MARGIN)
            self.approaches.append((approach, start) if approach is not None and approach < start else None)

    def _at(self, s):
        if s <= 0.:
            return self.xy[0]
        if s >= self.stations[-1]:
            return self.xy[-1]
        i = bisect_right(self.stations, s)
        t = (s - self.stations[i-1]) / (self.stations[i] - self.stations[i-1])
        return self.xy[i-1] + t * (self.xy[i] - self.xy[i-1])

    def station(self, index, pose):
        """Interpolate between nearby waypoints to avoid steps on sparse paths."""
        pos = complex(*pose[:2])
        best = abs(pos - self.xy[index])
        station = self.stations[index]
        for i in (index - 1, index):
            if i < 0 or i + 1 >= len(self.xy):
                continue
            delta = self.xy[i+1] - self.xy[i]
            if abs(delta) < 1e-9:
                continue
            t = min(1., max(0., ((pos - self.xy[i]) / delta).real))
            gap = abs(pos - self.xy[i] - t * delta)
            if gap < best:
                best, station = gap, self.stations[i] + t * abs(delta)
        return station

    def remaining(self, index, pose):
        if not self.ends:
            return None
        return self.ahead(self.station(index, pose))

    def ahead(self, s):
        turn = bisect_right(self.ends, s)
        if turn < len(self.starts):
            return max(0., self.starts[turn] - s)
        return None

    def speed_preview(self, s):
        """Return bend distance and fraction of the incoming road still to go."""
        turn = bisect_right(self.ends, s)
        if turn >= len(self.starts):
            return None, None
        edge = self.approaches[turn]
        if edge is None:
            return max(0., self.starts[turn] - s), None
        start, entry = edge
        if s < start:
            return None, None
        if s >= entry:
            return 0., None
        return entry - s, (entry - s) / (entry - start)

    def approach_offset(self, index, pose):
        """Distance already travelled when a new path starts within an approach."""
        s = self.station(index, pose)
        turn = bisect_right(self.ends, s)
        if turn < len(self.approaches) and self.approaches[turn]:
            start, entry = self.approaches[turn]
            if start < s < entry:
                return s - start
        return 0.
