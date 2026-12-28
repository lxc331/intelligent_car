"""One immutable lap and a bounded, forward-only tracking window (no ROS/Tk)."""
from bisect import bisect_right
from dataclasses import dataclass
import math

if __package__:
    from .navigation_path import checked_path
    from .route_speed import checked_turn_profile
else:
    from path_rules import checked_path
    from route_speed import checked_turn_profile


MAX_LAPS = 9999
REFILL_METRES = 2.
WINDOW_METRES = 6.


@dataclass(frozen=True)
class Window:
    path: tuple
    profile: str
    end: float
    final: bool
    approach_offset: float = 0.
    approach_tail: float = None


class LoopRoute:
    """Indices are unwrapped. XY can repeat, even within a lap."""

    def __init__(self, path, profile, laps, start=0):
        path = checked_path(path)
        profile = checked_turn_profile(profile, path) or '?' * (len(path) - 1)
        if type(laps) is not int or not 0 <= laps <= MAX_LAPS:
            raise ValueError("循环圈数无效")
        if type(start) is not int or not 0 <= start <= len(path) - 4:
            raise ValueError("循环路线起点无效")
        path = path[start:]
        if math.dist(path[0][:2], path[-1][:2]) > .0001:
            raise ValueError("路线未闭合，请先点「闭合路线」")
        if abs(math.remainder(path[0][2] - path[-1][2], math.tau)) > math.radians(15):
            raise ValueError("首尾方向不连续，请选择直道上的计圈节点")
        self.points = path[:-1]
        self.profile = profile[start:]
        self.count = len(self.points)
        self.laps = laps  # zero means unlimited, never inferred from a missing field
        self.stations = [0.]
        for a, b in zip(path, path[1:]):
            self.stations.append(self.stations[-1] + math.dist(a[:2], b[:2]))
        self.length = self.stations[-1]
        if self.length < 1.:
            raise ValueError("闭合路线过短，请选择至少 1 m 的环线")
        self.index = self.completed = 0
        self.distance = 0.
        self.window = None

    def _station(self, i):
        lap, offset = divmod(i, self.count)
        return lap * self.length + self.stations[offset]

    def _point(self, i):
        return self.points[i % self.count]

    def _at(self, distance):
        lap, offset = divmod(distance, self.length)
        return int(lap) * self.count + bisect_right(self.stations, offset) - 1

    @property
    def needs_refill(self):
        return (not self.window.final and self.window.end - self.distance
                <= min(REFILL_METRES, self.length * .3))

    def prepare(self, connector=()):
        """Never put the goal at the car or feed a whole duplicate lap to Nav2."""
        first = self.index
        limit = self.distance + min(WINDOW_METRES, .75 * self.length)
        last = self._at(limit)
        if self.laps:
            last = min(last, self.laps * self.count)
        while last > first and self._station(last) - self.distance > .4:
            # Avoid a false success if the window ends on a previous crossing.
            target = self._point(last)
            if all(math.dist(target[:2], self._point(j)[:2]) > .16
                   for j in range(first, self._at(self._station(last) - .35) + 1)):
                break
            last -= 1
        if last <= first or (self.window and self._station(last) <= self.window.end):
            raise ValueError("无法找到连续的前向续接段")
        points = tuple(connector) + tuple(self._point(i) for i in range(first, last + 1))
        tags = '?' * len(connector) + ''.join(self.profile[i % self.count] for i in range(first, last))
        # A refill may cut into the middle of the incoming road.
        offset = first % self.count
        start = offset
        if tags.startswith('A'):
            while start and self.profile[start-1] == 'A':
                start -= 1
        tail = None
        if tags.endswith('A'):
            # Preview the real entry even if it falls beyond the Nav2 window.
            entry = last
            while entry < last + self.count and self.profile[entry % self.count] == 'A':
                entry += 1
            if ((not self.laps or entry < self.laps * self.count)
                    and self.profile[entry % self.count] in 'LR'):
                tail = self._station(entry) - self._station(last)
        return Window(checked_path(points), tags, self._station(last),
                      bool(self.laps and last == self.laps * self.count),
                      self.stations[offset] - self.stations[start], tail)

    def advance(self, pose):
        """Project only onto the next 35 cm, including across the lap boundary."""
        if not pose or not all(map(math.isfinite, pose[:3])):
            return
        current = complex(*pose[:2])
        best, station = float("inf"), self.distance
        stop = self._at(self.distance + .35)
        for i in range(max(0, self.index - 1), stop + 1):
            a = complex(*self._point(i)[:2])
            delta = complex(*self._point(i+1)[:2]) - a
            if abs(delta) < 1e-9:
                continue
            t = min(1., max(0., ((current - a) / delta).real))
            s = self._station(i) + t * abs(delta)
            gap = abs(current - a - t * delta)
            if gap < best and s <= self.distance + .35:
                best, station = gap, s
        if best > .32:
            return
        if self.laps:
            station = min(station, self.laps * self.length)
        self.distance = max(self.distance, station)
        self.index = self._at(self.distance + 1e-9)
        gate = (self.completed + 1) * self.length
        if self.distance + 1e-8 >= gate:
            origin = self.points[0]
            heading = complex(math.cos(origin[2]), math.sin(origin[2]))
            along = ((current - complex(*origin[:2])) / heading).real
            if (along >= -1e-6 and self.distance - gate <= .35
                    and math.cos(pose[2] - origin[2]) > 0.):
                self.completed += 1
            elif self.distance - gate > .35:
                raise ValueError("未确认按行驶方向通过计圈线，已停止循环")

    def finish(self, pose):
        """Only Nav2 success on the last window may use the goal tolerance."""
        if (not self.window.final or not pose or self.completed < self.laps - 1
                or self.laps * self.length - self.distance > .15
                or math.dist(pose[:2], self.points[0][:2]) > .09
                or math.cos(pose[2] - self.points[0][2]) <= 0.):
            raise ValueError("跟踪提前结束，未到达指定圈数终点")
        self.completed = self.laps
        self.distance = self.length * self.laps

    def snapshot(self):
        done = self.completed == self.laps and self.laps > 0
        return dict(laps=self.laps, completed=self.completed,
                    current=self.completed + (0 if done else 1),
                    progress=1. if done else min(1., max(0., self.distance / self.length - self.completed)),
                    distance=self.distance, length=self.length)
