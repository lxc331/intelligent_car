"""ROS/Tk-free route planning for the directed sandbox road network.

The candidate planners consume the immutable road graph and optional occupancy
grid used by the desktop app. They do not call Nav2, ROS, or Tk.
"""
from dataclasses import dataclass
from collections import deque
import heapq
import math
import time

from carapp.core.navigation_path import (checked_path, interpolate, pose_clear,
                                         rounded_path, swept_clear)
from carapp.core.road_smoothing import fixed_junctions, smooth_road_path


DEFAULT_FOOTPRINT = (.20, .10, .09)
PLANNER_KEYS = ("hybrid", "bfs", "astar")
PLANNER_LABELS = {
    "hybrid": "Hybrid A*",
    "bfs": "BFS",
    "astar": "A*",
}


@dataclass(frozen=True)
class PlannedRoute:
    algorithm: str
    path: tuple
    length: float
    expanded: int = 0
    node_ids: tuple = ()


@dataclass(frozen=True)
class PlanResult:
    route: PlannedRoute = None
    error: str = ""

    @property
    def ok(self):
        return self.route is not None


def _wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def _finite_point(point, name):
    if not isinstance(point, (list, tuple)) or len(point) < 2:
        raise ValueError("%s需要 (x, y)" % name)
    try:
        x, y = float(point[0]), float(point[1])
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("%s坐标无效" % name) from exc
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("%s坐标需要有限数值" % name)
    return x, y


class _MapSpace:
    """Footprint checks and deterministic sampling bounds for one map."""

    def __init__(self, grid, footprint=DEFAULT_FOOTPRINT, threshold=65):
        if not isinstance(grid, dict):
            raise ValueError("地图栅格不可用")
        width, height = grid.get("width"), grid.get("height")
        resolution = grid.get("resolution")
        origin = grid.get("origin")
        data = grid.get("data")
        if (type(width) is not int or type(height) is not int
                or width <= 0 or height <= 0):
            raise ValueError("地图栅格宽高无效")
        if (isinstance(resolution, bool) or not isinstance(resolution, (int, float))
                or not math.isfinite(resolution) or resolution <= 0.):
            raise ValueError("地图分辨率无效")
        if not isinstance(origin, (list, tuple)) or len(origin) != 3:
            raise ValueError("地图原点无效")
        if len(data or ()) != width * height:
            raise ValueError("地图栅格数据不完整")
        if (not isinstance(footprint, (list, tuple)) or len(footprint) != 3
                or any(isinstance(v, bool) or not isinstance(v, (int, float))
                       or not math.isfinite(v) or v <= 0. for v in footprint)):
            raise ValueError("车体尺寸无效")
        self.grid = grid
        self.footprint = tuple(float(v) for v in footprint)
        self.threshold = int(threshold)
        self.resolution = float(resolution)
        self._pose_cache = {}

    def clear_pose(self, pose):
        key = (round(pose[0] / max(.025, self.resolution * .5)),
               round(pose[1] / max(.025, self.resolution * .5)),
               round(_wrap_angle(pose[2]) / math.radians(10.)))
        cached = self._pose_cache.get(key)
        if cached is not None:
            return cached
        result = bool(pose_clear(self.grid, pose, self.footprint, self.threshold))
        if len(self._pose_cache) > 300_000:
            self._pose_cache.clear()
        self._pose_cache[key] = result
        return result

    def segment_clear(self, start, end, start_yaw=None):
        distance = math.dist(start[:2], end[:2])
        heading = (math.atan2(end[1] - start[1], end[0] - start[0])
                   if distance > 1e-8 else
                   start_yaw if start_yaw is not None else 0.)
        if distance < 1e-8:
            return self.clear_pose((start[0], start[1], heading))
        count = max(1, int(math.ceil(distance / max(.03, self.resolution * .75))))
        for index in range(count + 1):
            t = index / count
            pose = (start[0] + (end[0] - start[0]) * t,
                    start[1] + (end[1] - start[1]) * t,
                    heading)
            if not self.clear_pose(pose):
                return False
        return True

    def safe_point(self, point, heading, radius=.24):
        x, y = _finite_point(point, "规划点")
        if self.clear_pose((x, y, heading)):
            return x, y
        step = max(.025, self.resolution)
        ring = 1
        while ring * step <= radius + 1e-9:
            samples = max(8, ring * 8)
            for index in range(samples):
                angle = math.tau * index / samples
                nx, ny = x + math.cos(angle) * ring * step, y + math.sin(angle) * ring * step
                toward = math.atan2(ny - y, nx - x)
                if self.clear_pose((nx, ny, toward)):
                    return nx, ny
            ring += 1
        raise ValueError("起点或终点附近没有满足车体尺寸的空闲位置")

def _path_length(path):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))


def _finalize_path(vertices, space):
    """Smooth a feasible vertex path and return a checked, footprint-safe path."""
    cleaned = []
    for vertex in vertices:
        pose = (float(vertex[0]), float(vertex[1]), _wrap_angle(float(vertex[2])))
        if not cleaned or math.dist(cleaned[-1][:2], pose[:2]) > 1e-7 \
                or abs(_wrap_angle(cleaned[-1][2] - pose[2])) > math.radians(2.):
            cleaned.append(pose)
    xy = []
    for pose in cleaned:
        if not xy or math.dist(xy[-1], pose[:2]) > 1e-7:
            xy.append(pose[:2])
    if len(xy) < 2:
        raise ValueError("规划结果没有有效位移")
    candidates = []
    try:
        candidates.append(rounded_path(xy, radius=.10, step=.05))
    except (ValueError, TypeError):
        pass
    candidates.append(interpolate(cleaned, step=.05))
    for points in candidates:
        try:
            if not swept_clear(space.grid, points, space.footprint, space.threshold):
                continue
            return checked_path(points)
        except (ValueError, TypeError):
            continue
    raise ValueError("规划线无法通过车体扫掠校验")


@dataclass
class _HybridNode:
    x: float
    y: float
    yaw: float
    cost: float
    parent: int
    samples: tuple


def _advance_pose(x, y, yaw, distance, curvature):
    samples = []
    count = max(1, int(math.ceil(abs(distance) / .04)))
    step = distance / count
    for _ in range(count):
        x += math.cos(yaw) * step
        y += math.sin(yaw) * step
        yaw = _wrap_angle(yaw + step * curvature)
        samples.append((x, y, yaw))
    return x, y, yaw, tuple(samples)


def plan_hybrid_a_star(grid, start, goal, footprint=DEFAULT_FOOTPRINT, *,
                       start_heading=None, seed=17, timeout=2.5, max_expansions=16_000):
    """Plan a footprint-safe, car-like path with Hybrid A*."""
    del seed  # Hybrid A* is deterministic.
    started = time.monotonic()
    space = _MapSpace(grid, footprint)
    start = _finite_point(start, "起点")
    goal = _finite_point(goal, "终点")
    if math.dist(start, goal) < .08:
        raise ValueError("起点和终点太近")
    heading = (math.atan2(goal[1] - start[1], goal[0] - start[0])
               if start_heading is None else float(start_heading))
    if not math.isfinite(heading):
        heading = math.atan2(goal[1] - start[1], goal[0] - start[0])
    start = space.safe_point(start, heading)
    goal_heading = math.atan2(goal[1] - start[1], goal[0] - start[0])
    goal = space.safe_point(goal, goal_heading)
    if not space.segment_clear(start, start, heading) or not space.segment_clear(goal, goal, goal_heading):
        raise ValueError("起终点车体位置不满足安全距离")

    root = _HybridNode(start[0], start[1], heading, 0., -1, ((start[0], start[1], heading),))
    nodes = [root]
    queue = []
    count = 0
    heapq.heappush(queue, (math.dist(start, goal), count, 0))
    best_cost = {(round(start[0] / .10), round(start[1] / .10),
                  round(heading / math.radians(15.))): 0.}
    goal_index = None
    goal_tolerance = .16
    expansions = 0

    motion_lengths = (.16, .25)
    curvatures = (-2.2, 0., 2.2)
    rotations = (math.radians(-25.), math.radians(-15.),
                 math.radians(15.), math.radians(25.))

    def key_for(x, y, yaw):
        return (round(x / .10), round(y / .10),
                round(_wrap_angle(yaw) / math.radians(15.)))

    while queue and expansions < max_expansions:
        if expansions % 64 == 0 and time.monotonic() - started > timeout:
            break
        _estimated, _serial, index = heapq.heappop(queue)
        node = nodes[index]
        if node.cost > best_cost.get(key_for(node.x, node.y, node.yaw), float("inf")) + 1e-9:
            continue
        expansions += 1
        if math.dist((node.x, node.y), goal) <= goal_tolerance:
            goal_index = index
            break

        successors = []
        for angle in rotations:
            next_yaw = _wrap_angle(node.yaw + angle)
            samples = tuple(
                (node.x, node.y, _wrap_angle(node.yaw + angle * (sample + 1) / 3.))
                for sample in range(3))
            successors.append((node.x, node.y, next_yaw, abs(angle) * .16, samples))
        for length in motion_lengths:
            for curvature in curvatures:
                x, y, yaw, samples = _advance_pose(
                    node.x, node.y, node.yaw, length, curvature)
                if all(space.clear_pose(pose) for pose in samples):
                    cost = length * (1.12 if curvature else 1.)
                    successors.append((x, y, yaw, cost, samples))

        for x, y, yaw, step_cost, samples in successors:
            key = key_for(x, y, yaw)
            cost = node.cost + step_cost
            if cost + 1e-9 >= best_cost.get(key, float("inf")):
                continue
            best_cost[key] = cost
            child_index = len(nodes)
            nodes.append(_HybridNode(x, y, yaw, cost, index, samples))
            distance = math.dist((x, y), goal)
            angle_cost = min(abs(_wrap_angle(yaw - goal_heading)), math.pi) * .08
            estimate = cost + distance + angle_cost
            count += 1
            heapq.heappush(queue, (estimate, count, child_index))
        if len(best_cost) > 240_000:
            break

    if goal_index is None:
        reason = ("规划超时" if time.monotonic() - started > timeout
                  else "未找到满足车体尺寸的可行路线")
        return PlanResult(error="Hybrid A* " + reason)

    chain = []
    index = goal_index
    while index >= 0:
        chain.append(nodes[index])
        index = nodes[index].parent
    chain.reverse()
    vertices = []
    for node in chain:
        for sample in node.samples:
            if not vertices or math.dist(vertices[-1][:2], sample[:2]) > 1e-7 \
                    or abs(_wrap_angle(vertices[-1][2] - sample[2])) > math.radians(2.):
                vertices.append(sample)
    last = vertices[-1]
    final_heading = math.atan2(goal[1] - last[1], goal[0] - last[0])
    if math.dist((last[0], last[1]), goal) > 1e-6:
        if not space.segment_clear(last[:2], goal, final_heading):
            return PlanResult(error="Hybrid A* 终点接入段被障碍物阻挡")
        vertices.append((goal[0], goal[1], final_heading))
    try:
        path = _finalize_path(vertices, space)
    except ValueError as exc:
        return PlanResult(error="Hybrid A* " + str(exc))
    return PlanResult(PlannedRoute("hybrid", path, _path_length(path), expansions))


def _network_edge_data(network):
    """Return directed edge costs and tangent headings for a road network."""
    costs, headings, outgoing, incoming = {}, {}, {}, {}
    for source, target, _straight_length in network.edges():
        samples = network.edge_points(source, target, step=.05)
        costs[(source, target)] = _path_length(samples)
        if len(samples) >= 2:
            headings[(source, target)] = math.atan2(
                samples[1][1] - samples[0][1],
                samples[1][0] - samples[0][0])
        else:
            first, second = network.node(source), network.node(target)
            headings[(source, target)] = math.atan2(
                second.y - first.y, second.x - first.x)
        outgoing.setdefault(source, []).append(target)
        incoming.setdefault(target, []).append(source)
    return costs, headings, outgoing, incoming


def route_from_nodes(network, node_ids, algorithm, expanded=0, *, grid=None,
                     footprint=DEFAULT_FOOTPRINT, keepout=None):
    """Use identical road geometry and safety checks for planning and reloading."""
    node_ids = tuple(int(node_id) for node_id in node_ids)
    if len(node_ids) < 2:
        raise ValueError("路网路线至少需要两个节点")
    for source, target in zip(node_ids, node_ids[1:]):
        if target not in network.node(source).to:
            raise ValueError("候选路线包含不存在的方向边 %d→%d" % (source, target))
    route_length = network.path_length(node_ids)
    step = max(.05, min(.15, route_length / 5_000.))
    path = checked_path(network.dense_path(node_ids, step=step))
    if keepout is not None and grid is not None:
        vertices = [network.node(i).pose for i in node_ids]
        path = smooth_road_path(path, vertices, grid=grid, keepout=keepout,
                                footprint=footprint, fixed=fixed_junctions(network, node_ids))
    elif grid is not None and not swept_clear(grid, path, footprint, 65):
        raise ValueError("沿有向路网的路线无法通过车体扫掠校验")
    return PlannedRoute(algorithm, path, _path_length(path), expanded, node_ids)


def _network_route(network, node_ids, algorithm, expanded, grid=None,
                   footprint=DEFAULT_FOOTPRINT, keepout=None):
    return PlanResult(route_from_nodes(network, node_ids, algorithm, expanded,
                                       grid=grid, footprint=footprint, keepout=keepout))


def plan_network_hybrid_a_star(network, start, goal, *, grid=None,
                               footprint=DEFAULT_FOOTPRINT, keepout=None):
    """Hybrid A* over the directed road graph.

    States retain the incoming tangent angle, so choosing an outgoing edge can
    include a turn penalty. The directed edge sequence is unchanged by the
    optional, road-mask-constrained transitions at its junctions.
    """
    start, goal = int(start), int(goal)
    network.node(start)
    network.node(goal)
    if start == goal:
        raise ValueError("起点和终点不能是同一个路网节点")
    costs, headings, outgoing, _incoming = _network_edge_data(network)
    goal_node = network.node(goal)
    start_state = (start, None)
    queue = []
    serial = 0
    heapq.heappush(queue, (0., 0., serial, start_state))
    best = {start_state: 0.}
    previous = {}
    goal_state = None
    expanded = 0

    def heading_bin(value):
        return round(value / math.radians(15.))

    while queue:
        _estimate, cost, _serial, state = heapq.heappop(queue)
        node_id, incoming_angle = state
        if cost > best.get(state, float("inf")) + 1e-9:
            continue
        expanded += 1
        if node_id == goal:
            goal_state = state
            break
        for target in outgoing.get(node_id, ()):
            outgoing_angle = headings[(node_id, target)]
            turn = (0. if incoming_angle is None else
                    abs(_wrap_angle(outgoing_angle - incoming_angle)))
            next_cost = cost + costs[(node_id, target)] + .12 * turn
            next_state = (target, heading_bin(outgoing_angle))
            if next_cost + 1e-9 >= best.get(next_state, float("inf")):
                continue
            best[next_state] = next_cost
            previous[next_state] = state
            node = network.node(target)
            heuristic = math.hypot(goal_node.x - node.x, goal_node.y - node.y)
            serial += 1
            heapq.heappush(queue, (next_cost + heuristic, next_cost, serial, next_state))
        if expanded > 20_000:
            break
    if goal_state is None:
        raise ValueError("有向路网中没有从节点 %d 到 %d 的可行路线" % (start, goal))
    states = []
    state = goal_state
    while state in previous:
        states.append(state)
        state = previous[state]
    states.append(start_state)
    node_ids = tuple(item[0] for item in reversed(states))
    return _network_route(
        network, node_ids, "hybrid", expanded, grid=grid, footprint=footprint, keepout=keepout)


def plan_network_bfs(network, start, goal, *, grid=None,
                     footprint=DEFAULT_FOOTPRINT, keepout=None):
    """Fewest-directed-edge search that never leaves the road network."""
    start, goal = int(start), int(goal)
    network.node(start)
    network.node(goal)
    if start == goal:
        raise ValueError("起点和终点不能是同一个路网节点")
    pending = deque((start,))
    visited = {start}
    previous = {}
    expanded = 0
    while pending:
        node_id = pending.popleft()
        expanded += 1
        if node_id == goal:
            break
        for target in network.node(node_id).to:
            if target in visited:
                continue
            visited.add(target)
            previous[target] = node_id
            pending.append(target)
    if goal not in visited:
        raise ValueError("有向路网中没有从节点 %d 到 %d 的可行路线" % (start, goal))
    node_ids = [goal]
    while node_ids[-1] != start:
        node_ids.append(previous[node_ids[-1]])
    node_ids.reverse()
    return _network_route(
        network, node_ids, "bfs", expanded, grid=grid, footprint=footprint, keepout=keepout)


def plan_network_a_star(network, start, goal, *, grid=None,
                        footprint=DEFAULT_FOOTPRINT, keepout=None):
    """Shortest directed-edge A* using route length and Euclidean heuristic."""
    start, goal = int(start), int(goal)
    network.node(start)
    network.node(goal)
    if start == goal:
        raise ValueError("起点和终点不能是同一个路网节点")
    costs, _headings, outgoing, _incoming = _network_edge_data(network)
    goal_node = network.node(goal)
    best = {start: 0.}
    previous = {}
    queue = []
    serial = 0
    heapq.heappush(queue, (0., 0., serial, start))
    expanded = 0
    while queue:
        _estimate, cost, _serial, node_id = heapq.heappop(queue)
        if cost > best.get(node_id, float("inf")) + 1e-9:
            continue
        expanded += 1
        if node_id == goal:
            break
        for target in outgoing.get(node_id, ()):
            candidate = cost + costs[(node_id, target)]
            if candidate + 1e-9 >= best.get(target, float("inf")):
                continue
            best[target] = candidate
            previous[target] = node_id
            target_node = network.node(target)
            heuristic = math.hypot(
                goal_node.x - target_node.x, goal_node.y - target_node.y)
            serial += 1
            heapq.heappush(queue, (candidate + heuristic, candidate, serial, target))
    if goal not in best:
        raise ValueError("有向路网中没有从节点 %d 到 %d 的可行路线" % (start, goal))
    node_ids = [goal]
    while node_ids[-1] != start:
        node_ids.append(previous[node_ids[-1]])
    node_ids.reverse()
    return _network_route(
        network, node_ids, "astar", expanded, grid=grid, footprint=footprint, keepout=keepout)


def plan_network_candidates(network, start, goal, *, grid=None,
                            footprint=DEFAULT_FOOTPRINT, keepout=None):
    """Return all three candidates, each restricted to directed road edges."""
    results = {}
    for key, planner in (
            ("hybrid", plan_network_hybrid_a_star),
            ("bfs", plan_network_bfs),
            ("astar", plan_network_a_star)):
        try:
            results[key] = planner(
                network, start, goal, grid=grid, footprint=footprint, keepout=keepout)
        except Exception as exc:
            results[key] = PlanResult(error="%s %s" % (PLANNER_LABELS[key], exc))
    return results
