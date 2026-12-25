"""Hand-built road graph on top of a sandbox project.

Clicking the map adds nodes and connecting two nodes adds an edge, so a corridor
the automatic builder refuses can be corrected by hand. Every edit is checked
against the project's own keep-out mask before it is accepted, and ``save``
rewrites ``road_network.yaml`` inside the project (refreshing the hash list), so
an edited project still passes ``load_project``.
"""
import math
from collections import deque

from carapp.core.network_move import build_move
from carapp.core.road_network import RoadNetwork, RoadNode
from carapp.core.sandbox_project import save_network

FOOTPRINT = (.20, .10, .09)  # (front, rear, half) — 0.30 x 0.18 m carriage
BLOCKED = 100  # keep-out grid: 0 free, 100 obstacle, 255 unknown
MIN_NODE_CLEARANCE = 0.0
MIN_NODE_SPACING = .08
LONGEST_EDGE = 2.0
CURVE_STEP = .18
CURVE_BEND = .28


def _grid_origin(grid):
    ox, oy, yaw = grid["origin"]
    return float(ox), float(oy), float(yaw)


class _Clearance:
    """Distance in metres from every free cell to the nearest blocked cell."""

    def __init__(self, grid):
        self.grid = grid
        width, height, resolution = grid["width"], grid["height"], grid["resolution"]
        distance = [-1] * (width * height)
        queue = deque()
        for index, value in enumerate(grid["data"]):
            if value >= BLOCKED:
                distance[index] = 0
                queue.append(index)
        while queue:
            index = queue.popleft()
            step = distance[index] + 1
            column, row = index % width, index // width
            neighbours = []
            if column:
                neighbours.append(index - 1)
            if column + 1 < width:
                neighbours.append(index + 1)
            if row:
                neighbours.append(index - width)
            if row + 1 < height:
                neighbours.append(index + width)
            for neighbour in neighbours:
                if distance[neighbour] < 0:
                    distance[neighbour] = step
                    queue.append(neighbour)
        self.distance = [(-1.0 if value < 0 else value * resolution) for value in distance]

    def at(self, x, y):
        """Metres to the nearest blocked cell; -1 outside the grid or unknown."""
        ox, oy, yaw = _grid_origin(self.grid)
        dx, dy = x - ox, y - oy
        cosine, sine = math.cos(yaw), math.sin(yaw)
        local_x, local_y = cosine * dx + sine * dy, -sine * dx + cosine * dy
        column = int(math.floor(local_x / self.grid["resolution"]))
        row = int(math.floor(local_y / self.grid["resolution"]))
        if not (0 <= column < self.grid["width"] and 0 <= row < self.grid["height"]):
            return -1.0
        value = self.grid["data"][row * self.grid["width"] + column]
        if value < 0 or value >= 254:
            return -1.0
        return self.distance[row * self.grid["width"] + column]


def _edge_key(left, right):
    return (left, right) if left < right else (right, left)


class NetworkEditor:
    """Editable copy of a project's road graph; nothing is written until save."""

    def __init__(self, project, footprint=None):
        self.project = project
        self.grid = project.keepout.grid
        self.clearance = _Clearance(self.grid)
        self.footprint = tuple(footprint or project.metadata.get("footprint") or FOOTPRINT)
        self.nodes = {node.id: (float(node.x), float(node.y)) for node in project.network}
        self._original_nodes = {node.id: node for node in project.network}
        self._moves = deque(maxlen=100)
        self.traffic_lights = {node.id for node in project.network if node.traffic_light}
        self.pickup_points = {node.id for node in project.network
                              if getattr(node, "pickup_point", False)}
        self.dropoff_points = {node.id for node in project.network
                               if getattr(node, "dropoff_point", False)}
        self.directed_edges = {(source, target)
                               for source, target, _metres in project.network.edges()}
        self.edges = {_edge_key(source, target)
                      for source, target in self.directed_edges}
        self.curves = {}
        self.turns = {}
        for source in project.network:
            for target, cx, cy in source.curves:
                self.curves[(source.id, target)] = (cx, cy)
            for target, direction in getattr(source, "turns", ()):
                self.turns[(source.id, target)] = direction
        self.next_id = max(self.nodes) + 1 if self.nodes else 0
        # Opposite directions can have different curves and corridor widths.
        stored = project.metadata.get("edge_widths") or {}
        self.widths = {(a, b): float(stored.get(f"{a}:{b}", stored.get(f"{b}:{a}", 0.)))
                       for a, b in self.directed_edges}

    # -- lookup -----------------------------------------------------------------
    def node_near(self, x, y, tolerance=.12):
        best, nearest = None, tolerance
        for node_id, (node_x, node_y) in self.nodes.items():
            space = math.hypot(node_x - x, node_y - y)
            if space <= nearest:
                best, nearest = node_id, space
        return best

    def edge_near(self, x, y, tolerance=.10):
        """Closest existing edge to a point, for the delete-edge button."""
        best, nearest = None, tolerance
        for left, right in self.edges:
            ax, ay = self.nodes[left]
            bx, by = self.nodes[right]
            length = math.hypot(bx - ax, by - ay)
            if length <= 0:
                continue
            t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / (length * length)))
            space = math.hypot(ax + (bx - ax) * t - x, ay + (by - ay) * t - y)
            if space <= nearest:
                best, nearest = (left, right), space
        return best

    # -- edits ------------------------------------------------------------------
    def clear(self):
        """Drop every node and edge, so a network can be rebuilt from scratch.

        The caller must still press save; until then nothing on disk changes and
        the window can reload the project to get the old graph back.
        """
        self.nodes.clear()
        self._original_nodes.clear()
        self._moves.clear()
        self.traffic_lights.clear()
        self.pickup_points.clear()
        self.dropoff_points.clear()
        self.edges.clear()
        self.directed_edges.clear()
        self.curves.clear()
        self.turns.clear()
        self.widths.clear()
        self.next_id = 0
        return "网络已清空；从现在开始放节点连线。"

    def add_node(self, x, y):
        clear = self.clearance.at(x, y)
        if clear < MIN_NODE_CLEARANCE:
            return None, "这里位于未知区域或地图外，不能新增节点。"
        if self.node_near(x, y, MIN_NODE_SPACING) is not None:
            return None, "附近 8 cm 已有节点，直接点它即可。"
        node_id = self.next_id
        self.next_id += 1
        self.nodes[node_id] = (float(x), float(y))
        self._moves.clear()
        return node_id, ""

    def remove_node(self, node_id):
        if node_id not in self.nodes:
            return "没有这个节点"
        self.nodes.pop(node_id)
        self._moves.clear()
        self._original_nodes.pop(node_id, None)
        self.widths = {edge: width for edge, width in self.widths.items() if node_id not in edge}
        self.traffic_lights.discard(node_id)
        self.pickup_points.discard(node_id)
        self.dropoff_points.discard(node_id)
        self.edges = {edge for edge in self.edges if node_id not in edge}
        self.directed_edges = {edge for edge in self.directed_edges if node_id not in edge}
        self.curves = {edge: control for edge, control in self.curves.items()
                       if node_id not in edge}
        self.turns = {edge: direction for edge, direction in self.turns.items()
                      if node_id not in edge}
        return ""

    def traffic_light(self, node_id):
        return node_id in self.traffic_lights

    def set_traffic_light(self, node_id, enabled):
        if node_id not in self.nodes:
            return "没有这个节点"
        if enabled:
            self.traffic_lights.add(node_id)
        else:
            self.traffic_lights.discard(node_id)
        return ""

    def toggle_traffic_light(self, node_id):
        if node_id not in self.nodes:
            return None, "没有这个节点"
        enabled = node_id not in self.traffic_lights
        self.set_traffic_light(node_id, enabled)
        return enabled, ""

    def pickup_point(self, node_id):
        return node_id in self.pickup_points

    def set_pickup_point(self, node_id, enabled):
        if node_id not in self.nodes:
            return "没有这个节点"
        if enabled:
            # 路网上只保留一个取货点；重新设置时移动标记。
            self.pickup_points = {node_id}
        else:
            self.pickup_points.discard(node_id)
        return ""

    def toggle_pickup_point(self, node_id):
        if node_id not in self.nodes:
            return None, "没有这个节点"
        enabled = node_id not in self.pickup_points
        self.set_pickup_point(node_id, enabled)
        return enabled, ""

    def dropoff_point(self, node_id):
        return node_id in self.dropoff_points

    def set_dropoff_point(self, node_id, enabled):
        if node_id not in self.nodes:
            return "没有这个节点"
        if enabled:
            # 路网上只保留一个放货点；重新设置时移动标记。
            self.dropoff_points = {node_id}
        else:
            self.dropoff_points.discard(node_id)
        return ""

    def toggle_dropoff_point(self, node_id):
        if node_id not in self.nodes:
            return None, "没有这个节点"
        enabled = node_id not in self.dropoff_points
        self.set_dropoff_point(node_id, enabled)
        return enabled, ""

    def remove_edge(self, left, right):
        key = _edge_key(left, right)
        if key not in self.edges:
            return "这两个节点之间没有连线"
        self.edges.discard(key)
        self.directed_edges.discard((left, right))
        self.directed_edges.discard((right, left))
        self.curves.pop((left, right), None)
        self.curves.pop((right, left), None)
        self.turns.pop((left, right), None)
        self.turns.pop((right, left), None)
        self.widths.pop((left, right), None)
        self.widths.pop((right, left), None)
        self._moves.clear()
        return ""

    def connect(self, left, right):
        if left == right:
            return False, "请选择两个不同的节点"
        missing = [node_id for node_id in (left, right) if node_id not in self.nodes]
        if missing:
            return False, "节点 %d 不存在" % missing[0]
        key = _edge_key(left, right)
        if (left, right) in self.directed_edges:
            return False, "这两个节点已经按 %d→%d 方向连过" % (left, right)
        ax, ay = self.nodes[left]
        bx, by = self.nodes[right]
        length = math.hypot(bx - ax, by - ay)
        if length > LONGEST_EDGE:
            return False, "单段 %.1f m 太长，请在中间补一个节点" % length
        if length < .02:
            return False, "两点几乎重合"
        yaw = math.atan2(by - ay, bx - ax)
        samples = max(2, int(length / max(.01, self.grid["resolution"] * .5)) + 1)
        width = None
        for index in range(samples):
            t = index / (samples - 1)
            clear = self.clearance.at(ax + (bx - ax) * t, ay + (by - ay) * t)
            if clear < 0:
                return False, "这段落在未知区域或地图外"
            width = 2 * clear if width is None else min(width, 2 * clear)
        self.edges.add(key)
        self.directed_edges.add((left, right))
        self.widths[(left, right)] = width
        self._moves.clear()
        return True, "已连单向边 %d→%d，最窄 %.2f m。" % (left, right, width)

    def connect_curve(self, left, right, bend=1):
        """Connect two nodes with a smooth planar curve split into short edges."""
        if bend not in (-1, 1):
            return False, "曲线方向无效"
        if left == right or left not in self.nodes or right not in self.nodes:
            return False, "曲线端点不存在或重复"
        key = _edge_key(left, right)
        if (left, right) in self.directed_edges:
            return False, "这两个节点已经按 %d→%d 方向连过" % (left, right)
        ax, ay = self.nodes[left]
        bx, by = self.nodes[right]
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        if length > LONGEST_EDGE:
            return False, "单段 %.1f m 太长，请在中间补一个节点" % length
        if length < .06:
            return False, "两点太近，无法生成平滑曲线"
        nx, ny = -dy / length, dx / length
        mx, my = (ax + bx) / 2., (ay + by) / 2.
        cx, cy = mx + nx * bend * length * CURVE_BEND, my + ny * bend * length * CURVE_BEND
        segments = max(3, min(30, int(math.ceil(length / CURVE_STEP))))
        width = None
        for index in range(segments + 1):
            t = index / float(segments)
            one_minus = 1. - t
            x = one_minus * one_minus * ax + 2 * one_minus * t * cx + t * t * bx
            y = one_minus * one_minus * ay + 2 * one_minus * t * cy + t * t * by
            clear = self.clearance.at(x, y)
            if clear < 0:
                return False, "曲线落在未知区域或地图外"
            width = 2 * clear if width is None else min(width, 2 * clear)
        self.edges.add(key)
        self.directed_edges.add((left, right))
        self.curves[(left, right)] = (cx, cy)
        self.widths[(left, right)] = width
        self._moves.clear()
        direction = "左弯" if bend > 0 else "右弯"
        return True, "已添加%s单向曲线 %d→%d，最窄 %.2f m。" % (
            direction, left, right, width)

    def preview_move(self, node_id, x, y):
        return build_move(self.network(), node_id, (x, y), self.clearance,
                          MIN_NODE_SPACING, LONGEST_EDGE)

    def move_node(self, node_id, x, y):
        """Validate all incident edges, then commit the move as one undoable edit."""
        move = self.preview_move(node_id, x, y)
        if move.error:
            return move.error
        if math.dist(self.nodes[node_id], (x, y)) < 1e-9:
            return ""
        self._moves.append((node_id, self.nodes[node_id],
                            {edge: self.curves[edge] for edge in move.controls},
                            {edge: self.widths[edge] for edge in move.widths}))
        self.nodes[node_id] = (x, y)
        self.curves.update(move.controls)
        self.widths.update(move.widths)
        return ""

    def undo_move(self):
        if not self._moves:
            return None
        node_id, position, controls, widths = self._moves.pop()
        self.nodes[node_id] = position
        self.curves.update(controls)
        self.widths.update(widths)
        return node_id

    # -- output -----------------------------------------------------------------
    def network(self):
        links = {node_id: set() for node_id in self.nodes}
        for left, right in self.directed_edges:
            links[left].add(right)
        nodes = []
        for node_id, (x, y) in self.nodes.items():
            original = self._original_nodes.get(node_id)
            targets = links[node_id]
            ordered = tuple(t for t in original.to if t in targets) if original else ()
            ordered += tuple(sorted(targets.difference(ordered)))
            nodes.append(RoadNode(
                node_id, x, y, to=ordered, yaw=original.yaw if original else None,
                name=original.name if original else "路口%d" % node_id,
                traffic_light=node_id in self.traffic_lights,
                curves=tuple((t,) + self.curves[node_id, t] for t in sorted(targets)
                             if (node_id, t) in self.curves),
                turns=tuple((t, self.turns[node_id, t]) for t in ordered
                            if (node_id, t) in self.turns),
                pickup_point=node_id in self.pickup_points,
                dropoff_point=node_id in self.dropoff_points))
        return RoadNetwork(nodes)

    def edge_widths(self):
        widths = {}
        for left, right in self.directed_edges:
            value = round(max(0., self.widths.get((left, right), 0.)), 3)
            widths["%d:%d" % (left, right)] = value
        return widths

    def save(self):
        if not self.edges:
            raise ValueError("还没有连线；先放两个节点再点它们连线。")
        self.project = save_network(self.project.path, self.network(), self.edge_widths(), self.footprint)
        self._moves.clear()
        return self.project
