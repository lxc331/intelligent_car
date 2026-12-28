"""Desktop-only closure preview for labelled dots and road-planner routes."""
from collections import Counter
from dataclasses import dataclass
import math

from .road_smoothing import fixed_junctions, smooth_road_path
from .route_chain import dotted_path_on_network
from .route_turns import _junction_indices


@dataclass(frozen=True)
class Closure:
    labels: tuple
    returning: tuple
    changes: tuple
    gates: tuple

    def rotate(self, gate):
        if gate not in self.gates:
            raise ValueError("计圈节点须在一圈内仅经过一次")
        i = self.labels.index(gate)
        return self.labels[i:-1] + self.labels[:i+1]

    def preferred_gate(self, network):
        if len(self.returning) == 1 and self.labels[0] in self.gates:
            return self.labels[0]
        for gate in self.gates:
            ids = self.rotate(gate)
            a, b, c = (network.node(i) for i in (ids[-2], gate, ids[1]))
            if (b.traffic_light or b.pickup_point or b.dropoff_point
                    or a.turn_to(gate) or b.turn_to(c.id)):
                continue
            incoming = complex(b.x-a.x, b.y-a.y)
            outgoing = complex(c.x-b.x, c.y-b.y)
            turn = outgoing * incoming.conjugate()
            if (min(abs(incoming), abs(outgoing)) >= .5
                    and abs(math.atan2(turn.imag, turn.real)) < math.radians(5)):
                return gate
        return self.gates[0]


def preview_closure(network, labels, points):
    """Only bypass a redundant, nearly collinear dot on an existing directed edge."""
    if not network or len(labels) < 2 or len(labels) != len(points) or None in labels:
        raise ValueError("闭合路线需要带节点编号的打点或自主规划路线")
    ids, changes = [], []
    for node_id, point in zip(labels, points):
        node = network.node(node_id)
        if math.dist(node.pose[:2], point[:2]) > .001:
            raise ValueError("节点 #%s 与存档坐标不一致，请核对当前路网" % node_id)
        if ids and node_id not in network.node(ids[-1]).to:
            prev = network.node(ids[-1])
            prior = network.node(ids[-2]) if len(ids) > 1 else None
            if (not prior or node_id not in prior.to or prior.curve_to(node_id) is not None
                    or prev.traffic_light or prev.pickup_point or prev.dropoff_point
                    or network.length(prior.id, prev.id) + network.length(prev.id, node_id)
                    - network.length(prior.id, node_id) > .0001):
                raise ValueError("路网没有 #%s → #%s 的方向边，请重新选点" % (prev.id, node_id))
            changes.append((prior.id, ids.pop(), node_id))
        ids.append(node_id)
    returning = network.shortest_path(ids[-1], ids[0])
    ids.extend(returning[1:])
    counts = Counter(ids[:-1])
    gates = tuple(i for i, count in counts.items() if count == 1)
    if len(counts) < 3 or not gates:
        raise ValueError("需要至少三个不同节点，且有一处不重复的计圈位置")
    return Closure(tuple(ids), returning, tuple(changes), gates)


def closure_path(network, labels, grid, radius):
    points = tuple(network.node(i).pose[:2] for i in labels)
    raw = dotted_path_on_network(points, labels, network)
    return smooth_road_path(raw, points, grid=grid, fixed=fixed_junctions(network, labels),
                            corner_radius=radius, centerline_only=True)


def loop_signals(network, labels, vertices, path, loop):
    indices = _junction_indices(path, vertices)
    if indices is None:
        raise ValueError("无法按行驶顺序匹配循环检查点")
    stations = tuple(loop.stations[i] for i, nid in zip(indices, labels[:-1])
                     if network.node(nid).traffic_light)
    return stations, loop.length, loop.laps
