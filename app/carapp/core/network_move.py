"""Preview a single road-node move without changing the editor or the project."""
from dataclasses import dataclass, replace
import math

from carapp.core.road_network import RoadNetwork


@dataclass(frozen=True)
class MovePreview:
    network: RoadNetwork
    controls: dict
    widths: dict
    error: str


def _follow_endpoint(start, end, control, new_start, new_end):
    """Keep the control's longitudinal fraction and signed bend in the chord frame."""
    a, b = complex(*start), complex(*end)
    u, v = complex(*new_start), complex(*new_end)
    if abs(b - a) < 1e-9:
        raise ValueError("原曲线端点重合，无法保留弯曲方向")
    fraction = (complex(*control) - a) / (b - a)
    point = u + fraction * (v - u)
    return point.real, point.imag


def build_move(network, node_id, point, clearance, spacing, longest):
    if node_id not in network.nodes:
        return MovePreview(network, {}, {}, "没有这个节点")
    if not all(math.isfinite(value) for value in point):
        return MovePreview(network, {}, {}, "节点坐标无效")
    error = ""
    if clearance.at(*point) < 0:
        error = "节点位于未知区域或地图外"
    elif any(n.id != node_id and math.dist(point, (n.x, n.y)) < spacing - 1e-9
             for n in network):
        error = "与其他节点的距离不能小于 8 cm"

    nodes = dict(network.nodes)
    nodes[node_id] = replace(nodes[node_id], x=point[0], y=point[1])
    controls, widths = {}, {}
    affected = [(a, b) for a, b, _ in network.edges() if node_id in (a, b)]
    for a, b in affected:
        control = network.curve(a, b)
        if control is None:
            continue
        try:
            controls[a, b] = _follow_endpoint(
                network.node(a).pose[:2], network.node(b).pose[:2], control,
                nodes[a].pose[:2], nodes[b].pose[:2])
        except ValueError as exc:
            error = error or str(exc)
    for a in {source for source, _ in controls}:
        curves = tuple((b,) + controls.get((a, b), (x, y)) for b, x, y in nodes[a].curves)
        nodes[a] = replace(nodes[a], curves=curves)
    preview = RoadNetwork(nodes.values())
    step = max(.01, clearance.grid["resolution"] * .5)
    for a, b in affected:
        if error:
            break
        if preview.length(a, b) > longest + 1e-9:
            error = f"连线 {a}→{b} 超过 {longest:.1f} m，请缩短距离"
            break
        width = min(2 * clearance.at(x, y) for x, y, _ in preview.edge_points(a, b, step))
        if width < 0:
            error = f"连线 {a}→{b} 穿过未知区域或地图外"
            break
        widths[a, b] = width
    return MovePreview(preview, controls, widths, error)
