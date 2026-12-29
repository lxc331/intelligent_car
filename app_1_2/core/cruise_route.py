"""闭合打点存档 → 可下发的循环巡航路线（纯数据，不连接车辆）。

路线来源与桌面端导航页一致：``app/捕获/导航路线/*.json`` 中 ``kind="dots"``
的闭合打点存档。按存档里的 ``map`` 找到沙盘工程，用存档的标号顺序在当前路网上取边与走向；
**位置锚点优先对齐当前路网节点的坐标**（不用存档里旧的打点 XY，避免路网微调后路线偏离节点、
圆角平滑因对不上锚点而失效），再由车端同一个 ``LoopRoute`` 校验闭合、首尾朝向和最短长度。
路线构建逻辑直接复用桌面端 ``carapp.core`` 的模块，避免两套实现在圆角、转向标注或循环检查上分叉。
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
APP_DIR = REPO_ROOT / "app"
DEFAULT_ROUTE = APP_DIR / "捕获" / "导航路线" / "小车路线_4版.json"
MAX_GATE_HEADING = math.radians(12)

# 桌面端导航运行时（SSH 远程脚本、工程/路网/地图加载、循环校验、路网平滑）只在 app/ 下。
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.core.sandbox_project import load_project  # noqa: E402
from carapp.core.loop_route import LoopRoute  # noqa: E402
from carapp.core.navigation_path import checked_path, interpolate  # noqa: E402
from carapp.core.road_smoothing import (  # noqa: E402
    check_centerline,
    fixed_junctions,
    smooth_road_path,
)
from carapp.core.route_chain import dotted_path_on_network  # noqa: E402
from carapp.core.route_turns import _junction_indices, turn_profile  # noqa: E402

UNLIMITED_LAPS = 0


@dataclass(frozen=True)
class Gate:
    """环线上可作为计圈起点（= 车辆起步点）的节点。"""

    index: int
    label: int | None
    station: float
    heading_change: float
    straight: bool

    def as_dict(self):
        return {
            "label": self.label,
            "station": round(self.station, 3),
            "heading_change_deg": round(math.degrees(self.heading_change), 1),
            "straight": self.straight,
        }


@dataclass(frozen=True)
class CruiseRoute:
    """一条已还原、已校验的闭合巡航路线。"""

    archive: Path
    name: str
    map_key: str
    project_path: Path
    project: object
    points: tuple
    profile: str
    length: float
    gates: tuple
    labels: tuple = ()
    stroke: tuple = ()

    @property
    def project_id(self):
        return str(self.project.metadata["id"])

    def gate_for(self, distance):
        """取距离存档起点 ``distance`` 米处、可作计圈起点的节点。

        优先直道（进出段都不是转弯）且航向连续的节点；没有直道时退而求其次。
        """
        if not self.gates:
            raise ValueError("路线上没有可用的计圈节点")
        target = float(distance) % self.length if self.length > 0 else 0.0
        smooth = [gate for gate in self.gates if gate.heading_change <= MAX_GATE_HEADING]
        straight = [gate for gate in smooth if gate.straight]
        pool = straight or smooth or list(self.gates)
        return min(pool, key=lambda gate: (abs(gate.station - target), gate.heading_change))

    def gate_by_label(self, label):
        """按路网节点号取计圈起点。"""
        try:
            wanted = int(label)
        except (TypeError, ValueError):
            raise ValueError("计圈起点节点号无效：%r" % (label,)) from None
        for gate in self.gates:
            if gate.label == wanted:
                return gate
        raise ValueError("节点 #%d 不在该路线上，无法作为计圈起点" % wanted)

    def plan(self, gate):
        """把环线旋转到 ``gate`` 处起步，仍是首尾相接的闭合路径。"""
        count = len(self.points) - 1
        if not 0 <= gate.index < count:
            raise ValueError("计圈起点不在路线上")
        points = (self.points[gate.index:-1] + self.points[:gate.index]
                  + (self.points[gate.index],))
        profile = (self.profile[gate.index:] + self.profile[:gate.index]) if self.profile else ""
        # 桌面 route_labels / drawn_line：按起步标号旋转（不是按平滑点下标），
        # 保证 drawn_line 与 labels 逐点一一对应，供 loop_signals 匹配检查点里程。
        labels = tuple(self.labels or ())
        stroke = tuple(self.stroke or ())
        labels_rot, drawn_rot = labels, stroke
        if labels and len(labels) >= 2 and labels[0] == labels[-1]:
            core_labels = list(labels[:-1])
            if gate.label in core_labels:
                k = core_labels.index(gate.label)
                rotated = core_labels[k:] + core_labels[:k]
                labels_rot = tuple(rotated + [rotated[0]])
                if len(stroke) == len(labels):
                    core_stroke = list(stroke[:-1])
                    rotated_stroke = core_stroke[k:] + core_stroke[:k]
                    drawn_rot = tuple(rotated_stroke + [rotated_stroke[0]])
        LoopRoute(points, profile or None, UNLIMITED_LAPS)
        return LoopPlan(points=points, profile=profile, gate=gate, length=self.length,
                        labels=labels_rot, drawn_line=drawn_rot)


@dataclass(frozen=True)
class LoopPlan:
    """旋转到起步点之后的闭环：首点即车辆应停放的位置与朝向。"""

    points: tuple
    profile: str
    gate: Gate
    length: float
    labels: tuple = ()
    drawn_line: tuple = ()

    @property
    def start_pose(self):
        return self.points[0]


@dataclass(frozen=True)
class LaunchPlan:
    """一次 ``follow_path`` 的完整载荷（含从当前定位到起点的接入段）。"""

    points: tuple
    profile: str
    loop_start: int
    laps: int
    connector: float
    note: str


def _stations(points):
    stations = [0.0]
    for a, b in zip(points, points[1:]):
        stations.append(stations[-1] + math.dist(a[:2], b[:2]))
    return stations


def _gates(points, profile, vertices, labels):
    """按行进顺序把标号节点对到路径顶点，并记下能否作为计圈起点。"""
    indices = _junction_indices(points, vertices)
    if indices is None:
        return (Gate(index=0, label=labels[0] if labels else None, station=0.0,
                     heading_change=0.0, straight=True),)
    stations = _stations(points)
    count = len(points) - 1
    tags = profile or "?" * count
    gates = []
    for label, index in zip(labels[:-1], indices[:-1]):
        index = int(index) % count
        before = points[index - 1][2] if index > 0 else points[-1][2]
        change = abs(math.remainder(points[index][2] - before, math.tau))
        straight = tags[(index - 1) % count] not in "LR" and tags[index % count] not in "LR"
        gates.append(Gate(index=index, label=label, station=stations[index],
                          heading_change=change, straight=straight))
    return tuple(gates)


def _project_path(archive, archive_path, app_dir, maps_dir):
    """按存档的 ``map`` 字段找沙盘工程：优先仓库内的 app/，其次后端自己的地图目录。"""
    map_key = str(archive.get("map") or "").strip()
    if not map_key:
        raise ValueError("路线存档缺少地图信息")
    map_path = Path(map_key)
    candidates = []
    if map_path.is_absolute():
        candidates.append(map_path)
    else:
        if app_dir is not None:
            candidates.append(Path(app_dir) / map_path)
        if maps_dir is not None:
            parts = map_path.parts
            relative = Path(*parts[1:]) if parts and parts[0] == "savedMap" else map_path
            candidates.append(Path(maps_dir) / relative)
        candidates.append(archive_path.parent / map_path)
    for candidate in candidates:
        project = candidate.parent / "sandbox.json"
        if project.is_file():
            return project
    raise ValueError("找不到路线使用的地图工程：%s" % map_key)


def load_route(archive_path=DEFAULT_ROUTE, *, app_dir=APP_DIR, maps_dir=None,
               corner_radius=0.05):
    """读取闭合打点存档并还原成已校验的闭合路线。"""
    archive_path = Path(archive_path)
    try:
        archive = json.loads(archive_path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ValueError("读取巡航路线失败：%s" % exc) from None
    except ValueError:
        raise ValueError("巡航路线存档不是有效的 JSON") from None
    if not isinstance(archive, dict):
        raise ValueError("巡航路线存档格式不正确")
    if str(archive.get("kind") or "stroke") != "dots":
        raise ValueError("巡航只支持闭合打点存档（kind=dots）")
    stroke = archive.get("stroke") or []
    raw_labels = archive.get("labels") or []
    if not isinstance(stroke, list) or len(stroke) < 3:
        raise ValueError("巡航路线点数不足")
    try:
        stroke_points = tuple((float(point[0]), float(point[1])) for point in stroke)
        labels = tuple(int(value) for value in raw_labels)
    except (TypeError, ValueError, IndexError):
        raise ValueError("巡航路线坐标或节点编号无效") from None
    if len(labels) != len(stroke_points):
        raise ValueError("打点标号与坐标数量不一致")
    if labels[0] != labels[-1]:
        raise ValueError("巡航路线不是闭合路线，请使用闭合打点存档")
    if math.dist(stroke_points[0], stroke_points[-1]) > 0.001:
        raise ValueError("巡航路线首尾坐标不一致")

    project_path = _project_path(archive, archive_path, app_dir, maps_dir)
    try:
        project = load_project(project_path)
    except (OSError, ValueError, KeyError) as exc:
        raise ValueError("沙盘工程无法载入：%s" % exc) from None
    network = project.network
    grid = project.localization.grid
    # 位置锚点取最新路网节点坐标：存档 stroke 只是生成时的打点位置，路网节点移动后不再准确。
    anchors = []
    for label in labels:
        try:
            pose = network.node(label).pose
            anchors.append((float(pose[0]), float(pose[1])))
        except (ValueError, KeyError, TypeError, AttributeError, IndexError) as exc:
            raise ValueError("巡航路线的节点 #%s 不在当前路网中（%s）" % (label, exc)) from None
    vertices = tuple(anchors)
    try:
        radius = float(corner_radius)
        if not math.isfinite(radius) or not 0.0 <= radius <= 0.5:
            raise ValueError
    except (TypeError, ValueError):
        radius = 0.05
    raw = dotted_path_on_network(vertices, labels, network)
    try:
        points = smooth_road_path(raw, vertices, fixed=fixed_junctions(network, labels),
                                  corner_radius=radius, centerline_only=True, grid=grid)
        check_centerline(points, grid)
        profile = turn_profile(network, labels, vertices, points) or ""
        LoopRoute(points, profile or None, UNLIMITED_LAPS)
    except (ValueError, TypeError) as exc:
        raise ValueError("巡航路线无法还原：%s" % exc) from None
    stations = _stations(points)
    return CruiseRoute(
        archive=archive_path,
        name=str(archive.get("name") or archive_path.stem),
        map_key=str(archive.get("map") or ""),
        project_path=project_path,
        project=project,
        points=tuple(points),
        profile=profile,
        length=stations[-1],
        gates=_gates(points, profile, vertices, labels),
        labels=tuple(labels),
        stroke=stroke_points,
    )


def loop_options(network, plan, *, laps=UNLIMITED_LAPS):
    """与桌面 ``_loop_options``（navigation.py 3093–3100 行）一致的循环参数与红绿灯站点。"""
    from carapp.core.route_closure import loop_signals, preview_closure

    labels = tuple(plan.labels or ())
    drawn = tuple(plan.drawn_line or ())
    if not labels or not drawn:
        raise ValueError("请重新点「闭合路线」确认计圈节点和方向边")
    closure = preview_closure(network, labels, drawn)
    if closure.changes or labels[0] not in closure.gates:
        raise ValueError("请重新点「闭合路线」确认计圈节点和方向边")
    loop = LoopRoute(plan.points, None, laps)
    signals = loop_signals(network, labels, drawn, plan.points, loop)
    return dict(laps=int(laps)), signals


def launch_payload(plan, pose, *, max_gap=0.15, grid=None):
    """生成 ``follow_path`` 载荷：从当前实时定位接入起步点，再无限循环。

    与桌面端 ``navigation.py`` 的 ``_launch_points`` + ``_loop_options`` + ``launch_route`` 一致：
    - ``pose`` 必须是 AMCL 收敛后的实时定位（新鲜度与稳定性由调用方在发车前把关）；
    - 接入段首点严格等于实时定位 ``(x, y, yaw)``，终点为 ``(start_x, start_y, yaw)``，
      按 2.5 cm 插值接到环线起点；``loop_start`` 为接入段点数；
    - 接入段 ``checked_path`` 拼接校验失败时，与桌面 ``_launch_points`` 一样退回原规划线；
    - 距环线起点超过 ``max_gap``（桌面 ``_loop_options`` 为 0.15 m）时拒绝发车；
    - 打点路线 ``centerline_only=True``：最终下发线（含接入段）必须通过
      ``check_centerline(points, grid)`` 底图占据栅格检查，失败直接取消发车（桌面 3128–3134 行）。
    """
    plan_points = checked_path(plan.points)
    if not pose or len(pose) < 3:
        raise ValueError("车辆当前定位无效")
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        raise ValueError("车辆当前定位无效")
    current = (x, y, yaw)
    start = plan_points[0]
    gap = math.dist(current[:2], start[:2])
    if gap > max_gap:
        raise ValueError("车辆定位与计圈节点相差 %.2f m（上限 %.2f m），请把车放到起点附近再启动"
                         % (gap, max_gap))
    heading = math.atan2(math.sin(yaw - start[2]), math.cos(yaw - start[2]))
    if gap <= 0.02 and abs(heading) <= 0.05:
        merged = tuple(plan_points)
        note = "首点已对齐当前定位"
    else:
        connector = interpolate((current, (start[0], start[1], current[2])), step=0.025)
        merged = tuple(connector[:-1]) + tuple(plan_points)
        note = "已从当前定位接入 %.2f m（朝向差 %.0f°）" % (gap, math.degrees(abs(heading)))
    try:
        checked = checked_path(merged)
    except ValueError:
        # 桌面 _launch_points：接入段 checked_path 校验失败时按原规划线下发。
        checked = tuple(plan_points)
        note = "接入段校验失败，按原规划线"
    if math.dist(checked[0][:2], plan_points[0][:2]) > max_gap:
        raise ValueError("请将小车放在计圈节点附近，并确认定位与朝向")
    loop_start = len(checked) - len(plan_points)
    profile = (("?" * loop_start + plan.profile) if plan.profile else "")
    LoopRoute(checked, profile or None, UNLIMITED_LAPS, loop_start)
    if grid is not None:
        try:
            check_centerline(checked, grid)
        except ValueError as exc:
            raise ValueError("发车前检查失败：%s" % exc) from None
    return LaunchPlan(points=checked, profile=profile, loop_start=loop_start,
                      laps=UNLIMITED_LAPS, connector=math.dist(current[:2], start[:2]) if loop_start else 0.0,
                      note=note)
