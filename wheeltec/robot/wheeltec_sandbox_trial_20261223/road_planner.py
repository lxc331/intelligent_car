"""Directed sandbox routes. Shared by the offline console and the Jetson."""
from __future__ import annotations

from contextlib import contextmanager
from copy import copy
import hashlib
import heapq
import json
import math
from pathlib import Path
import tempfile
import threading

from route_controller import (
    LOOP_IDS, check_edges, dense_path, finite, load_route_waypoints, parse_p5_pgm, wrap_angle,
)

# Use the measured WHEELTEC dimensions and the existing trial's longitudinal
# offsets, not the other platform's footprint in sandbox.json.
FRONT, REAR, HALF_WIDTH = 0.22, 0.10, 0.085
TURN_RADIUS = 0.30
MAX_JOIN_DEG = 45
PRESETS = (
    ("沙盘左圈", (1, 123, 271, 250, 257, 278, 296, 175, 281, 230, 234, 238, 247, 246, 96, 147, 94, 1)),
    ("沙盘右圈", (278, 296, 175, 281, 230, 182, 185, 186, 188, 171, 149, 242, 155, 220, 222, 279, 278)),
)


def curve_radius(a, b, c):
    """Minimum curvature radius of a quadratic Bezier, including both endpoints."""
    if b is None:
        return None
    ux, uy = b[0] - a[0], b[1] - a[1]
    vx, vy = c[0] - 2*b[0] + a[0], c[1] - 2*b[1] + a[1]
    cross = abs(ux*vy - uy*vx)
    if cross < 1e-12:
        return None
    t = min(1.0, max(0.0, -(ux*vx + uy*vy) / (vx*vx + vy*vy)))
    return 2.0 * math.hypot(ux + t*vx, uy + t*vy)**3 / cross


class RoadNetwork:
    def __init__(self, path: Path, map_dir: Path):
        self.sha256 = hashlib.sha256(path.read_bytes()).hexdigest()
        self.id = self.sha256[:16]
        self.nodes = load_route_waypoints(path, LOOP_IDS)
        if self.id.startswith("dc2be242") and 186 in self.nodes and 188 in self.nodes[186].get("to", []):
            node = self.nodes[186]
            curve_to = node.get("curve_to") or {}
            if 188 not in curve_to and "188" not in curve_to:
                node = dict(node)
                node["curve_to"] = {**curve_to, 188: [3.64, 0.015]}
                turn_to = dict(node.get("turn_to") or {})
                turn_to.setdefault(188, "right")
                node["turn_to"] = turn_to
                self.nodes[186] = node
        meta = path.with_name("sandbox.json")
        self.widths = {}
        if self.id != "92812fc339fe3373":
            data = json.loads(meta.read_text(encoding="utf-8"))
            if (data["frame"] != "map" or data["sha256"]["road_network.yaml"] != self.sha256
                    or data["id"] != "28c3627578fc"):
                raise ValueError("路网与沙盘版本不一致")
            self.widths = data["edge_widths"]
        # The exports share one 5 cm map. Combine road and keepout masks
        # with occupied SLAM cells. Rows run downward from the top of the PGM.
        rasters = [parse_p5_pgm((map_dir / name).read_bytes())
                   for name in ("map.pgm", "roads.pgm", "keepout.pgm")]
        if any(r[:2] != (266, 270) for r in rasters):
            raise ValueError("沙盘栅格尺寸不一致")
        self.free = bytes(m > 210 and r > 210 and k > 210
                          for m, r, k in zip(*(a[2] for a in rasters)))
        self.edges = {(u, v): self._edge(u, v) for u, n in self.nodes.items() for v in n["to"]}
        if self.widths and any(not isinstance(e["width_m"], (float, int)) for e in self.edges.values()):
            raise ValueError("缺少车道宽度数据")
        self.refined_edits = {}
        rp_path = path.with_name("right_loop_preset.json")
        if rp_path.is_file():
            try:
                rp = json.loads(rp_path.read_text(encoding="utf-8"))
                if rp.get("network_id") == self.id and isinstance(rp.get("edits"), dict):
                    self.refined_edits = rp["edits"]
            except (OSError, ValueError):
                pass

    def refined_edits_for_nodes(self, nodes, edits=None):
        """Merge verified right-loop curve refinements for edges present in nodes without overriding user edits."""
        base_edges = (self.refined_edits or {}).get("edges") or {}
        base_nodes = (self.refined_edits or {}).get("nodes") or {}
        if not base_edges:
            return edits or {}
        merged_edges = dict((edits or {}).get("edges") or {})
        merged_nodes = dict((edits or {}).get("nodes") or {})
        touched_nodes = set()
        for u, v in zip(nodes, nodes[1:]):
            key = f"{u}:{v}"
            if key in base_edges:
                if key not in merged_edges:
                    merged_edges[key] = base_edges[key]
                touched_nodes.add(str(u))
                touched_nodes.add(str(v))
        for nid in touched_nodes:
            if nid in base_nodes and nid not in merged_nodes:
                merged_nodes[nid] = base_nodes[nid]
        out = {}
        if merged_nodes:
            out["nodes"] = merged_nodes
        if merged_edges:
            out["edges"] = merged_edges
        return out

    def _free(self, x, y):
        col, row = math.floor((x + 5.04) / 0.05), 269 - math.floor((y + 7.53) / 0.05)
        return 0 <= col < 266 and 0 <= row < 270 and self.free[row * 266 + col]

    def _body_clear(self, pose):
        # Sample the perimeter along the tangent. A warning is a geometric
        # screen, not a prediction of actual Pure Pursuit wheel tracks.
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        for side in (-HALF_WIDTH, HALF_WIDTH):
            for i in range(17):
                offset = -REAR + (FRONT + REAR)*i/16
                if not self._free(x + c*offset - s*side, y + s*offset + c*side):
                    return False
        for end in (-REAR, FRONT):
            for i in range(-4, 5):
                side = HALF_WIDTH*i/5
                if not self._free(x + c*end - s*side, y + s*end + c*side):
                    return False
        return True

    def _edge(self, u, v, original=None):
        a, b = self.nodes[u], self.nodes[v]
        ctrl = (a.get("curve_to") or {}).get(v)
        radius = curve_radius(a["pose"], ctrl, b["pose"])
        pts = dense_path(self.nodes, (u, v))
        width = original["width_m"] if original else self.widths.get(f"{u}:{v}")
        line_clear = all(self._free(x, y) for x, y, _ in dense_path(self.nodes, (u, v), 0.005))
        # Retain the original small loop's first bend. Keep new bends that
        # exceed the steering limit out of automatic joins and vehicle loads.
        minimum = TURN_RADIUS
        if original and not original["blocked"] and original["radius_m"]:
            minimum = min(minimum, original["radius_m"])
        tight = radius is not None and radius + 1e-8 < minimum and (
            original is not None or (u, v) not in {(123, 271), (279, 278)}
        )
        blocked = not line_clear or (width is not None and width <= 2*HALF_WIDTH) or tight
        return dict(length_m=sum(math.dist(p[:2], q[:2]) for p, q in zip(pts, pts[1:])),
                    width_m=width, radius_m=radius, blocked=blocked, center_clear=line_clear,
                    footprint_clear=all(self._body_clear(p) for p in pts),
                    start_yaw=pts[0][2], end_yaw=pts[-1][2])

    def _turn(self, incoming, outgoing):
        delta = self.edges[outgoing]["start_yaw"] - self.edges[incoming]["end_yaw"]
        return abs(math.degrees(wrap_angle(delta)))

    def _join(self, prefix, end):
        # The incoming edge determines the turn at each junction. Prefer a
        # usable detour; if none exists, let the preview explain the conflict.
        start = prefix[-1]
        if (start, end) in self.edges:
            return start, end
        heap = [(0, 0., (start,))]
        visited = set()
        while heap:
            risk, length, path = heapq.heappop(heap)
            u = path[-1]
            if u == end:
                return path
            incoming = path[-2:] if len(path) > 1 else tuple(prefix[-2:])
            if incoming in visited:
                continue
            visited.add(incoming)
            for v in self.nodes[u]["to"]:
                if v in path:
                    continue
                edge = self.edges[u, v]
                cost = risk + int(edge["blocked"])
                if len(incoming) == 2:
                    cost += self._turn(incoming, (u, v)) > MAX_JOIN_DEG
                if v == end == prefix[0]:
                    cost += self._turn((u, v), tuple(prefix[:2])) > MAX_JOIN_DEG
                elif v in prefix:
                    cost += 1
                heapq.heappush(heap, (cost, length + edge["length_m"], path + (v,)))
        raise ValueError(f"{start} → {end} 无有向路径")

    def _edited(self, ids, edits):
        """Expand route-local via points to temporary IDs. Never mutate the shared map."""
        if not self.widths or not isinstance(edits, dict) or edits.keys() - {"nodes", "edges"}:
            raise ValueError("路网不支持该微调格式")
        if len(json.dumps(edits)) > 16000:
            raise ValueError("微调点过多，请分段规划")
        moved, split = edits.get("nodes", {}), edits.get("edges", {})
        if (not isinstance(moved, dict) or not isinstance(split, dict)
                or moved.keys() - {str(i) for i in ids}
                or split.keys() - {f"{u}:{v}" for u, v in zip(ids, ids[1:])}):
            raise ValueError("微调包含当前路线以外的节点或路段")

        def point(p):
            if (not isinstance(p, list) or len(p) != 2 or not all(finite(c) for c in p)
                    or not (-5.04 <= p[0] < 8.26 and -7.53 <= p[1] < 5.97)):
                raise ValueError("微调坐标不在沙盘地图内")
            return p

        graph = copy(self)
        graph.nodes, graph.edges = self.nodes.copy(), self.edges.copy()
        for key, xy in moved.items():
            node = self.nodes[int(key)]
            if node.get("traffic_light"):
                raise ValueError(f"信号点 {key} 的位置固定")
            graph.nodes[int(key)] = dict(node, pose=point(xy))
        expanded, labels = [ids[0]], []
        for u, v in zip(ids, ids[1:]):
            key = f"{u}:{v}"
            parts = split.get(key, [{"ctrl": (self.nodes[u].get("curve_to") or {}).get(v)}])
            if not isinstance(parts, list) or not parts or len(expanded) + len(parts) > 128:
                raise ValueError("路线含经过点总计最多 128 点")
            for j, part in enumerate(parts):
                last = j == len(parts) - 1
                if not isinstance(part, dict) or set(part) != ({"ctrl"} if last else {"ctrl", "via"}):
                    raise ValueError(f"{u} → {v} 的经过点或控制点无效")
                a, b = expanded[-1], v if last else -len(expanded)
                if not last:
                    graph.nodes[b] = dict(pose=point(part["via"]), to=[])
                if key in split:
                    src = graph.nodes[a]
                    controls = (src.get("curve_to") or {}).copy()
                    controls[b] = point(part["ctrl"]) if part["ctrl"] is not None else None
                    graph.nodes[a] = dict(src, to=[*src["to"], b], curve_to=controls)
                if key in split or str(u) in moved or str(v) in moved:
                    start, end = graph.nodes[a]["pose"], graph.nodes[b]["pose"]
                    ctrl = part["ctrl"]
                    if math.dist(start, end) < 0.02:
                        raise ValueError(f"{u} → {v} 相邻点距离不足 2 cm")
                    if ctrl and any(sum((c-x)*(y-x) for c, x, y in zip(ctrl, p, q)) <= 0
                                    for p, q in ((start, end), (end, start))):
                        raise ValueError(f"{u} → {v} 控制点超出路段端点，请避免折返")
                    graph.edges[a, b] = graph._edge(a, b, self.edges[u, v])
                expanded.append(b)
                labels.append(f"{u} → {v}")
        return graph, expanded, labels

    def plan(self, selected, *, fill=False, edits=None, with_path=False):
        if (not isinstance(selected, (list, tuple)) or not 2 <= len(selected) <= 128
                or any(type(i) is not int or i not in self.nodes for i in selected)):
            raise ValueError("请选择路网上的 2 至 128 个节点")
        ids = [selected[0]]
        for u, v in zip(selected, selected[1:]):
            if u == v:
                raise ValueError("相邻选点不能相同")
            ids.extend(self._join(ids, v)[1:] if fill else [v])
            if len(ids) > 128:
                raise ValueError("补齐后超过 128 个节点，请分段规划")
        check_edges(self.nodes, ids)
        if edits is None:
            edits = {}
        if edits != {}:
            graph, expanded, labels = self._edited(ids, edits)
        else:
            graph, expanded = self, ids
            labels = [f"{u} → {v}" for u, v in zip(ids, ids[1:])]
        links = list(zip(expanded, expanded[1:]))
        loop = ids[0] == ids[-1]
        is_small = not edits and loop and len(ids) == len(LOOP_IDS) and set(links) == set(zip(LOOP_IDS, LOOP_IDS[1:]))
        blocked, warnings = [], []
        for i, pair in enumerate(links):
            e = graph.edges[pair]
            label = labels[i]
            if not e["center_clear"]:
                blocked.append(f"{label} 穿过禁行区域")
            elif e["width_m"] is not None and e["width_m"] <= 2*HALF_WIDTH:
                blocked.append(f"{label} 车道窄于车身")
            if not e["footprint_clear"] and not e["blocked"]:
                warnings.append(f"{label} 车身可能越界")
            if e["width_m"] is not None and 2*HALF_WIDTH < e["width_m"] < 0.30:
                warnings.append(f"{label} 车道仅 {e['width_m']:.2f} m")
            if e["radius_m"] is not None and e["radius_m"] < TURN_RADIUS:
                (blocked if e["blocked"] else warnings).append(f"{label} 弯道半径 {e['radius_m']:.3f} m")
            if i or loop:
                jump = graph._turn(links[i-1], pair)
                if jump > MAX_JOIN_DEG:
                    blocked.append(f"{label} 接缝转角 {jump:.0f}°")
        # Repeated junctions are displayable, but the nearest-point tracker
        # cannot disambiguate multiple visits at rejoin.
        if len(set(ids)) < len(ids) - int(loop):
            blocked.append("路线重复经过同一节点，请拆成单独路线")
        if not self.widths and tuple(ids) != LOOP_IDS:
            blocked.append("回退路网仅执行原小圈")
        widths = [graph.edges[k]["width_m"] for k in links if graph.edges[k]["width_m"] is not None]
        radii = [graph.edges[k]["radius_m"] for k in links if graph.edges[k]["radius_m"] is not None]
        return dict(network_id=self.id, nodes=ids, edits=edits, closed=loop, small_loop=is_small,
                    **({"path": dense_path(graph.nodes, expanded)} if with_path else {}),
                    length_m=round(sum(graph.edges[k]["length_m"] for k in links), 4),
                    start_yaw=graph.edges[links[0]]["start_yaw"], end_yaw=graph.edges[links[-1]]["end_yaw"],
                    min_width_m=min(widths, default=None), min_radius_m=min(radii, default=None),
                    blocked=list(dict.fromkeys(blocked)), warnings=list(dict.fromkeys(warnings)))


def route_name(name, vehicle_id=None):
    if not isinstance(name, str) or not name.strip() or len(name) > 32 or not name.isprintable():
        raise ValueError("路线名称需为 1 至 32 个可显示字符")
    if vehicle_id and name.strip().startswith("【2 号】" if vehicle_id == "wheeltec-01" else "【1 号】"):
        raise ValueError("车贴与专用路线不匹配")
    return name.strip()


class RouteLibrary:
    """One small, versioned Jetson file. Names never become filesystem paths."""
    def __init__(self, path, graph):
        self.path, self.graph = path, graph
        self.default_path = path.with_name(path.stem + "_default.json")
        self.lock = threading.Lock()

    def read_default(self, vehicle_id):
        # An old unbound or damaged snapshot must not silently become a different route.
        try:
            e = json.loads(self.default_path.read_text(encoding="utf-8"))
            if (not isinstance(e, dict) or e.get("format") != 1 or e.get("vehicle_id") != vehicle_id
                    or e.get("network_id") != self.graph.id or not isinstance(e.get("edits"), dict)):
                raise ValueError
            name = route_name(e["name"], vehicle_id)
            plan = self.graph.plan(e["nodes"], edits=e["edits"], with_path=True)
            if plan["blocked"]:
                raise ValueError
            out = dict(name=name, plan=plan)
            for k in ("cruise_speed", "turn_speed", "stop_m"):
                if finite(e.get(k)):
                    out[k] = float(e[k])
            if type(e.get("traffic_lights")) is bool:
                out["traffic_lights"] = e["traffic_lights"]
            if isinstance(e.get("checkpoint_stops"), dict):
                out["checkpoint_stops"] = e["checkpoint_stops"]
            return out
        except FileNotFoundError:
            return None
        except (OSError, ValueError, KeyError, TypeError, OverflowError, RecursionError) as exc:
            raise ValueError("默认路线损坏、旧格式或车辆/路网不匹配，请核对后重设") from exc

    @contextmanager
    def prepare_default(self, vehicle_id, name, plan, *, profile=None):
        """Stage outside the STOP lock. Only the winning load publishes its snapshot."""
        entry = dict(format=1, vehicle_id=vehicle_id, network_id=self.graph.id,
                     name=name, nodes=plan["nodes"], edits=plan["edits"])
        if isinstance(profile, dict):
            for k in ("cruise_speed", "turn_speed", "stop_m"):
                if finite(profile.get(k)):
                    entry[k] = round(float(profile[k]), 4)
            if type(profile.get("traffic_lights")) is bool:
                entry["traffic_lights"] = profile["traffic_lights"]
            if isinstance(profile.get("checkpoint_stops"), dict):
                entry["checkpoint_stops"] = profile["checkpoint_stops"]
        temp = None
        try:
            self.default_path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.default_path.parent,
                                             delete=False) as stream:
                temp = Path(stream.name)
                json.dump(entry, stream, ensure_ascii=False, allow_nan=False)
            yield temp
        except OSError as exc:
            raise ValueError("车端开机默认路线保存失败") from exc
        finally:
            if temp is not None:
                temp.unlink(missing_ok=True)

    def clear_default(self):
        try:
            self.default_path.unlink(missing_ok=True)
        except OSError as exc:
            raise ValueError("清除车端开机默认路线失败") from exc

    def read(self):
        if not self.path.exists():
            return []
        try:
            entries = json.loads(self.path.read_text(encoding="utf-8"))
            if not isinstance(entries, list):
                raise ValueError
            results = []
            for e in entries:
                plan = self.graph.plan(e["nodes"], edits=e.get("edits"))
                item = dict(name=route_name(e["name"]), nodes=plan["nodes"], edits=plan["edits"])
                for k in ("cruise_speed", "turn_speed"):
                    if finite(e.get(k)):
                        item[k] = float(e[k])
                results.append(item)
            return results
        except (OSError, ValueError, KeyError, TypeError, AttributeError, OverflowError, RecursionError) as exc:
            raise ValueError("车端已保存路线无法读取，请检查路线文件") from exc

    def save(self, name, nodes, edits=None, *, cruise_speed=None, turn_speed=None):
        with self.lock:
            entry = dict(name=route_name(name), nodes=nodes, edits=edits or {})
            if finite(cruise_speed):
                entry["cruise_speed"] = round(float(cruise_speed), 4)
            if finite(turn_speed):
                entry["turn_speed"] = round(float(turn_speed), 4)
            entries = [entry] + [r for r in self.read() if r["name"] != name]
            # Bound the library separately from the active route's coordinates.
            if len(json.dumps(entries)) > 24000:
                raise ValueError("车端路线库已满，请用已有名称更新")
            try:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                temp = self.path.with_suffix(".tmp")
                temp.write_text(json.dumps(entries, ensure_ascii=False), encoding="utf-8")
                temp.replace(self.path)
            except OSError as exc:
                raise ValueError("车端路线保存失败") from exc
            return entries
