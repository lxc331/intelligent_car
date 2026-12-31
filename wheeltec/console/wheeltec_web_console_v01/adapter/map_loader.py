"""Pure-Python sandtable PGM->PNG encoder and audited road-network loader.

Zero third-party dependencies (does NOT require Pillow or PyYAML), so it runs
identically on Ubuntu Linux and Windows 10/11 standard Python 3.10+.
Verifies SHA-256 digests against the pinned map manifest before loading.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import struct
import sys
from typing import Any
import zlib

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parents[2]

TRIAL_DIR = PROJECT_ROOT / "robot/wheeltec_sandbox_trial_20261223"
if str(TRIAL_DIR) not in sys.path:
    sys.path.insert(0, str(TRIAL_DIR))
from road_planner import PRESETS, RoadNetwork
from route_controller import NETWORKS, START_POSES, network_file

MAP_DIR = PROJECT_ROOT / "maps/sandbox_track_20261102_9610ae51"
NETWORK_JSON = PROJECT_ROOT / "maps/strategy_20261212/network.json"
CYCLES_JSON = PROJECT_ROOT / "maps/strategy_20261212/cycles.json"


def _parse_p5_pgm(raw: bytes) -> tuple[int, int, bytes]:
    """Parse binary grayscale P5 PGM without Pillow."""
    idx = 0
    n = len(raw)
    tokens: list[bytes] = []

    def skip_ws_and_comments(pos: int) -> int:
        while pos < n:
            b = raw[pos]
            if b in b" \t\r\n":
                pos += 1
            elif b == ord("#"):
                nl = raw.find(b"\n", pos)
                pos = n if nl == -1 else nl + 1
            else:
                break
        return pos

    while len(tokens) < 4:
        idx = skip_ws_and_comments(idx)
        start = idx
        while idx < n and raw[idx] not in b" \t\r\n#":
            idx += 1
        if idx == start:
            raise ValueError("Invalid PGM header")
        tokens.append(raw[start:idx])

    if tokens[0] != b"P5":
        raise ValueError(f"Unsupported PGM magic: {tokens[0]!r}")
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval != 255 or width <= 0 or height <= 0:
        raise ValueError("Unsupported PGM dimensions or maxval")
    # Single whitespace delimiter separates maxval from raster bytes
    idx += 1
    pixels = raw[idx : idx + width * height]
    if len(pixels) != width * height:
        raise ValueError("Truncated PGM pixel payload")
    return width, height, pixels


def _encode_rgba_png(width: int, height: int, rgba_rows: list[bytes]) -> bytes:
    """Minimal RFC-2083 RGBA PNG encoder using Python stdlib zlib & struct."""
    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    raw_scanlines = b"".join(b"\x00" + row for row in rgba_rows)
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)  # 8-bit RGBA
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", ihdr)
        + chunk(b"IDAT", zlib.compress(raw_scanlines, level=6))
        + chunk(b"IEND", b"")
    )


def _render_tinted_png(pgm_path: Path, mode: str) -> bytes:
    width, height, pixels = _parse_p5_pgm(pgm_path.read_bytes())
    rows: list[bytes] = []
    for y in range(height):
        offset = y * width
        row_buf = bytearray(width * 4)
        for x in range(width):
            v = pixels[offset + x]
            if mode == "keepout":
                if v < 80:
                    r, g, b, a = 224, 68, 86, 155  # translucent coral-red forbidden zone
                else:
                    r, g, b, a = 18, 42, 62, 48
            elif mode == "roads":
                if v > 210:
                    r, g, b, a = 32, 92, 134, 185  # drivable corridor highlight
                elif v < 60:
                    r, g, b, a = 10, 16, 26, 210
                else:
                    r, g, b, a = 15, 25, 40, 160
            else:
                # Standard SLAM occupancy grid (Foxglove / RViz dark theme)
                if v < 60:
                    r, g, b, a = 110, 218, 255, 245  # sharp cyan obstacles/walls
                elif v > 230:
                    r, g, b, a = 24, 38, 58, 255     # navigable free floor
                else:
                    r, g, b, a = 12, 18, 28, 255     # unknown exterior
            p = x * 4
            row_buf[p] = r
            row_buf[p + 1] = g
            row_buf[p + 2] = b
            row_buf[p + 3] = a
        rows.append(bytes(row_buf))
    return _encode_rgba_png(width, height, rows)


def world_to_pixel(
    x_m: float,
    y_m: float,
    origin_x: float = -5.04,
    origin_y: float = -7.53,
    resolution: float = 0.05,
    height_px: int = 270,
) -> tuple[float, float]:
    """Exact sandtable projection matching audit_map.py (origin bottom-left, image row top-down)."""
    px = (x_m - origin_x) / resolution
    py = height_px - (y_m - origin_y) / resolution
    return (px, py)


def sample_loop_trajectory(
    nodes_by_id: dict[int, dict[str, Any]],
    node_ids: list[int],
    samples_per_edge: int = 12,
) -> list[dict[str, Any]]:
    pts: list[dict[str, Any]] = []
    for idx in range(len(node_ids) - 1):
        u_id, v_id = node_ids[idx], node_ids[idx + 1]
        u = nodes_by_id[u_id]
        v = nodes_by_id[v_id]
        p0, p2 = u["pose"], v["pose"]
        ctrl_map = u.get("curve_to") or {}
        p1 = ctrl_map.get(str(v_id)) or ctrl_map.get(v_id)
        for s in range(samples_per_edge):
            t = s / float(samples_per_edge)
            if p1:
                omt = 1.0 - t
                x = omt * omt * p0[0] + 2.0 * omt * t * p1[0] + t * t * p2[0]
                y = omt * omt * p0[1] + 2.0 * omt * t * p1[1] + t * t * p2[1]
                dx = 2.0 * omt * (p1[0] - p0[0]) + 2.0 * t * (p2[0] - p1[0])
                dy = 2.0 * omt * (p1[1] - p0[1]) + 2.0 * t * (p2[1] - p1[1])
            else:
                x = (1.0 - t) * p0[0] + t * p2[0]
                y = (1.0 - t) * p0[1] + t * p2[1]
                dx = p2[0] - p0[0]
                dy = p2[1] - p0[1]
            yaw = math.atan2(dy, dx)
            px, py = world_to_pixel(x, y)
            pts.append(
                {
                    "edge_index": idx,
                    "from_node": u_id,
                    "to_node": v_id,
                    "x_m": round(x, 4),
                    "y_m": round(y, 4),
                    "yaw_rad": round(yaw, 4),
                    "yaw_deg": round(math.degrees(yaw), 1),
                    "px": round(px, 2),
                    "py": round(py, 2),
                }
            )
    end_node = nodes_by_id[node_ids[-1]]
    last_yaw = pts[-1]["yaw_rad"] if pts else 0.0
    epx, epy = world_to_pixel(end_node["pose"][0], end_node["pose"][1])
    pts.append(
        {
            "edge_index": len(node_ids) - 1,
            "from_node": node_ids[-2],
            "to_node": node_ids[-1],
            "x_m": round(end_node["pose"][0], 4),
            "y_m": round(end_node["pose"][1], 4),
            "yaw_rad": round(last_yaw, 4),
            "yaw_deg": round(math.degrees(last_yaw), 1),
            "px": round(epx, 2),
            "py": round(epy, 2),
        }
    )
    return pts


class SandtableMapStore:
    """Verified sandtable map layers & road-network bundle cached in memory."""

    def __init__(self, network="current") -> None:
        self.version = NETWORKS[network]
        path = network_file(PROJECT_ROOT, network)
        self.network_path = path
        self.graph = RoadNetwork(path, MAP_DIR / "original")
        profile = path.with_name("wheeltec_bends.json")
        self.bends = json.loads(profile.read_text(encoding="utf-8")) if profile.is_file() else {}
        if self.bends.get("network_id") != self.graph.id:
            self.bends = {}
        right_preset = path.with_name("right_loop_preset.json")
        self.right_loop_preset = json.loads(right_preset.read_text(encoding="utf-8")) if right_preset.is_file() else {}
        if self.right_loop_preset.get("network_id") != self.graph.id:
            self.right_loop_preset = {}
        self._bundle, self._png_layers = self._load()

    def _verify_manifest(self) -> dict[str, Any]:
        original = MAP_DIR / "original"
        manifest = json.loads((MAP_DIR / "manifest.json").read_text(encoding="utf-8"))
        for item in manifest["files"]:
            raw = (original / item["name"]).read_bytes()
            if hashlib.sha256(raw).hexdigest() != item["sha256"]:
                raise ValueError(f"Map asset digest mismatch: {item['name']}")
        return manifest

    def _load(self) -> tuple[dict[str, Any], dict[str, bytes]]:
        manifest = self._verify_manifest()
        original = MAP_DIR / "original"
        sandbox_meta = json.loads((original / "sandbox.json").read_text(encoding="utf-8"))
        png_layers = {
            "map": _render_tinted_png(original / "map.pgm", "map"),
            "roads": _render_tinted_png(original / "roads.pgm", "roads"),
            "keepout": _render_tinted_png(original / "keepout.pgm", "keepout"),
        }

        nodes_by_id = self.graph.nodes
        conflicts_set = {key for key, edge in self.graph.edges.items() if not edge["center_clear"]}

        ui_nodes = []
        ui_edges = []
        for n in nodes_by_id.values():
            nid = int(n["id"])
            px, py = world_to_pixel(n["pose"][0], n["pose"][1])
            ui_nodes.append(
                {
                    "id": nid,
                    "x_m": n["pose"][0],
                    "y_m": n["pose"][1],
                    "px": round(px, 2),
                    "py": round(py, 2),
                    "traffic_light": bool(n.get("traffic_light")),
                    "in_blocked_cell": not self.graph._free(*n["pose"]),
                }
            )
            ctrl_map = n.get("curve_to") or {}
            for dst in n.get("to", []):
                dst_id = int(dst)
                dst_node = nodes_by_id[dst_id]
                dpx, dpy = world_to_pixel(dst_node["pose"][0], dst_node["pose"][1])
                ctrl = ctrl_map.get(str(dst_id)) or ctrl_map.get(dst_id)
                cpx, cpy = world_to_pixel(ctrl[0], ctrl[1]) if ctrl else (None, None)
                ui_edges.append(
                    {
                        "u": nid,
                        "v": dst_id,
                        "turn": n.get("turn_to", {}).get(dst_id),
                        "x1": round(px, 2),
                        "y1": round(py, 2),
                        "x2": round(dpx, 2),
                        "y2": round(dpy, 2),
                        "has_ctrl": ctrl is not None,
                        "ctrl_m": ctrl,
                        "cx": round(cpx, 2) if cpx is not None else 0.0,
                        "cy": round(cpy, 2) if cpy is not None else 0.0,
                        "is_conflict": (nid, dst_id) in conflicts_set,
                        **self.graph.edges[nid, dst_id],
                    }
                )

        presets = []
        for name, ids in PRESETS:
            if name == "沙盘右圈" and self.right_loop_preset:
                rp = self.right_loop_preset
                item = dict(name=name, **self.graph.plan(rp["nodes"], edits=rp.get("edits")))
                if rp.get("cruise_speed") is not None:
                    item["cruise_speed"] = rp["cruise_speed"]
                if rp.get("turn_speed") is not None:
                    item["turn_speed"] = rp["turn_speed"]
                presets.append(item)
            else:
                presets.append(dict(name=name, **self.graph.plan(ids)))

        bundle = {
            "presets": presets,
            "refined_edits": (self.right_loop_preset.get("edits") or {}),
            "starts": [{"node": k, "toward": v[0], "yaw": v[1][2]} for k, v in START_POSES.items()],
            "map_meta": {
                "route_editable": bool(self.graph.widths),
                "width_px": 266,
                "height_px": 270,
                "project_id": str(sandbox_meta["id"]),
                "frame_id": str(sandbox_meta.get("frame", "map")),
                "resolution_m": 0.05,
                "origin_x_m": -5.04,
                "origin_y_m": -7.53,
                "origin_yaw_rad": 0.0,
                "extent_xy_m": [-5.04, -7.53, -5.04 + 266 * 0.05, -7.53 + 270 * 0.05],
                "map_version": f"sandbox_track_20261102 (9610ae51 / {self.version})",
                "network_id": self.graph.id,
                "manifest_ref": manifest.get("ref"),
                "network_sha256": self.graph.sha256,
                "localization_verified": False,
            },
            "layer_urls": {
                "map": "/api/v1/map/layer/map.png",
                "roads": "/api/v1/map/layer/roads.png",
                "keepout": "/api/v1/map/layer/keepout.png",
            },
            "nodes": ui_nodes,
            "edges": ui_edges,
            "conflict_edges": [[a, b] for a, b in sorted(conflicts_set)],
        }
        return bundle, png_layers

    @staticmethod
    def replay_loop4():
        # Keep historical nodes such as 141 and 243 out of the planning API.
        net = json.loads(NETWORK_JSON.read_text(encoding="utf-8"))["network"]
        cycles = json.loads(CYCLES_JSON.read_text(encoding="utf-8"))["cycles"]
        nodes = {int(n["id"]): n for n in net["new_nodes"]}
        ids = next(c["nodes"] for c in cycles if c["case"] == 4)
        return dict(nodes=ids, trajectory=sample_loop_trajectory(nodes, ids))

    @property
    def bundle(self) -> dict[str, Any]:
        return self._bundle

    def get_layer_png(self, name: str) -> bytes:
        if name not in self._png_layers:
            raise KeyError(f"Unknown map layer: {name}")
        return self._png_layers[name]
