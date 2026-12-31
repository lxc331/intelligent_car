"""Pure-Python route loader, Ackermann Pure Pursuit controller, voltage & LiDAR guards.

Shared by the workstation and both Jetsons.
No ROS dependency so offline unit tests and closed-loop simulation can verify everything.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any

ROUTE_IDS = (1, 123, 271, 250)
LOOP_IDS = (1, 123, 271, 250, 257, 278, 296, 295, 213, 293, 94, 1)  # cycles.json case 2
NODE1_INITIAL_POSE = (-0.4966, -0.4901, -2.3577)  # x, y, yaw_rad (facing 1 -> 123)
# Start node -> (next node, AMCL map pose). Independent of driver/board selection.
START_POSES = {1: (123, NODE1_INITIAL_POSE), 278: (296, (-0.0192, -1.8475, 0.8021))}
NETWORKS = {"current": "dc2be242", "previous": "10dee651", "legacy": "88e73312"}
MANUAL_LIMIT = 0.15
CRUISE_DEFAULT = 0.10
MANUAL_TRIALS = (0.18, 0.20, 0.25)
CRUISE_TRIALS = (0.12, 0.15, 0.20, 0.25, 0.28, 0.30)
GAMEPAD_LIMIT = 0.15
GAMEPAD_REVERSE_LIMIT = 0.08
CRUISE_MAX_MPS = 0.30
TURN_MAX_MPS = 0.16
# Trial assumptions pending measured stops above 0.10 m/s. Include scan/control lag.
REACTION_S = 0.20
BRAKE_MPS2 = 0.28
ACCEL_MPS2 = 0.22
SOFT_DECEL_MPS2 = 0.60
BEND_LEAD_M = 0.14


def braking_distance(speed):
    return speed * REACTION_S + speed**2 / (2 * BRAKE_MPS2)


def approach_speed(distance, target=0.):
    """Bound v so v * delay + (v² - target²) / (2 * decel) fits."""
    loss = REACTION_S * BRAKE_MPS2
    return max(target, math.sqrt(loss**2 + target**2 + 2 * BRAKE_MPS2 * max(0., distance)) - loss)


def network_file(root: Path, version="current") -> Path:
    return root / "maps" / NETWORKS[version] / "road_network.yaml"


def network_id(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


def finite(value: Any) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def validate_cruise_profile(speed, turn, *, default, turn_default, trial=None):
    """Validate straight and cornering cruise speed targets within safe Ackermann bounds."""
    max_straight = max(CRUISE_DEFAULT, CRUISE_MAX_MPS)
    if (not finite(default) or not 0 < default <= CRUISE_DEFAULT or not finite(speed)
            or not (min(.05, default) <= speed <= max_straight)):
        raise ValueError("cruise_trial_locked")
    max_turn = min(speed, max(turn_default if finite(turn_default) else .08, TURN_MAX_MPS))
    if (not finite(turn_default) or not 0 < turn_default <= TURN_MAX_MPS or not finite(turn)
            or not min(.05, turn_default) <= turn <= max_turn + 1e-9):
        raise ValueError("turn_speed_locked")


def validate_gamepad_press(data, reverse_enabled=False):
    speed, steer = data.get("speed"), data.get("steer")
    reverse = data.get("keys") == ["reverse"]
    max_v = GAMEPAD_REVERSE_LIMIT if reverse else GAMEPAD_LIMIT
    if (not data.get("stop_id") or type(data.get("sequence")) is not int
            or not finite(data.get("control_time"))
            or any(type(data[k]) is not bool for k in ("manual_signals", "early_stop") if k in data)
            or type(data.get("radar_guard", True)) is not bool
            or data.get("deadman") is not True or not finite(steer) or abs(steer) > 1
            or not finite(speed) or not 0 < speed <= max_v
            or data.get("keys") not in (["gamepad"], ["reverse"])):
        raise ValueError("invalid_gamepad")
    if reverse and not reverse_enabled:
        raise ValueError("invalid_reverse")


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def load_voltage_limits(config_path: Path, vehicle: str = "wheeltec-02",
                        scenario: str = "sandbox-trial") -> dict[str, float]:
    raw = json.loads(config_path.read_text(encoding="utf-8"))
    limits = raw[vehicle][scenario]
    required = {"emergency_below_v", "charge_stop_at_or_below_v", "reminder_at_or_below_v"}
    if (not isinstance(limits, dict) or set(limits) != required
            or not all(finite(v) for v in limits.values())
            or not 0 < limits["emergency_below_v"] <= limits["charge_stop_at_or_below_v"]
            <= limits["reminder_at_or_below_v"]):
        raise ValueError(f"Invalid voltage limits for {vehicle}/{scenario}")
    return {k: float(v) for k, v in limits.items()}


def evaluate_voltage(voltage_v: Any, limits: dict[str, float]) -> str:
    """Return one of: invalid, emergency, charge_stop, reminder, ok."""
    if not finite(voltage_v):
        return "invalid"
    v = float(voltage_v)
    if v < limits["emergency_below_v"]:
        return "emergency"
    if v <= limits["charge_stop_at_or_below_v"]:
        return "charge_stop"
    if v <= limits["reminder_at_or_below_v"]:
        return "reminder"
    return "ok"


def voltage_allows_motion(voltage_v: Any, limits: dict[str, float]) -> bool:
    return evaluate_voltage(voltage_v, limits) in ("ok", "reminder")


def parse_c30d_frames(buf: bytes) -> list[dict[str, Any]]:
    """Decode 24-byte C30D telemetry frames (0x7B ... BCC 0x7D) from raw serial bytes."""
    frames: list[dict[str, Any]] = []
    n = len(buf)
    i = 0
    while i + 24 <= n:
        if buf[i] != 0x7B:
            i += 1
            continue
        if buf[i + 23] != 0x7D:
            i += 1
            continue
        bcc = 0
        for b in buf[i : i + 22]:
            bcc ^= b
        if bcc != buf[i + 22]:
            i += 1
            continue
        mv = (buf[i + 20] << 8) | buf[i + 21]
        # Signed 16-bit velocity X in mm/s
        raw_vx = (buf[i + 2] << 8) | buf[i + 3]
        if raw_vx >= 0x8000:
            raw_vx -= 0x10000
        frames.append({
            "flag_stop": buf[i + 1],
            "vx_mps": round(raw_vx / 1000.0, 4),
            "voltage_mv": mv,
            "voltage_v": round(mv / 1000.0, 3),
        })
        i += 24
    return frames


def load_route_waypoints(road_network_yaml: Path,
                         route_ids: tuple[int, ...] = ROUTE_IDS) -> dict[int, dict[str, Any]]:
    """Read the pinned waypoint exports on both the stdlib console and Jetson."""
    text = road_network_yaml.read_text(encoding="utf-8")
    try:
        import yaml
    except ImportError:
        # The pinned exports use JSON scalars and two per-edge dictionaries.
        lines = text.splitlines()
        if lines.pop(0) != "waypoints:":
            raise ValueError("Unsupported waypoint format")
        items = []
        section = None
        for line in lines:
            key, value = line.strip().split(":", 1)
            if not key.isdecimal():
                section = None
            if key == "- id":
                items.append({"id": int(value)})
            elif key == "name":
                items[-1][key] = value.strip()
            elif key in ("pose", "to", "traffic_light"):
                items[-1][key] = json.loads(value)
            elif key in ("curve_to", "turn_to"):
                section = key
                items[-1][key] = {}
            elif key.isdecimal() and section:
                items[-1][section][int(key)] = value.strip() if section == "turn_to" else json.loads(value)
            else:
                raise ValueError(f"Unknown waypoint field: {key}")
    else:
        items = yaml.safe_load(text)["waypoints"]
    nodes = {int(item["id"]): item for item in items}
    if len(nodes) != len(items):
        raise ValueError("Duplicate waypoints")
    check_edges(nodes, route_ids)
    return nodes


def check_edges(nodes, route_ids):
    for idx, nid in enumerate(route_ids):
        if nid not in nodes:
            raise ValueError(f"路网无节点 {nid}")
        if idx + 1 < len(route_ids):
            nxt = route_ids[idx + 1]
            if nxt not in [int(x) for x in nodes[nid].get("to", [])]:
                raise ValueError(f"路网无有向边 {nid} → {nxt}")


def build_dense_route(road_network_yaml: Path,
                      route_ids: tuple[int, ...] = ROUTE_IDS,
                      step_m: float = 0.02) -> list[tuple[float, float, float]]:
    """Return dense [(x, y, yaw), ...] along route_ids using quadratic Bezier when curve_to exists."""
    return dense_path(load_route_waypoints(road_network_yaml, ()), route_ids, step_m)


def dense_path(nodes, route_ids, step_m=0.02):
    """Generate identical samples from an already loaded graph, including on the PC."""
    check_edges(nodes, route_ids)
    raw_xy: list[tuple[float, float]] = []
    for i in range(len(route_ids) - 1):
        u_id, v_id = route_ids[i], route_ids[i + 1]
        u, v = nodes[u_id], nodes[v_id]
        p0, p2 = u["pose"], v["pose"]
        ctrl_map = u.get("curve_to") or {}
        ctrl = ctrl_map.get(v_id) or ctrl_map.get(str(v_id))
        if ctrl:
            approx = (math.hypot(ctrl[0] - p0[0], ctrl[1] - p0[1])
                      + math.hypot(p2[0] - ctrl[0], p2[1] - ctrl[1]))
            count = max(10, int(math.ceil(approx / step_m)))
            for k in range(count):
                t = k / count
                omt = 1.0 - t
                x = omt * omt * p0[0] + 2.0 * omt * t * ctrl[0] + t * t * p2[0]
                y = omt * omt * p0[1] + 2.0 * omt * t * ctrl[1] + t * t * p2[1]
                raw_xy.append((x, y))
        else:
            dist = math.hypot(p2[0] - p0[0], p2[1] - p0[1])
            count = max(2, int(math.ceil(dist / step_m)))
            for k in range(count):
                t = k / count
                raw_xy.append((p0[0] + t * (p2[0] - p0[0]), p0[1] + t * (p2[1] - p0[1])))
    end_pose = nodes[route_ids[-1]]["pose"]
    raw_xy.append((float(end_pose[0]), float(end_pose[1])))

    pts: list[tuple[float, float, float]] = []
    for i, (x, y) in enumerate(raw_xy):
        if i + 1 < len(raw_xy):
            dx = raw_xy[i + 1][0] - x
            dy = raw_xy[i + 1][1] - y
            yaw = math.atan2(dy, dx)
        else:
            yaw = pts[-1][2] if pts else 0.0
        pts.append((x, y, yaw))
    return pts


def parse_p5_pgm(raw: bytes) -> tuple[int, int, bytes]:
    idx = 0
    n = len(raw)
    tokens: list[bytes] = []
    while len(tokens) < 4:
        while idx < n:
            b = raw[idx]
            if b in b" \t\r\n":
                idx += 1
            elif b == ord("#"):
                nl = raw.find(b"\n", idx)
                idx = n if nl == -1 else nl + 1
            else:
                break
        start = idx
        while idx < n and raw[idx] not in b" \t\r\n#":
            idx += 1
        tokens.append(raw[start:idx])
    if tokens[0] != b"P5":
        raise ValueError("Unsupported PGM format")
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval != 255:
        raise ValueError("Unsupported PGM maxval")
    idx += 1
    pix = raw[idx : idx + w * h]
    if len(pix) != w * h:
        raise ValueError("Truncated PGM")
    return w, h, pix


def score_scan_on_map(
    map_pgm: Path,
    origin: tuple[float, float],
    resolution: float,
    robot_pose: tuple[float, float, float],
    ranges: list[float],
    angle_min: float,
    angle_increment: float,
    range_min: float = 0.12,
    range_max: float = 8.0,
    laser_dx: float = 0.05134,
    hit_radius_cells: int = 2,
) -> dict[str, Any]:
    """Compute fraction of valid LaserScan endpoints landing near occupied map cells."""
    w, h, pix = parse_p5_pgm(map_pgm.read_bytes())
    rx, ry, ryaw = robot_pose
    lx = rx + laser_dx * math.cos(ryaw)
    ly = ry + laser_dx * math.sin(ryaw)
    ox, oy = origin
    valid = 0
    hits = 0
    for i, r in enumerate(ranges):
        if not finite(r) or r < range_min or r > range_max:
            continue
        valid += 1
        ang = ryaw + angle_min + i * angle_increment
        wx = lx + r * math.cos(ang)
        wy = ly + r * math.sin(ang)
        px = int(round((wx - ox) / resolution))
        py = int(round(h - (wy - oy) / resolution))
        matched = False
        for dy in range(-hit_radius_cells, hit_radius_cells + 1):
            yy = py + dy
            if 0 <= yy < h:
                row = yy * w
                for dx in range(-hit_radius_cells, hit_radius_cells + 1):
                    xx = px + dx
                    if 0 <= xx < w and pix[row + xx] < 100:
                        matched = True
                        break
            if matched:
                break
        if matched:
            hits += 1
    ratio = (hits / valid) if valid else 0.0
    return {"valid_beams": valid, "hit_beams": hits, "hit_ratio": round(ratio, 3)}


def min_front_range(
    ranges: list[float],
    angle_min: float,
    angle_increment: float,
    half_angle_deg: float = 18.0,
    min_valid_m: float = 0.08,
    max_valid_m: float = 6.0,
) -> float | None:
    half_rad = math.radians(half_angle_deg)
    best: float | None = None
    for i, r in enumerate(ranges):
        if not finite(r) or r < min_valid_m or r > max_valid_m:
            continue
        ang = wrap_angle(angle_min + i * angle_increment)
        if abs(ang) <= half_rad:
            if best is None or r < best:
                best = float(r)
    return best


def min_rear_range(scan) -> float | None:
    """Require returns across the rear of the car, including both corners."""
    step = scan.angle_increment
    if (scan.header.frame_id.lstrip("/") != "laser" or not finite(step) or not 0 < abs(step) <= math.radians(5)
            or not finite(scan.angle_min) or not finite(scan.range_min) or not finite(scan.range_max)
            or not 0 < scan.range_min < 0.30 < scan.range_max):
        return None
    counts = [0] * 6
    best = math.inf
    for i, r in enumerate(scan.ranges):
        angle = math.degrees(wrap_angle(scan.angle_min + i * step - math.pi))
        if -30 <= angle < 30:
            if r is not None and r < scan.range_min:
                return None
            if not finite(r) or r > min(scan.range_max, 6.0):
                continue
            counts[math.floor(angle / 10) + 3] += 1
            best = min(best, r)
    # At least half of the expected beams in each ten-degree sector.
    required = max(1, math.ceil(math.radians(5) / abs(step)))
    return best if min(counts) >= required else None


class AckermannPurePursuit:
    """Forward-only Ackermann Pure Pursuit tracker for closed loops and open roads."""

    def __init__(
        self,
        path: list[tuple[float, float, float]],
        *,
        lookahead_m: float = 0.24,
        v_cruise_mps: float = CRUISE_DEFAULT,
        v_turn_mps: float = 0.08,
        v_approach_mps: float = 0.07,
        min_turning_r_m: float = 0.30,
        max_wz_rps: float = 0.55,
        goal_tol_m: float = 0.07,
        goal_pass_lat_m: float = 0.14,
        off_track_max_m: float = 0.22,
        closed: bool = False,
        early_turn_xy: tuple[float, float] | None = None,
        turn_wz_scale: float = 1.0,
    ) -> None:
        if len(path) < 2:
            raise ValueError("Path needs at least 2 points")
        if closed and path[0][:2] != path[-1][:2]:
            raise ValueError("Closed path must return to its first waypoint")
        self.closed = closed
        self.laps = 0
        self._lap_progress = 0
        self.path = path[:-1] if closed else path
        self.early_turn_idx = None
        if early_turn_xy is not None:
            self.early_turn_idx = min(range(len(self.path)), key=lambda i: math.dist(self.path[i][:2], early_turn_xy))
        self.lookahead_m = lookahead_m
        self.v_cruise_mps = v_cruise_mps
        self.v_turn_mps = v_turn_mps
        self.v_approach_mps = v_approach_mps
        self.min_turning_r_m = min_turning_r_m
        self.max_wz_rps = max_wz_rps
        self.turn_wz_scale = float(turn_wz_scale)
        self.goal_tol_m = goal_tol_m
        self.goal_pass_lat_m = goal_pass_lat_m
        self.off_track_max_m = off_track_max_m
        self.nearest_idx = 0
        self._last_speed = 0.0
        self.trial_slow_indices = set()
        self.trial_stop_indices = set()
        self._arc = [0.]
        for a, b in zip(path, path[1:]):
            self._arc.append(self._arc[-1] + math.dist(a[:2], b[:2]))
        self.set_speeds(v_cruise_mps, v_turn_mps)
        self.bend_targets = None
        self.bend_anchors = []
        self.bend_entry = None

    def set_speeds(self, cruise_mps: float, turn_mps: float) -> None:
        """Update straight and cornering target speeds and recompute per-sample road limits."""
        self.v_cruise_mps = float(cruise_mps)
        self.v_turn_mps = min(float(turn_mps), self.v_cruise_mps)
        mid_mps = min(self.v_cruise_mps, max(CRUISE_DEFAULT, self.v_turn_mps + 0.35 * (self.v_cruise_mps - self.v_turn_mps)))
        n = len(self.path)
        self._road_speed = [math.inf] * n
        total_arc = self._arc[-1]
        if n < 2 or total_arc <= 1e-6:
            return
        half_win = min(4, max(1, (n - 1) // 2))
        for i in range(n):
            if self.closed:
                ia = (i - half_win) % n
                ib = (i + half_win) % n
                ds = (self._arc[ib] - self._arc[ia]) % total_arc
            else:
                ia = max(0, i - half_win)
                ib = min(n - 1, i + half_win)
                if ib <= ia:
                    continue
                ds = self._arc[ib] - self._arc[ia]
            k = abs(wrap_angle(self.path[ib][2] - self.path[ia][2])) / max(1e-6, ds)
            if k > 1.6:
                self._road_speed[i] = self.v_turn_mps
            elif k > 0.9:
                self._road_speed[i] = mid_mps

    def enable_bends(self, nodes, route_ids, sections, *, vehicle_id):
        """Match directed junctions, including across the join of a rotated loop."""
        ids = tuple(route_ids)
        sequence = ids[:-1] * 2 if self.closed else ids
        targets = [p[:2] for p in self.path]
        for section in sections:
            via = tuple(section["via"])
            if len(via) > len(ids) or not any(sequence[i:i+len(via)] == via for i in range(len(ids)-1)):
                continue
            anchor, normal = section["anchor"], section["normal"]
            center, half = section["center_m"], section["half_span_m"]
            offset = section.get("vehicle_left_m", {}).get(vehicle_id, section["left_m"])
            if (anchor not in via[1:-1] or normal not in ("local", "outgoing", "bisector")
                    or not all(finite(v) for v in (center, half, offset)) or half <= 0 or abs(offset) > 0.04):
                raise ValueError("旧车弯道参数无效")
            idx = min(range(len(self.path)), key=lambda j: math.dist(self.path[j][:2], nodes[anchor]["pose"]))
            self.bend_anchors.append(anchor)
            if section.get("preview"):
                if vehicle_id == "wheeltec-02":
                    self.early_turn_idx = idx
                else:
                    self.bend_entry = idx
            heading = self.path[idx][2]
            if normal == "bisector":
                incoming = self.path[idx-1][2]
                heading = incoming + wrap_angle(heading - incoming) / 2
            # Move pursuit targets only. Laps, stop lines and reported errors
            # continue to use the map's original centreline and arc lengths.
            for j, (x, y) in enumerate(targets):
                distance = self._arc[j] - self._arc[idx] - center
                if self.closed:
                    distance = math.remainder(distance, self._arc[-1])
                if abs(distance) < half:
                    shift = offset * 0.5 * (1 + math.cos(math.pi * distance / half))
                    angle = self.path[j][2] if normal == "local" else heading
                    targets[j] = x - shift * math.sin(angle), y + shift * math.cos(angle)
        if self.bend_anchors:
            self.bend_targets = targets

    def rejoin(self, x: float, y: float) -> None:
        self.nearest_idx = min(range(len(self.path)), key=lambda i: math.dist(self.path[i][:2], (x, y)))
        self._lap_progress = 0
        self.reset_speed()

    def reset_speed(self) -> None:
        self._last_speed = 0.0

    def lateral_error(self, x, y):
        """Distance to the closer adjacent segment, positive left of travel."""
        candidates = []
        n = len(self.path)
        for i in (self.nearest_idx - 1, self.nearest_idx):
            if not self.closed and not 0 <= i < n - 1:
                continue
            ax, ay, _ = self.path[i]
            bx, by, _ = self.path[(i + 1) % n]
            dx, dy = bx - ax, by - ay
            length = math.hypot(dx, dy)
            if length < 1e-8:
                continue
            t = min(1., max(0., ((x-ax)*dx + (y-ay)*dy) / length**2))
            distance = math.hypot(x-ax-t*dx, y-ay-t*dy)
            lateral = ((y-ay)*dx - (x-ax)*dy) / length
            candidates.append((distance, lateral))
        return min(candidates)[1] if candidates else None

    def _straight_trial_speed(self, curvature, lateral, dt_s, front_space):
        # Restore extra speed gradually as both steering and lateral error settle.
        base_mps = min(self.v_cruise_mps, max(CRUISE_DEFAULT, self.v_turn_mps))
        fraction = min(1., max(0., (1.80 - abs(curvature)) / 1.00),
                       max(0., (0.10 - abs(lateral)) / 0.055))
        soft_limit = base_mps + fraction * max(0., self.v_cruise_mps - base_mps)
        hard_limit = self.v_cruise_mps
        if front_space is not None:
            hard_limit = min(hard_limit, max(CRUISE_DEFAULT, approach_speed(front_space)))
        start = self.nearest_idx
        n = len(self.path)
        # Reserve one path sample for projection uncertainty. Do not compound
        # braking ratios across overlapping bends, lights and lap boundaries.
        margin = 0.02
        horizon = braking_distance(min(soft_limit, hard_limit)) + margin + BEND_LEAD_M
        for index in range(start, start + n if self.closed else n):
            j = index % n
            distance = self._arc[j] - self._arc[start] + (self._arc[-1] if j < start else 0.)
            if distance > horizon:
                break
            target = self._road_speed[j]
            if j in self.trial_slow_indices:
                target = min(target, CRUISE_DEFAULT)
            if j in self.trial_stop_indices or (not self.closed and j == n-1):
                # Be able to brake to zero at the gate. The original signal/lap
                # logic owns the actual stop, including red-to-green recovery.
                hard_limit = min(hard_limit, max(self.v_approach_mps, approach_speed(distance - margin)))
            if target < soft_limit:
                soft_limit = min(soft_limit, approach_speed(distance - margin - BEND_LEAD_M, target))
        dt = min(0.1, max(0., dt_s))
        ramp_up = self._last_speed + ACCEL_MPS2 * dt
        ramp_down = self._last_speed - SOFT_DECEL_MPS2 * dt
        soft_speed = max(soft_limit, ramp_down) if self._last_speed > soft_limit else soft_limit
        return min(hard_limit, soft_speed, max(self.v_approach_mps, ramp_up))

    def step(self, x: float, y: float, yaw: float, *, preview=False, dt_s=0.05,
             front_space=None) -> dict[str, Any]:
        gx, gy, gyaw = self.path[-1]
        dist_goal = math.hypot(gx - x, gy - y)
        along_goal = (x - gx) * math.cos(gyaw) + (y - gy) * math.sin(gyaw)

        # Monotonic nearest point search along the route
        lo = self.nearest_idx
        n = len(self.path)
        hi = lo + min(n, 25) if self.closed else min(n, lo + 25)
        self.nearest_idx = min(
            (i % n for i in range(lo, hi)),
            key=lambda i: math.hypot(self.path[i][0] - x, self.path[i][1] - y),
        )
        # Count a full circuit from the actual join point. AMCL may place a
        # stationary car just before index zero, or the car may join mid-loop.
        if self.closed and not preview:
            self._lap_progress += (self.nearest_idx - lo) % n
            if self._lap_progress >= n:
                self.laps += 1
                self._lap_progress -= n
        nx, ny, nyaw = self.path[self.nearest_idx]
        cte = math.hypot(nx - x, ny - y)

        if not self.closed and (dist_goal <= self.goal_tol_m or (
            self.nearest_idx >= len(self.path) - 10
            and along_goal >= -0.02
            and dist_goal <= self.goal_pass_lat_m
        )):
            return {
                "status": "GOAL_REACHED",
                "vx": 0.0,
                "wz": 0.0,
                "dist_goal_m": round(dist_goal, 4),
                "cte_m": round(cte, 4),
                "nearest_idx": self.nearest_idx,
            }

        if cte > self.off_track_max_m:
            return {
                "status": "OFF_TRACK_STOP",
                "vx": 0.0,
                "wz": 0.0,
                "dist_goal_m": round(dist_goal, 4),
                "cte_m": round(cte, 4),
                "nearest_idx": self.nearest_idx,
            }

        # On the first straight, see the curve earlier. Taper back to the
        # normal target at the bend, where steering is already near its limit.
        lookahead = self.lookahead_m
        v_ref = self._last_speed if self._last_speed > 0 else self.v_cruise_mps
        bend_near = False
        if v_ref > 0.15:
            turn_thresh = self.v_turn_mps + 0.02
            for index in range(self.nearest_idx, self.nearest_idx + n if self.closed else n):
                j = index % n
                arc_dist = self._arc[j] - self._arc[self.nearest_idx] + (self._arc[-1] if j < self.nearest_idx else 0.)
                if arc_dist > 0.55:
                    break
                if self._road_speed[j] <= turn_thresh:
                    bend_near = True
                    break
        if v_ref > 0.15 and not bend_near:
            speed_la = self.lookahead_m + min(0.07, (v_ref - 0.15) * (0.07 / 0.15))
        else:
            speed_la = self.lookahead_m
        entry = self.early_turn_idx if self.early_turn_idx is not None else self.bend_entry
        if entry is not None:
            remaining = self._arc[entry] - self._arc[self.nearest_idx]
            if self.closed:
                remaining %= self._arc[-1]
            if self.early_turn_idx is not None:
                if 0 < remaining <= lookahead + 0.08:
                    lookahead += min(0.08, remaining / 2)
            else:
                # ~0.3 s steering lag. Fade the extra preview out before full lock.
                lead = min(0.03, self._last_speed * 0.30)
                if 0 < remaining <= lookahead + lead:
                    lookahead += lead * min(1., remaining / 0.12)
        lookahead = max(lookahead, speed_la)

        # Pick lookahead target ahead of nearest_idx
        tx, ty = gx, gy
        end = self.nearest_idx + n if self.closed else n
        for i in range(self.nearest_idx, end):
            j = i % n
            if math.hypot(self.path[j][0] - x, self.path[j][1] - y) >= lookahead:
                tx, ty = self.path[j][0], self.path[j][1]
                if self.bend_targets:
                    tx, ty = self.bend_targets[j]
                break

        dx, dy = tx - x, ty - y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        dist_t = math.hypot(local_x, local_y)

        # Refuse sharp reverse-pointing target (>105 deg off heading) for Ackermann safety
        heading_err = math.atan2(local_y, local_x)
        if abs(heading_err) > math.radians(105.0):
            return {
                "status": "HEADING_ERROR_STOP",
                "vx": 0.0,
                "wz": 0.0,
                "dist_goal_m": round(dist_goal, 4),
                "cte_m": round(cte, 4),
                "heading_err_deg": round(math.degrees(heading_err), 1),
                "nearest_idx": self.nearest_idx,
            }

        curvature = (2.0 * local_y / (dist_t * dist_t)) if dist_t > 1e-4 else 0.0
        max_curv = 1.0 / max(0.22, self.min_turning_r_m * 0.80)
        curvature = max(-max_curv, min(max_curv, curvature))

        vx = self.v_cruise_mps
        if not self.closed and dist_goal <= 0.20:
            vx = min(vx, self.v_approach_mps)
        if abs(curvature) > 2.0:
            vx = min(vx, self.v_turn_mps)
        if self.v_cruise_mps > CRUISE_DEFAULT:
            lateral = self.lateral_error(x, y)
            vx = min(vx, self._straight_trial_speed(curvature, cte if lateral is None else lateral,
                                                    dt_s, front_space))
        if not preview:
            self._last_speed = vx
        wz = vx * curvature
        if self.turn_wz_scale != 1.0 and abs(curvature) > 0.6:
            t = min(1.0, (abs(curvature) - 0.6) / 0.8)
            wz *= 1.0 + t * (self.turn_wz_scale - 1.0)
        wz = max(-self.max_wz_rps, min(self.max_wz_rps, wz))

        return {
            "status": "TRACKING",
            "vx": round(vx, 4),
            "wz": round(wz, 4),
            "dist_goal_m": round(dist_goal, 4),
            "cte_m": round(cte, 4),
            "nearest_idx": self.nearest_idx,
            "target_xy": [round(tx, 4), round(ty, 4)],
        }
