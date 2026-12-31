"""Route and command arbiter. Only the ROS loop publishes nonzero velocity."""
from __future__ import annotations

from contextlib import nullcontext
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import socket
import threading
import time
import uuid

from road_planner import PRESETS, route_name
from route_controller import (AckermannPurePursuit, evaluate_voltage, finite, load_route_waypoints,
                              GAMEPAD_LIMIT, CRUISE_DEFAULT, START_POSES, braking_distance, validate_gamepad_press,
                              validate_cruise_profile,
                              CRUISE_TRIALS, LOOP_IDS, MANUAL_LIMIT, MANUAL_TRIALS, NETWORKS, network_id, wrap_angle)

# Protocol number (independent of display_number), ROS domain, Jetson serial, default HTTP port.
CARS = {"wheeltec-02": (3, 1, "LOCAL_SN2_HERE", 8791),
        "wheeltec-01": (4, 2, "LOCAL_SN1_HERE", 8792)}
REVERSE_MAX_MPS = 0.04
SHIFT_SETTLE_S = 0.35
PRESS_TIMEOUT_S = 0.55


def manual_velocity(data, radius, max_wz, *, reverse_keyboard=False, reverse_gamepad=False, manual_trial=None):
    if data.get("input_source") == "gamepad":
        if data["command"] != "press":
            raise ValueError("invalid_gamepad")
        validate_gamepad_press(data, reverse_gamepad)
        vx = -data["speed"] if data["keys"] == ["reverse"] else data["speed"]
        limit = min(max_wz, abs(vx) / radius)
        wz = math.copysign(1.0, vx) * data["steer"] * limit
        return vx, max(-limit, min(limit, wz))
    elif data["command"] == "teleop":
        vx, wz = data.get("linear_x"), data.get("angular_z")
        if data.get("deadman") is not True or not finite(vx) or not finite(wz):
            raise ValueError("deadman=true and finite linear_x/angular_z required")
    else:
        keys = data.get("keys")
        if keys is None:
            key = {"forward": "w", "turn_left": "a", "turn_right": "d"}.get(data.get("action"))
            keys = [key]
        if keys == ["reverse"]:
            speed = data.get("speed")
            source = data.get("input_source")
            if (data.get("vehicle_id") not in CARS or not (source == "ui_button" or
                    (source == "keyboard" and reverse_keyboard))
                    or not data.get("stop_id") or type(data.get("sequence")) is not int
                    or not finite(speed) or speed != REVERSE_MAX_MPS):
                raise ValueError("invalid_reverse")
            return -speed, 0.0
        if not isinstance(keys, list) or not keys or any(k not in ("w", "a", "d") for k in keys):
            raise ValueError("仅支持前进、左前、右前或单独按住倒车")
        if "a" in keys and "d" in keys:
            raise ValueError("转向冲突")
        vx = data.get("speed", 0.06)
        wz = (int("a" in keys) - int("d" in keys)) * max_wz
    if not finite(vx) or vx <= 0:
        raise ValueError("前进速度须为正数")
    if vx > MANUAL_LIMIT and not (vx == manual_trial and vx in MANUAL_TRIALS and
            data["command"] == "press" and data.get("keys") == ["w"] and data.get("stop_id")
            and type(data.get("sequence")) is int and wz == 0):
        raise ValueError("manual_trial_locked")
    limit = min(max_wz, vx / radius)
    return vx, max(-limit, min(limit, wz))


class TrafficLights:
    # Uncalibrated distances are projections to map nodes, not bumper-to-crosswalk gaps.
    STOP_CHOICES = (0.02, 0.05, 0.08, 0.10, 0.12, 0.15, 0.20, 0.27)
    STOP_MIN_M = -0.60
    STOP_MAX_M = 0.80
    OBSERVE_MIN_M = 0.20
    OBSERVE_MAX_M = 1.40
    APPROACH_EDGES = ((271, 250), (278, 296), (175, 281))

    def __init__(self, args, path, route_nodes=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except OSError:
            pass
        self.sock.bind((getattr(args, "udp_host", ""), args.udp_port))
        self.sock.setblocking(False)
        self.swap_axes = getattr(args, "swap_signal_axes", False)
        self.swap = not self.swap_axes and getattr(args, "swap_red_green", None) is not False
        self.offset = args.stop_offset_m
        self.stop_choices = sorted({m for m in self.STOP_CHOICES if m <= self.offset} | {self.offset})
        self.colors = {}
        self.received = None
        nodes = load_route_waypoints(args.road_network, ())
        self.approaches = {}
        self.hold = None
        self._last_path = path
        self._last_route_nodes = route_nodes
        init_250 = getattr(args, "stop_250_m", None)
        net_id = network_id(args.road_network)
        entries = self._load_checkpoint_entries(args.road_network, nodes, net_id)
        for item in entries:
            source, wp = int(item["source"]), int(item["waypoint"])
            if source not in nodes or wp not in nodes:
                continue
            x, y = nodes[wp]["pose"]
            sx, sy = nodes[source]["pose"]
            # The sandbox axes are diagonal in map coordinates. Use the lane
            # after the turn, even while the car is still facing across it.
            yaw = math.atan2(y - sy, x - sx)
            axis = item.get("axis") or ("h" if (x - sx) * (y - sy) < 0 else "v")
            if axis not in ("h", "v"):
                axis = "h" if (x - sx) * (y - sy) < 0 else "v"
            if self.swap_axes:
                axis = "v" if axis == "h" else "h"
            raw_stop = item.get("stop_m", self.offset)
            stop_m = float(raw_stop) if finite(raw_stop) else float(self.offset)
            override_250 = wp == 250 and init_250 is not None
            if override_250:
                stop_m = float(init_250)
            stop_m = max(self.STOP_MIN_M, min(self.STOP_MAX_M, stop_m))
            raw_obs = item.get("observe_m", max(0.45, stop_m + 0.18))
            observe_m = float(raw_obs) if finite(raw_obs) else max(0.45, stop_m + 0.18)
            observe_m = max(self.OBSERVE_MIN_M, min(self.OBSERVE_MAX_M, observe_m))
            custom_xy = None if override_250 else item.get("stop_xy")
            if (isinstance(custom_xy, (list, tuple)) and len(custom_xy) == 2
                    and all(finite(v) for v in custom_xy)):
                custom_xy = [round(float(custom_xy[0]), 4), round(float(custom_xy[1]), 4)]
            else:
                custom_xy = None
            self.approaches[wp] = dict(
                key=str(item.get("key") or f"{source}:{wp}"),
                source=source,
                waypoint=wp,
                label=str(item.get("label") or f"路口 {wp}"),
                x=x,
                y=y,
                yaw=yaw,
                axis=axis,
                stop_m=stop_m,
                observe_m=observe_m,
                enabled=bool(item.get("enabled", True)),
                active_on_route=False,
                custom_stop_xy=custom_xy,
                stop_xy=custom_xy or self._projected_xy(x, y, yaw, stop_m),
                stop_yaw=yaw,
            )
        self.set_path(path, route_nodes)

    @staticmethod
    def _projected_xy(x, y, yaw, stop_m):
        return [round(x - math.cos(yaw) * stop_m, 4), round(y - math.sin(yaw) * stop_m, 4)]

    @classmethod
    def _load_checkpoint_entries(cls, road_network_path, nodes, net_id):
        cfg_path = road_network_path.with_name("traffic_checkpoints.json")
        if cfg_path.is_file():
            try:
                cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
                if not cfg.get("network_id") or cfg.get("network_id") == net_id:
                    items = cfg.get("checkpoints")
                    if isinstance(items, list) and items:
                        return items
            except (ValueError, OSError):
                pass
        # Auto-discover all traffic_light: true nodes and their incoming edges.
        incoming = {}
        for u, node in nodes.items():
            for v in node.get("to") or ():
                incoming.setdefault(int(v), []).append(int(u))
        discovered = []
        seen = set()
        for source, wp in cls.APPROACH_EDGES:
            if source in nodes and wp in nodes:
                discovered.append(dict(key=f"{source}:{wp}", source=source, waypoint=wp))
                seen.add(wp)
        for wp, node in sorted(nodes.items()):
            if not node.get("traffic_light") or wp in seen:
                continue
            for source in incoming.get(wp, ()):
                discovered.append(dict(key=f"{source}:{wp}", source=source, waypoint=wp))
                seen.add(wp)
                break
        return discovered

    def set_stop_m(self, stop_m: float):
        val = max(self.STOP_MIN_M, min(self.STOP_MAX_M, float(stop_m)))
        for lane in self.approaches.values():
            lane["stop_m"] = val
            lane["custom_stop_xy"] = None
            lane["stop_xy"] = self._projected_xy(lane["x"], lane["y"], lane["yaw"], val)
        self.hold = None
        if self._last_path:
            self.set_path(self._last_path, self._last_route_nodes)

    def _resolve_lane(self, ref):
        if isinstance(ref, int) and ref in self.approaches:
            return self.approaches[ref]
        text = str(ref).strip()
        if text.isdigit() and int(text) in self.approaches:
            return self.approaches[int(text)]
        for lane in self.approaches.values():
            if lane["key"] == text:
                return lane
        return None

    def set_checkpoint_stops(self, mapping: dict):
        if not isinstance(mapping, dict) or not mapping:
            raise ValueError("invalid_checkpoint_stops")
        updates = []
        for ref, spec in mapping.items():
            lane = self._resolve_lane(ref)
            if lane is None:
                continue
            custom_xy = None
            if isinstance(spec, dict):
                stop_m = spec.get("stop_m", lane["stop_m"])
                enabled = spec.get("enabled", lane["enabled"])
                observe_m = spec.get("observe_m", lane["observe_m"])
                if type(enabled) is not bool:
                    raise ValueError("invalid_checkpoint_stops")
                raw_xy = spec.get("stop_xy")
                if raw_xy is not None:
                    if not (isinstance(raw_xy, (list, tuple)) and len(raw_xy) == 2
                            and all(finite(v) for v in raw_xy)):
                        raise ValueError("invalid_checkpoint_stops")
                    custom_xy = [round(float(raw_xy[0]), 4), round(float(raw_xy[1]), 4)]
            else:
                stop_m = spec
                enabled = lane["enabled"]
                observe_m = lane["observe_m"]
            if not finite(stop_m) or not self.STOP_MIN_M <= float(stop_m) <= self.STOP_MAX_M:
                raise ValueError("invalid_stop_distance")
            if not finite(observe_m) or not self.OBSERVE_MIN_M <= float(observe_m) <= self.OBSERVE_MAX_M:
                raise ValueError("invalid_checkpoint_stops")
            updates.append((lane, round(float(stop_m), 4), round(float(observe_m), 4), enabled, custom_xy))
        if not updates:
            raise ValueError("invalid_checkpoint_stops")
        for lane, stop_m, observe_m, enabled, custom_xy in updates:
            lane["stop_m"] = stop_m
            lane["observe_m"] = observe_m
            lane["enabled"] = enabled
            lane["custom_stop_xy"] = custom_xy
            lane["stop_xy"] = custom_xy or self._projected_xy(lane["x"], lane["y"], lane["yaw"], stop_m)
        # Preserve any active red-light hold so map edits never unexpectedly resume motion.
        if self._last_path:
            self.set_path(self._last_path, self._last_route_nodes)

    def checkpoint_stops_map(self):
        return {
            lane["key"]: {
                "stop_m": lane["stop_m"],
                "observe_m": lane["observe_m"],
                "enabled": lane["enabled"],
                **({"stop_xy": lane["custom_stop_xy"]} if lane.get("custom_stop_xy") else {}),
            }
            for lane in self.approaches.values()
        }

    def has_mapped_edges(self, route_nodes):
        edges = set(zip(route_nodes, route_nodes[1:]))
        return any(lane["enabled"] and (lane["source"], wp) in edges for wp, lane in self.approaches.items())

    def set_path(self, path, route_nodes=None):
        # Edits can change sample indices. Keep the physical lights and any active red hold.
        self._last_path = path
        self._last_route_nodes = route_nodes
        self.stops = []
        edges = set(zip(route_nodes, route_nodes[1:])) if route_nodes is not None else None
        closed = route_nodes is None or (len(route_nodes) > 1 and route_nodes[0] == route_nodes[-1])
        n = len(path)
        for wp, lane in self.approaches.items():
            in_route = edges is None or (lane["source"], wp) in edges
            lane["active_on_route"] = bool(in_route and lane["enabled"])
            if not lane["active_on_route"] or not n:
                lane["stop_xy"] = lane.get("custom_stop_xy") or self._projected_xy(lane["x"], lane["y"], lane["yaw"], lane["stop_m"])
                lane["stop_yaw"] = lane["yaw"]
                continue
            xy = lane["x"], lane["y"]
            wp_idx = min(range(n), key=lambda j: math.dist(path[j][:2], xy))
            custom_xy = lane.get("custom_stop_xy")
            stop_m = lane["stop_m"]
            if custom_xy is not None:
                if closed:
                    cands = [(wp_idx + d) % n for d in range(-55, 46)]
                else:
                    cands = range(max(0, wp_idx - 55), min(n - 1, wp_idx + 45) + 1)
                stop_idx = min(cands, key=lambda j: math.dist(path[j][:2], custom_xy))
            else:
                stop_idx = wp_idx
                if stop_m > 0:
                    dist, steps = 0.0, 0
                    while steps < n - 1 and dist < stop_m and (closed or stop_idx > 0):
                        prev_idx = (stop_idx - 1) % n
                        dist += math.dist(path[stop_idx][:2], path[prev_idx][:2])
                        stop_idx = prev_idx
                        steps += 1
                elif stop_m < 0:
                    dist, steps, target = 0.0, 0, abs(stop_m)
                    while steps < n - 1 and dist < target and (closed or stop_idx + 1 < n):
                        next_idx = (stop_idx + 1) % n
                        dist += math.dist(path[stop_idx][:2], path[next_idx][:2])
                        stop_idx = next_idx
                        steps += 1
            lane["stop_xy"] = [round(path[stop_idx][0], 4), round(path[stop_idx][1], 4)]
            lane["stop_yaw"] = float(path[stop_idx][2])
            # Short arming window before the stop line; no early slowdown/creep.
            start, distance, steps = stop_idx, 0.0, 0
            while steps < n - 1 and distance < 0.15 and (closed or start > 0):
                prev_idx = (start - 1) % n
                distance += math.dist(path[start][:2], path[prev_idx][:2])
                start = prev_idx
                steps += 1
            self.stops.append((start, wp_idx, stop_idx, wp, lane["axis"]))
        if self.hold and not any(wp == self.hold for _, _, _, wp, _ in self.stops):
            self.hold = None

    def snapshot(self, now):
        # Corrected colors are the controller interpretation, not independently verified physical lamps.
        age = None if self.received is None else now - self.received
        stop_250 = self.approaches[250]["stop_m"] if 250 in self.approaches else self.offset
        return dict(h=self.color(now, "h"), v=self.color(now, "v"),
                    raw_h=self.raw_color(now, "h"), raw_v=self.raw_color(now, "v"),
                    corrected=True,
                    age_ms=int(age * 1000) if age is not None else None, swap_red_green=self.swap,
                    swap_signal_axes=self.swap_axes, stop_offset_m=self.offset,
                    stop_line_m=stop_250,
                    checkpoints=[dict(key=a["key"], waypoint=wp, source=a["source"],
                                      label=a["label"], axis=a["axis"],
                                      color=self.color(now, a["axis"]),
                                      stop_m=a["stop_m"], observe_m=a["observe_m"],
                                      enabled=a["enabled"], active_on_route=a["active_on_route"],
                                      stop_xy=a["stop_xy"], yaw=round(a["yaw"], 4),
                                      single_lap_offset_m=a["stop_m"])
                                 for wp, a in self.approaches.items()])

    def read(self, now):
        for _ in range(32):
            try:
                raw, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                msg = json.loads(raw)
            except (ValueError, RecursionError):
                continue
            if isinstance(msg, dict) and msg.get("type") == "traffic_signal":
                for axis in ("h", "v"):
                    color = str(msg.get(axis, "")).strip().lower()
                    self.colors[axis] = color if color in ("red", "green", "yellow") else "unknown"
                self.received = now

    def gate(self, now, index, pose, *, previous=None, single_lap=False, demo=False, bypass_wp=None):
        # A red hold survives coasting past the waypoint or a pose correction.
        if self.hold and self.color(now, self.approaches[self.hold]["axis"]) == "green":
            self.hold = None
        for start, end, stop_idx, wp, axis in self.stops:
            limit_idx = max(end, stop_idx)
            crossed = previous is not None and previous < stop_idx < index
            if self.hold and self.hold != wp:
                continue
            if not self.hold and not (start <= index <= limit_idx or crossed):
                continue
            lane = self.approaches[wp]
            color = self.color(now, axis)
            offset = lane["stop_m"]
            distance = None
            to_stop = None
            if pose:
                distance = ((lane["x"] - pose[0]) * math.cos(lane["yaw"])
                            + (lane["y"] - pose[1]) * math.sin(lane["yaw"]))
                sx, sy = lane["stop_xy"]
                syaw = lane.get("stop_yaw", lane["yaw"])
                to_stop = ((sx - pose[0]) * math.cos(syaw)
                           + (sy - pose[1]) * math.sin(syaw))
            # Crisp stop right at the stop line (no early slow creep).
            at_stop = (self.hold is not None
                       or to_stop is None or to_stop <= 0.02 or index >= stop_idx or crossed)
            bypass = ((demo and wp == 250 and color == "red" and self.hold is None)
                      or (bypass_wp == wp and color == "red"))
            if bypass and self.hold == wp:
                self.hold = None
            gate = dict(waypoint=wp, source=lane["source"], axis=axis, color=color,
                        at_stop=at_stop, offset_m=offset, distance_m=distance,
                        to_stop_m=round(to_stop, 4) if to_stop is not None else None, demo=bypass)
            if at_stop and color != "green" and not bypass:
                self.hold = wp
            return gate
        return None

    def raw_color(self, now, axis):
        if self.received is None or now - self.received >= 3.0:
            return "unknown"
        return self.colors.get(axis, "unknown")

    def color(self, now, axis):
        color = self.raw_color(now, axis)
        if self.swap:
            return {"red": "green", "green": "red"}.get(color, color)
        return color


class CruiseControl:
    def __init__(self, args, tracker, publish, limits, *, library=None):
        self.limits = limits
        self.args, self.tracker, self._publish = args, tracker, publish
        self.output = (0.0, 0.0)
        self.vid = args.vehicle_id
        tracker.turn_wz_scale = 1.35 if self.vid == "wheeltec-02" else 1.0
        self.network_id = network_id(args.road_network)
        self.library = library
        self.route_edits = {}
        self.bend_profile = None
        if getattr(args, "bend_assist", False):
            path = args.road_network.with_name("wheeltec_bends.json")
            self.bend_profile = json.loads(path.read_text(encoding="utf-8"))
            if self.bend_profile["network_id"] != self.network_id:
                raise ValueError("旧车弯道配置与路网版本不一致")
        self.cruise_default = tracker.v_cruise_mps
        self.turn_default = tracker.v_turn_mps
        self.route_cruise_mps = self.cruise_default
        self.route_turn_mps = self.turn_default
        default_name, default_nodes = PRESETS[0]
        self.route_name = default_name
        self.route_nodes = LOOP_IDS
        if library is not None:
            default_plan = library.graph.plan(default_nodes, with_path=True)
            if not default_plan["blocked"]:
                self.tracker = tracker = self._route_tracker(default_plan)
                self.route_nodes = default_nodes
                self.route_length = default_plan["length_m"]
            else:
                if self.bend_profile:
                    tracker.enable_bends(library.graph.nodes, LOOP_IDS, self.bend_profile["sections"], vehicle_id=self.vid)
                self.route_length = round(sum(math.dist(p[:2], tracker.path[(i + 1) % len(tracker.path)][:2])
                                              for i, p in enumerate(tracker.path)), 4)
        else:
            if self.bend_profile:
                nodes = load_route_waypoints(args.road_network, LOOP_IDS)
                tracker.enable_bends(nodes, LOOP_IDS, self.bend_profile["sections"], vehicle_id=self.vid)
            self.route_length = round(sum(math.dist(p[:2], tracker.path[(i + 1) % len(tracker.path)][:2])
                                          for i, p in enumerate(tracker.path)), 4)
        self.boot_default_route = None
        self.boot_default_error = ""
        self.number, self.domain, self.sn, _ = CARS[self.vid]
        self.lock = threading.RLock()
        self.lights_enabled = bool(args.traffic_lights)
        try:
            self.lights = TrafficLights(args, tracker.path, self.route_nodes)
        except OSError:
            if self.lights_enabled:
                raise
            self.lights = None
        if library is not None:
            try:
                boot = library.read_default(self.vid)
                if boot:
                    plan = boot["plan"]
                    boot_nodes = tuple(plan["nodes"])
                    boot_tl = boot.get("traffic_lights", self.lights_enabled)
                    if boot_tl and not self._nodes_lights_mapped(boot_nodes):
                        boot_tl = False
                    self.lights_enabled = bool(boot_tl and self.lights is not None)
                    self.tracker = tracker = self._route_tracker(plan)
                    self.route_nodes, self.route_edits = boot_nodes, plan["edits"]
                    self.route_name = self.boot_default_route = boot["name"]
                    self.route_length = plan["length_m"]
                    if self.lights:
                        self.lights.set_path(tracker.path, self.route_nodes)
                        if isinstance(boot.get("checkpoint_stops"), dict) and boot["checkpoint_stops"]:
                            try:
                                self.lights.set_checkpoint_stops(boot["checkpoint_stops"])
                            except ValueError:
                                pass
                        elif finite(boot.get("stop_m")) and TrafficLights.STOP_MIN_M <= float(boot["stop_m"]) <= TrafficLights.STOP_MAX_M:
                            self.lights.set_stop_m(boot["stop_m"])
                    cs = boot.get("cruise_speed", self.cruise_default)
                    ts = boot.get("turn_speed", min(cs, self.turn_default))
                    try:
                        validate_cruise_profile(cs, ts, default=self.cruise_default, turn_default=self.turn_default)
                        self.route_cruise_mps, self.route_turn_mps = float(cs), float(ts)
                        self.tracker.set_speeds(self.route_cruise_mps, self.route_turn_mps)
                    except ValueError:
                        pass
            except ValueError as exc:
                self.boot_default_error = str(exc)
        self.monitor_only = getattr(args, "monitor_only", False)
        self.reverse_keyboard = bool(getattr(args, "rear_verified", False)) and not self.monitor_only
        self.manual_trial = getattr(args, "manual_trial", None) if not self.monitor_only else None
        self.cruise_trial = getattr(args, "cruise_trial", None) if not self.monitor_only else None
        if (not self.monitor_only and self.network_id.startswith(NETWORKS["current"])
                and not getattr(args, "regular_only", False) and not (self.manual_trial or self.cruise_trial)):
            # Make the first two single-car trials selectable without changing start speeds.
            self.manual_trial, self.cruise_trial = MANUAL_TRIALS[0], CRUISE_TRIALS[0]
        self.mode = "estop" if self.monitor_only or getattr(args, "start_estopped", False) else "idle"
        self.sensors = {}
        self.reason = ""
        self.block = "localizing"
        self.localization = {"phase": "idle"}
        self.stationary_target = None
        self.pose = self.voltage = self.front = self.signal = None
        self.updated = self.deadline = 0.0
        self.owner = None
        self.seq = {}
        self.stop_id = uuid.uuid4().hex
        self.last_input = None
        self.last_nonzero = None
        self.velocity = (0.0, 0.0)
        self.pad_signals = self.pad_margin = self.is_gamepad = False
        self.pad_radar_guard = True
        self.active_trial = None
        self.fleet_cruise = False
        self.shift_pending_stop = False
        self.stop_at_lap = None
        self.red_demo_250 = False
        self.red_bypass_296 = False
        self.demo_run = False
        self.peak_lateral_m = self.peak_index = self.peak_xy = None
        self.obstacle = False
        self.stop_range = args.obstacle_stop_m
        self.finish_index = None
        self.paused = False

    def publish(self, vx, wz):
        self._publish(vx, wz)
        self.output = (vx, wz)
        if vx or wz:
            self.stationary_target = None
            self.last_nonzero = time.monotonic()

    def halt(self, reason, emergency=False):
        if self.mode == "estop" and not emergency:
            self.publish(0.0, 0.0)
            return
        # Invalidate holds from before a stop, even if another client keeps renewing.
        self.stop_id = uuid.uuid4().hex
        self.mode = "estop" if emergency else "idle"
        self.reason, self.paused, self.owner = reason, False, None
        self.stop_at_lap = None
        self.red_demo_250 = False
        self.red_bypass_296 = False
        self.pad_signals = self.pad_margin = self.is_gamepad = False
        self.pad_radar_guard = True
        self.velocity = (0., 0.)
        self.publish(0.0, 0.0)  # STOP must not wait for recomputing a speed profile.
        self.reset_profile()

    def reset_profile(self):
        self.active_trial = None
        self.demo_run = False
        self.fleet_cruise = False
        self.finish_index = None
        self.tracker.trial_slow_indices.clear()
        self.tracker.trial_stop_indices.clear()
        if (self.tracker.v_cruise_mps, self.tracker.v_turn_mps) != (self.route_cruise_mps, self.route_turn_mps):
            self.tracker.set_speeds(self.route_cruise_mps, self.route_turn_mps)
        self.tracker.reset_speed()

    def _nodes_lights_mapped(self, nodes):
        if self.lights is not None:
            return self.lights.has_mapped_edges(nodes)
        edges = set(zip(nodes, nodes[1:]))
        return any(edge in edges for edge in TrafficLights.APPROACH_EDGES)

    @property
    def lights_mapped(self):
        # Mapping follows the installed node sequence, not the browser preview.
        return self._nodes_lights_mapped(self.route_nodes)

    @property
    def custom_stops(self):
        return self.lights_mapped and not self.network_id.startswith(NETWORKS["legacy"])

    def light_block(self, now, *, allow_paused=False, position_only=False):
        if self.monitor_only:
            return "monitor_only"
        if not self.lights:
            return "lights_unavailable"
        if now - self.updated >= .5:
            return "sensor_stale"
        if self.block:
            return self.block
        if position_only:
            return ""
        paused_still = allow_paused and self.mode == "cruising" and self.paused and not any(self.output)
        if (self.mode not in ("idle", "estop") and not paused_still) or any(self.output):
            return "stop_before_light_change"
        if not self.sensors.get("raw_fresh"):
            return "odom_stale"
        if not self.stopped(now):
            return "wheels_not_stopped"
        return ""

    def configure_lights(self, data, now):
        position_only = "checkpoint_stops" in data and "enabled" not in data
        reason = self.light_block(now, allow_paused=position_only, position_only=position_only)
        if reason:
            raise ValueError(reason)
        if ("cruise_speed" in data or "turn_speed" in data
                or not ("enabled" in data or "stop_m" in data or "checkpoint_stops" in data)):
            raise ValueError("invalid_light_config")
        enabled = data.get("enabled", self.lights_enabled)
        if type(enabled) is not bool:
            raise ValueError("invalid_light_config")
        if data.get("enabled") is False:
            # Older clients may echo a stale distance. OFF never writes a distance.
            self.lights.hold = self.signal = None
            self.red_bypass_296 = False
        else:
            if "enabled" in data and not self.lights_mapped:
                raise ValueError("route_lights_unmapped")
            if "checkpoint_stops" in data:
                self.lights.set_checkpoint_stops(data["checkpoint_stops"])
            elif "stop_m" in data:
                stop_m = data["stop_m"]
                if (not enabled or not self.custom_stops or not finite(stop_m)
                        or not TrafficLights.STOP_MIN_M <= float(stop_m) <= TrafficLights.STOP_MAX_M):
                    raise ValueError("invalid_stop_distance")
                self.lights.set_stop_m(stop_m)
        if "enabled" in data:
            self.lights_enabled = enabled
        # A start queued before a change to interlocks must be confirmed again.
        if not position_only:
            self.stop_id = uuid.uuid4().hex

    def stopped(self, now):
        return self.sensors.get("stopped", False) and (
            self.last_nonzero is None or now - self.last_nonzero >= SHIFT_SETTLE_S)

    @property
    def standard_loop(self):
        return self.route_nodes in (PRESETS[0][1], LOOP_IDS) and not self.route_edits

    def demo_available(self, now):
        return bool(self.vid == "wheeltec-02" and self.lights and self.lights_enabled and self.standard_loop
                    and self.network_id.startswith((NETWORKS["current"], NETWORKS["previous"]))
                    and self.mode == "idle" and not self.block and now - self.updated < 0.5
                    and self.stopped(now) and self.sensors.get("raw_fresh") and not self.obstacle
                    and not self.signal and not self.lights.hold
                    and not any(start <= self.tracker.nearest_idx <= max(end, stop_idx) for start, end, stop_idx, *_ in self.lights.stops)
                    and all(self.lights.color(now, a) != "unknown" for a in ("h", "v")))

    def route_block(self, now):
        if not self.library or self.monitor_only:
            return "monitor_only" if self.monitor_only else "route_unavailable"
        if self.block or now - self.updated >= 0.5:
            return self.block or "sensor_stale"
        if (self.mode not in ("idle", "estop") or not self.pose or not self.stopped(now)
                or not self.sensors.get("raw_fresh") or any(self.output)):
            return "stop_before_load"
        return ""

    def start_block(self):
        if not self.pose:
            return "localization_lost"
        if self.tracker.closed:
            return ""
        first = self.tracker.path[0]
        if math.dist(self.pose[:2], first[:2]) > min(0.14, self.route_length / 2):
            return "route_start_position"
        if abs(wrap_angle(self.pose[2] - first[2])) > math.radians(35):
            return "HEADING_ERROR_STOP"
        return ""

    def _route_tracker(self, plan):
        # Boot and explicit load must apply identical tracking, bend and speed policies.
        nodes, edits = tuple(plan["nodes"]), plan["edits"] or {}
        edited_edges = set((edits.get("edges") or {}).keys())
        edited_nodes = {int(k) for k in (edits.get("nodes") or {}) if str(k).isdigit()}
        early = (self.library.graph.nodes[123]["pose"]
                 if "123:271" not in edited_edges and 123 not in edited_nodes
                 and self.vid == "wheeltec-02" and nodes[:3] == (1, 123, 271) else None)
        old = self.tracker
        tracker = AckermannPurePursuit(
            plan["path"], closed=plan["closed"], early_turn_xy=early, lookahead_m=old.lookahead_m,
            v_cruise_mps=self.cruise_default, v_turn_mps=self.turn_default, v_approach_mps=old.v_approach_mps,
            min_turning_r_m=old.min_turning_r_m, max_wz_rps=old.max_wz_rps,
            turn_wz_scale=(1.35 if self.vid == "wheeltec-02" else 1.0))
        if self.bend_profile:
            sections = []
            for sec in self.bend_profile["sections"]:
                via = sec.get("via") or ()
                sec_edges = {f"{u}:{v}" for u, v in zip(via, via[1:])}
                if sec.get("anchor") in edited_nodes or (sec_edges & edited_edges):
                    continue
                sections.append(sec)
            if sections:
                tracker.enable_bends(self.library.graph.nodes, nodes, sections, vehicle_id=self.vid)
        return tracker

    def configure_route(self, data):
        # Only atomically publish/remove the staged snapshot after a final STOP check.
        lib = self.library
        if lib is None or data.get("network_id") != self.network_id:
            raise ValueError("route_network_mismatch")
        set_default = data.get("set_default", False)
        clear_default = data.get("clear_default", False)
        if (type(set_default) is not bool or type(clear_default) is not bool or (set_default and clear_default)
                or ((set_default or clear_default) and data["command"] != "route_load")):
            raise ValueError("默认路线操作无效")
        if data["command"] == "route_list":
            return dict(self.status(), saved_routes=lib.read())
        with self.lock:
            self.check_route_change(data)
        name = route_name(data.get("name"), self.vid)
        plan = lib.graph.plan(data.get("nodes"), edits=data.get("edits"), with_path=True)
        nodes = tuple(plan["nodes"])
        edits = plan["edits"]
        req_cs = data.get("cruise_speed")
        req_ts = data.get("turn_speed")
        cs = float(req_cs) if finite(req_cs) else self.tracker.v_cruise_mps
        ts = float(req_ts) if finite(req_ts) else min(cs, self.tracker.v_turn_mps)
        validate_cruise_profile(cs, ts, default=self.cruise_default, turn_default=self.turn_default)
        if data["command"] == "route_save":
            saved = lib.save(name, plan["nodes"], edits, cruise_speed=cs, turn_speed=ts)
            return dict(self.status(), saved_routes=saved)
        if plan["blocked"]:
            raise ValueError("，".join(plan["blocked"]))
        if clear_default and (nodes != PRESETS[0][1] or edits or name != PRESETS[0][0]):
            raise ValueError("清除默认路线时仅可恢复沙盘左圈")
        if clear_default:
            cs, ts = self.cruise_default, self.turn_default
        tracker = self._route_tracker(plan)
        tracker.set_speeds(cs, ts)
        boot_profile = dict(
            cruise_speed=cs,
            turn_speed=ts,
            traffic_lights=bool(self.lights_enabled and self._nodes_lights_mapped(nodes)),
            stop_m=(self.lights.approaches[250]["stop_m"] if self.lights and 250 in self.lights.approaches else None),
            checkpoint_stops=(self.lights.checkpoint_stops_map() if self.lights else None),
        )
        staged = lib.prepare_default(self.vid, name, plan, profile=boot_profile) if set_default else nullcontext()
        with staged as temp, self.lock:
            self.check_route_change(data)
            if not self._nodes_lights_mapped(nodes) and self.lights_enabled:
                raise ValueError("route_lights_unmapped")
            if set_default:
                temp.replace(lib.default_path)
            elif clear_default:
                lib.clear_default()
            if set_default or clear_default:
                self.boot_default_route = name if set_default else None
                self.boot_default_error = ""
            self.route_cruise_mps, self.route_turn_mps = cs, ts
            if nodes != self.route_nodes or edits != self.route_edits:
                tracker.rejoin(*self.pose[:2])
                self.tracker = tracker
                self.route_edits = edits
                self.route_nodes, self.route_length = nodes, plan["length_m"]
                if self.lights:
                    self.lights.set_path(tracker.path, self.route_nodes)
                if not any(u == 278 and v == 296 for u, v in zip(nodes, nodes[1:])):
                    self.red_bypass_296 = False
                self.peak_lateral_m = self.peak_index = self.peak_xy = None
            else:
                self.tracker.set_speeds(cs, ts)
            self.route_name = name
            self.stop_id = uuid.uuid4().hex
            source = "ui_button" if data.get("input_source") == "ui_button" else "api_client"
            self.last_input = (time.monotonic(), "route_load", source)
            return self.status()

    def check_route_change(self, data):
        if data.get("stop_id") != self.stop_id:
            raise ValueError("stale_control")
        reason = self.route_block(time.monotonic())
        if reason:
            raise ValueError(reason)

    def front_stop_range(self, speed):
        extra = braking_distance(max(CRUISE_DEFAULT, speed)) - braking_distance(CRUISE_DEFAULT)
        return self.args.obstacle_stop_m + extra

    def trial_start_range(self):
        if self.manual_trial and self.standard_loop:
            # Room for one whole press even if the very first release is lost.
            return self.front_stop_range(self.manual_trial) + PRESS_TIMEOUT_S * self.manual_trial

    def manual_trial_block(self, now):
        required = self.trial_start_range()
        if not required:
            return "manual_trial_locked"
        if self.mode != "idle" or not self.stopped(now) or self.shift_pending_stop:
            return "stop_before_shift"
        if self.block or not self.pose or not self.sensors.get("raw_fresh"):
            return self.block or ("localization_lost" if not self.pose else "odom_stale")
        scan_age = self.sensors.get("scan_age_ms")
        if (not finite(scan_age) or not 0 <= scan_age + (now - self.updated)*1000 < 250
                or not finite(self.front)):
            return "scan_stale_or_invalid"
        if self.obstacle or self.front < required:
            return "trial_clearance"
        if self.signal:
            return "trial_intersection"
        return ""

    def reverse_block(self, now, *, radar_guard=True):
        """Only a fresh hold from standstill may start a protected reverse."""
        if self.block or self.mode == "estop":
            return self.block or "estop"
        if not self.sensors.get("raw_fresh"):
            return "odom_stale"
        if radar_guard:
            if "rear_min_m" not in self.sensors:
                return "reverse_unavailable"
            rear = self.sensors["rear_min_m"]
            age = self.sensors.get("scan_age_ms")
            if (not self.sensors.get("scan") or not finite(age) or age < 0
                    or age + (now - self.updated) * 1000 >= 300 or not finite(rear)):
                return "rear_scan_invalid"
            if rear < 0.30 or not self.sensors.get("rear_clear"):
                return "rear_obstacle"
        if self.signal and self.signal["color"] != "green":
            return "traffic_light"
        if self.mode == "teleop" and self.velocity[0] < 0:
            return ""
        if self.mode != "idle" or not self.stopped(now) or self.shift_pending_stop:
            return "stop_before_shift"
        return ""

    def status(self):
        with self.lock:
            now = time.monotonic()
            age = now - self.updated
            fresh = age < 0.5
            output_valid = fresh and not self.monitor_only
            last_input = None
            if self.last_input:
                received, action, source = self.last_input
                last_input = dict(action=action, source=source, age_ms=int((now - received) * 1000))
            pose = None
            if fresh and self.pose is not None:
                x, y, yaw, tf_age = self.pose
                pose = dict(frame_id="map", source="amcl", x=x, y=y, yaw=yaw,
                            age_ms=int((age + tf_age) * 1000))
            v = self.voltage if fresh else None
            lamps = self.lights.snapshot(now) if self.lights and fresh else None
            signal = self.signal if (fresh and (self.lights_enabled or self.pad_signals)) else None
            if signal and (not lamps or lamps.get(signal["axis"]) == "unknown"):
                signal = dict(signal, color="unknown")
            lateral = self.tracker.lateral_error(*self.pose[:2]) if pose else None
            light_block = self.light_block(now)
            return dict(ok=True, control_time=now, vehicle_id=self.vid, number=self.number, board_sn=self.sn,
                        localization=dict(self.localization), start_node=getattr(self.args, "start_node", None),
                        start_toward=getattr(self.args, "start_toward", None),
                        nearest_idx=self.tracker.nearest_idx,
                        network_id=self.network_id, route_nodes=self.route_nodes, route_name=self.route_name,
                        boot_default_route=self.boot_default_route,
                        boot_default_error=self.boot_default_error, boot_lights_enabled=bool(self.args.traffic_lights),
                        route_length_m=self.route_length, route_closed=self.tracker.closed,
                        standard_loop=self.standard_loop, route_edits=self.route_edits,
                        bend_assist=bool(self.tracker.bend_anchors),
                        bend_revision=self.bend_profile["revision"] if self.bend_profile else None,
                        bend_anchors=self.tracker.bend_anchors,
                        stop_at_lap=self.stop_at_lap,
                        red_demo_250=self.red_demo_250, red_demo_250_available=self.demo_available(now),
                        red_bypass_296=self.red_bypass_296,
                        lateral_m=round(lateral, 4) if lateral is not None else None,
                        peak_lateral_m=round(self.peak_lateral_m, 4) if self.peak_lateral_m is not None else None,
                        peak_index=self.peak_index, peak_xy=self.peak_xy,
                        route_block=self.route_block(now), route_start_block=self.start_block() if fresh else "sensor_stale",
                        cte_m=(round(math.dist(self.pose[:2], self.tracker.path[self.tracker.nearest_idx][:2]), 4)
                               if pose else None),
                        domain_id=self.domain, connected=True, motion_enabled=not self.monitor_only,
                        ready=not self.monitor_only and fresh and not self.block and self.mode != "estop",
                        block=self.block if fresh else "sensor_stale",
                        sensors=self.sensors if fresh else {},
                        reverse_keyboard=self.reverse_keyboard,
                        reverse_gamepad=self.reverse_keyboard,
                        gamepad_reverse_block=self.reverse_block(now) if fresh else "sensor_stale",
                        gamepad_signals_available=self.lights is not None and self.lights_mapped,
                        gamepad_options=not self.monitor_only,
                        manual_signals=self.mode == "teleop" and self.pad_signals,
                        front_blocked=self.obstacle if fresh else None,
                        gamepad_limit=None if self.monitor_only else GAMEPAD_LIMIT,
                        manual_trial=self.manual_trial if self.standard_loop else None,
                        manual_trial_active=self.mode == "teleop" and self.velocity[0] > MANUAL_LIMIT,
                        manual_trial_block=self.manual_trial_block(now),
                        manual_trial_start_m=self.trial_start_range(),
                        cruise_trial=self.cruise_trial if self.standard_loop else None,
                        cruise_default=self.cruise_default, cruise_speed=self.tracker.v_cruise_mps,
                        turn_default=self.turn_default, turn_speed=self.tracker.v_turn_mps,
                        cruise_speed_adjustable=not self.monitor_only, active_trial=self.active_trial,
                        fleet_cruise=self.fleet_cruise, demo_run=self.demo_run,
                        reverse_block=self.reverse_block(now) if fresh else "sensor_stale",
                        state="paused" if self.paused else self.mode, reason=self.block or self.reason,
                        mode=self.mode, linear_x=self.output[0] if output_valid else None,
                        angular_z=self.output[1] if output_valid else None,
                        last_input=last_input, stop_id=self.stop_id,
                        last_nonzero_age_ms=(int((now - self.last_nonzero) * 1000)
                                             if self.last_nonzero is not None else None),
                        running=self.mode in ("cruising", "teleop"), paused=self.paused,
                        estop=self.mode == "estop", laps=self.tracker.laps, pose=pose,
                        battery_voltage=v, battery_mv=round(v * 1000) if v is not None else None,
                        voltage_level=evaluate_voltage(v, self.limits), front_min_m=self.front if fresh else None,
                        front_stop_m=round(self.stop_range, 3),
                        obstacle_stop_m=round(float(self.args.obstacle_stop_m), 3),
                        traffic_lights=bool(self.lights and self.lights_enabled),
                        traffic_lights_supported=self.lights is not None,
                        traffic_light_configurable=not light_block, traffic_light_block=light_block,
                        traffic_light_mapped=self.lights_mapped,
                        traffic_light_stop_choices_m=self.lights.stop_choices if self.lights and self.custom_stops else [],
                        traffic_light_base_m=self.lights.offset if self.lights else None,
                        traffic_light_stop_296_m=(self.lights.approaches[296]["stop_m"] if self.lights and 296 in self.lights.approaches else None),
                        traffic_light_stop_m=(self.lights.approaches[250]["stop_m"] if self.lights and 250 in self.lights.approaches else None),
                        signal=signal, signal_lamps=lamps)

    def request_localization(self, data, now):
        if data.get("stop_id") != self.stop_id or data.get("network_id") != self.network_id:
            raise ValueError("stale_control")
        if (self.mode not in ("idle", "estop") or any(self.output) or now - self.updated >= 0.3
                or not self.stopped(now) or not self.sensors.get("raw_fresh")):
            raise ValueError("请先停车，等待轮速归零")
        if self.localization["phase"] == "pending":
            raise ValueError("正在重新定位")
        if data.get("target") == "start":
            target = START_POSES[self.args.start_node][1]
        elif data.get("target") == "map":
            target = tuple(data.get(k) for k in ("x", "y", "yaw"))
            if (not all(map(finite, target)) or abs(target[2]) > math.pi or not self.library
                    or not self.library.graph._free(*target[:2])):
                raise ValueError("请在可通行道路上指定位置和朝向")
        else:
            raise ValueError("请选择定位起点或地图位置")
        self.halt("localizing", True)
        self.stationary_target = None
        self.localization = dict(phase="pending", target=target)
        self.pose = None
        self.block = "localizing"
        self.peak_lateral_m = self.peak_index = self.peak_xy = None

    def command(self, data):
        cmd = data.get("command")
        if (data.get("vehicle_id") != self.vid or data.get("domain_id", self.domain) != self.domain
                or data.get("board_sn", self.sn) != self.sn or data.get("number", self.number) != self.number):
            raise ValueError("vehicle_identity_mismatch")
        if cmd in ("route_list", "route_save", "route_load"):
            return self.configure_route(data)
        with self.lock:
            now = time.monotonic()
            releasing = cmd == "release" or (cmd == "teleop" and (
                data.get("deadman") is False or data.get("linear_x") == 0))
            protected = cmd in ("press", "teleop", "cruise_start", "reset", "traffic_lights", "cruise_profile", "obstacle_stop", "red_bypass_296")
            if protected and not releasing and data.get("stop_id") != self.stop_id:
                raise ValueError("stale_control")
            source = "v1" if cmd == "teleop" else "web"
            seq = data.get("seq" if source == "v1" else "sequence")
            if cmd in ("stop", "estop") or releasing:
                # Never drop STOP. A delayed release can only remove motion, not start it.
                if type(seq) is int:
                    self.seq[source] = max(seq, self.seq.get(source, -1))
            elif protected:
                if type(seq) is not int or seq <= self.seq.get(source, -1):
                    raise ValueError("stale_sequence")
                self.seq[source] = seq
            if cmd == "estop":
                self.halt("operator_estop", False)
            elif self.monitor_only and cmd not in ("stop", "release"):
                raise ValueError("monitor_only")
            elif cmd == "relocalize":
                self.request_localization(data, now)
            elif cmd == "reset":
                if self.block or now - self.updated >= 0.5:
                    raise ValueError(self.block or "sensor_stale")
                self.mode = "idle"
                self.halt("reset")
            elif cmd == "stop":
                self.halt("operator_stop")
            elif cmd == "traffic_lights":
                self.configure_lights(data, now)
            elif cmd == "obstacle_stop":
                if now - self.updated >= 0.5:
                    raise ValueError("sensor_stale")
                stop_m = data.get("stop_m")
                if not finite(stop_m) or not 0.18 <= stop_m <= 0.80:
                    raise ValueError("invalid_obstacle_stop")
                self.args.obstacle_stop_m = float(stop_m)
                self.stop_range = self.front_stop_range(max(CRUISE_DEFAULT, self.output[0]))
                if finite(self.front):
                    self.obstacle = self.front <= self.stop_range
            elif cmd == "red_bypass_296":
                if now - self.updated >= 0.5:
                    raise ValueError("sensor_stale")
                enabled = data.get("enabled", True)
                if type(enabled) is not bool:
                    raise ValueError("invalid_red_bypass")
                if enabled and (not self.lights or not self.lights_enabled
                                or not any(wp == 296 for _, _, _, wp, _ in self.lights.stops)):
                    raise ValueError("red_bypass_296_unavailable")
                self.red_bypass_296 = enabled
                if enabled:
                    if self.lights and self.lights.hold == 296:
                        self.lights.hold = None
                    if self.signal and self.signal.get("waypoint") == 296 and self.signal.get("color") == "red":
                        self.signal = dict(self.signal, demo=True)
                        if self.paused and self.reason == "traffic_light":
                            self.paused = False
                            self.reason = ""
            elif cmd == "cruise_profile":
                if (self.mode != "cruising" or data.get("session") != self.owner or self.fleet_cruise
                        or self.demo_run or self.paused or now >= self.deadline or now - self.updated >= .5
                        or self.block or "enabled" in data or "stop_m" in data):
                    raise ValueError("cruise_profile_locked")
                speed, turn = data.get("cruise_speed"), data.get("turn_speed")
                validate_cruise_profile(speed, turn, default=self.cruise_default,
                                        turn_default=self.turn_default, trial=self.active_trial)
                self.tracker.set_speeds(speed, turn)
            elif cmd == "heartbeat":
                if (self.mode != "cruising" or data.get("session") != self.owner
                        or now >= self.deadline):
                    raise ValueError("inactive_session")
                if now - self.updated >= 0.5:
                    self.halt("sensor_stale")
                    raise ValueError("sensor_stale")
                self.deadline = now + 1.2
            else:
                if releasing:
                    self.halt("released")
                elif not self.status()["ready"]:
                    raise ValueError(self.block or "estop_or_stale")
                elif self.shift_pending_stop and not (self.mode == "teleop" and cmd == "press" and (
                        (self.velocity[0] < 0 and data.get("keys") == ["reverse"]) or
                        (self.velocity[0] > MANUAL_LIMIT and data.get("keys") == ["w"]
                         and data.get("speed") == self.velocity[0]))):
                    self.halt("stop_before_shift")
                    raise ValueError("stop_before_shift")
                elif cmd == "cruise_start":
                    if not data.get("session"):
                        raise ValueError("missing session")
                    if data.get("network_id") != self.network_id:
                        raise ValueError("route_network_mismatch")
                    if self.mode != "idle" or data.get("stop_id") != self.stop_id:
                        raise ValueError("stale_control")
                    reason = self.start_block()
                    if reason:
                        raise ValueError(reason)
                    single_lap = data.get("single_lap", False)
                    if type(single_lap) is not bool or (single_lap and not self.tracker.closed):
                        raise ValueError("single_lap_unavailable")
                    speed = data.get("cruise_speed", self.route_cruise_mps)
                    turn = data.get("turn_speed", min(speed, self.route_turn_mps) if finite(speed) else None)
                    fleet = data.get("fleet", False)
                    demo = data.get("red_demo_250", False)
                    normal = (speed, turn) == (self.cruise_default, self.turn_default)
                    if type(fleet) is not bool or (fleet and (not self.tracker.closed or single_lap or demo)):
                        raise ValueError("cruise_profile_locked")
                    validate_cruise_profile(speed, turn, default=self.cruise_default, turn_default=self.turn_default,
                                            trial=self.cruise_trial)
                    if speed > self.cruise_default and (not self.stopped(now) or not self.sensors.get("raw_fresh")):
                        raise ValueError("stop_before_shift")
                    if type(demo) is not bool or (demo and not (
                            single_lap and normal and self.demo_available(now))):
                        raise ValueError("red_demo_unavailable")
                    self.route_cruise_mps, self.route_turn_mps = float(speed), float(turn)
                    self.tracker.set_speeds(speed, turn)
                    self.active_trial = speed if speed > self.cruise_default else None
                    self.fleet_cruise = fleet
                    if self.tracker.closed:
                        self.tracker.rejoin(*self.pose[:2])
                    else:
                        self.tracker.rejoin(*self.tracker.path[0][:2])
                    # Align the start without counting the initial offset as distance travelled.
                    preview = self.tracker.step(*self.pose[:3], preview=True)
                    if preview["status"] != "TRACKING":
                        self.halt(preview["status"])
                        raise ValueError(preview["status"])
                    slow = self.tracker.trial_slow_indices
                    slow.clear()
                    self.finish_index = self.tracker.nearest_idx if single_lap else None
                    if self.active_trial and single_lap:
                        slow.add(self.finish_index)
                    self.stop_id = uuid.uuid4().hex
                    self.owner = data["session"]
                    self.stop_at_lap = self.tracker.laps + 1 if single_lap else None
                    self.demo_run = self.red_demo_250 = demo
                    self.peak_lateral_m = self.peak_index = self.peak_xy = None
                    self.mode, self.deadline = "cruising", now + 1.2
                    self.reason = ""
                elif cmd in ("press", "teleop"):
                    if self.mode in ("teleop", "cruising") and now >= self.deadline:
                        self.halt("heartbeat_timeout")
                        raise ValueError("heartbeat_timeout")
                    velocity = manual_velocity(data, self.args.min_turning_r, self.args.max_wz,
                                               reverse_keyboard=self.reverse_keyboard,
                                               reverse_gamepad=self.reverse_keyboard,
                                               manual_trial=self.manual_trial if self.standard_loop else None)
                    if velocity[0] > MANUAL_LIMIT and not (self.mode == "teleop" and self.velocity == velocity):
                        reason = self.manual_trial_block(now)
                        if reason:
                            self.halt(reason)
                            raise ValueError(reason)
                    pad = data.get("input_source") == "gamepad"
                    if pad and not 0 <= now - data["control_time"] < 2.0:
                        raise ValueError("stale_control")
                    manual_signals = pad and data.get("manual_signals") is True
                    if manual_signals and (not self.lights or not self.lights_mapped):
                        raise ValueError("route_lights_unmapped")
                    pad_guard = bool(data.get("radar_guard", True)) if pad else True
                    if velocity[0] < 0:
                        reason = self.reverse_block(now, radar_guard=pad_guard)
                        if reason:
                            self.halt(reason)
                            raise ValueError(reason)
                    self.shift_pending_stop = velocity[0] < 0 or velocity[0] > MANUAL_LIMIT
                    self.stop_at_lap = None
                    self.red_demo_250 = False
                    if self.mode == "cruising":
                        self.reset_profile()
                    self.is_gamepad = pad
                    self.pad_signals = manual_signals
                    self.pad_margin = pad and data.get("early_stop") is True
                    self.pad_radar_guard = pad_guard
                    self.velocity = velocity
                    hold_timeout = PRESS_TIMEOUT_S if cmd == "press" else 0.30
                    self.mode, self.deadline = "teleop", now + hold_timeout
                    self.owner = None
                    self.reason, self.paused = "", False
                else:
                    raise ValueError("unsupported_command")
            if cmd != "heartbeat":
                origin = data.get("input_source")
                if origin not in ("keyboard", "ui_button", "gamepad"):
                    origin = "api_client"
                self.last_input = (now, cmd, origin)
            return self.status()

    def tick(self, pose, voltage, front, fault, sensors=None):
        with self.lock:
            now = time.monotonic()
            dt = now - self.updated
            # AMCL can jump after the first accepted scan. Check until the first
            # actual drive output, not against the start throughout a lap.
            target = self.stationary_target
            if target and pose:
                distance = math.dist(pose[:2], target[:2])
                angle = abs(math.degrees(wrap_angle(pose[2] - target[2])))
                if distance > self.args.max_start_dist_m or angle > self.args.max_start_yaw_deg:
                    self.stationary_target = None
                    self.halt("initial_pose_mismatch", True)
                    self.localization = dict(phase="failed", reason="起步前定位偏移，请核实车身位置并重置定位",
                                             distance_m=round(distance, 3), angle_deg=round(angle, 1))
            if self.localization["phase"] in ("pending", "failed"):
                pose = None
                fault = "localizing" if self.localization["phase"] == "pending" else "initial_pose_mismatch"
            self.pose, self.voltage, self.front, self.updated = pose, voltage, front, now
            self.sensors = sensors or {}
            moving = self.mode in ("cruising", "teleop")
            cruise_trial = self.mode == "cruising" and self.active_trial is not None
            if moving and not fault and (not pose or not all(finite(v) for v in pose)):
                fault = "localization_lost"
            if moving and not fault and not finite(front):
                fault = "scan_stale_or_invalid"
            if moving and not fault and (cruise_trial or self.velocity[0] > CRUISE_DEFAULT or
                                         self.output[0] > CRUISE_DEFAULT or self.is_gamepad):
                scan_age = self.sensors.get("scan_age_ms")
                if not finite(scan_age) or not 0 <= scan_age < 250:
                    fault = "scan_stale_or_invalid"
                elif not self.sensors.get("raw_fresh"):
                    fault = "odom_stale"
            level = evaluate_voltage(voltage, self.limits)
            self.block = level if level not in ("ok", "reminder") else fault
            if level == "emergency":
                self.halt(level, False)
            elif self.block and self.mode in ("cruising", "teleop"):
                self.halt(self.block)
            elif self.mode in ("cruising", "teleop") and now >= self.deadline:
                self.halt("heartbeat_timeout")

            # Keep the baseline margin at 0.10 m/s and add the extra braking distance.
            # Account for coasting even after the requested speed has been reduced.
            measured = (self.sensors.get("odom") or {}).get("vx", 0.)
            request = self.velocity[0] if self.mode == "teleop" else self.output[0]
            speed = max(CRUISE_DEFAULT, request, measured)
            base = self.args.obstacle_stop_m
            self.stop_range = self.front_stop_range(speed)
            if finite(front):
                self.obstacle = front <= self.stop_range + (0.04 if self.obstacle else 0)
            if self.lights:
                self.lights.read(now)
            cmd = None
            previous = None
            if self.mode == "cruising":
                previous = self.tracker.nearest_idx
                if cruise_trial:
                    stops = self.tracker.trial_stop_indices
                    stops.clear()
                    if self.finish_index is not None:
                        stops.add(self.finish_index)
                space = front - base if front is not None else 0.
                cmd = self.tracker.step(*pose[:3], dt_s=dt, front_space=space)
                lateral = self.tracker.lateral_error(*pose[:2])
                if lateral is not None and (self.peak_lateral_m is None or abs(lateral) > abs(self.peak_lateral_m)):
                    self.peak_lateral_m = lateral
                    self.peak_index = self.tracker.nearest_idx
                    self.peak_xy = tuple(round(c, 4) for c in pose[:2])
                if cmd["status"] != "TRACKING":
                    self.halt(cmd["status"])
                elif self.stop_at_lap is not None and self.tracker.laps >= self.stop_at_lap:
                    self.halt("lap_complete")
            elif pose:
                if self.mode == "teleop":
                    previous = self.tracker.nearest_idx
                self.tracker.rejoin(*pose[:2])
            if self.lights and (self.lights_enabled or self.pad_signals):
                if self.red_demo_250 and any(self.lights.color(now, a) == "unknown" for a in ("h", "v")):
                    self.red_demo_250 = False
                was_at_250 = self.signal and self.signal["waypoint"] == 250
                was_at_296 = self.signal and self.signal["waypoint"] == 296
                self.signal = self.lights.gate(
                    now, self.tracker.nearest_idx, pose, previous=previous,
                    single_lap=(self.custom_stops and self.stop_at_lap is not None and not self.active_trial),
                    demo=self.red_demo_250,
                    bypass_wp=(296 if self.red_bypass_296 else None))
                if was_at_250 and (not self.signal or self.signal["waypoint"] != 250):
                    self.red_demo_250 = False
                if was_at_296 and (not self.signal or self.signal["waypoint"] != 296):
                    self.red_bypass_296 = False
            else:
                if self.lights:
                    self.lights.hold = None
                self.signal = None
                self.red_demo_250 = False
                self.red_bypass_296 = False
            if self.mode not in ("cruising", "teleop"):
                if self.stopped(now):
                    self.shift_pending_stop = False
                self.publish(0.0, 0.0)
                return
            if self.mode == "teleop" and self.velocity[0] < 0:
                reason = self.reverse_block(now, radar_guard=(self.pad_radar_guard if self.is_gamepad else True))
                if reason:
                    self.halt(reason)
                else:
                    self.publish(*self.velocity)
                return
            self.reason = ""
            if (self.signal and self.signal["at_stop"] and self.signal["color"] != "green"
                    and not self.signal["demo"]):
                self.reason = "traffic_light"
            elif (not (self.is_gamepad and not self.pad_radar_guard)
                  and (front is None or self.obstacle or (self.pad_margin and front < 0.40))):
                self.reason = "obstacle"
            if self.reason and self.is_gamepad:
                self.halt(self.reason)
                return
            self.paused = bool(self.reason)
            if self.mode == "teleop" and self.velocity[0] > MANUAL_LIMIT and (self.paused or self.signal):
                self.halt(self.reason or "trial_intersection")
                return
            if self.paused:
                self.tracker.reset_speed()
                self.publish(0.0, 0.0)
            elif cmd:
                self.publish(cmd["vx"], cmd["wz"])
            else:
                self.publish(*self.velocity)


def control_server(control, host, port):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, data, code=200):
            raw = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path != "/api/state":
                return self.send_error(404)
            self.reply(control.status())

        def do_POST(self):
            if self.path != "/api/control":
                return self.send_error(404)
            if self.headers.get("Origin"):
                return self.send_error(403)
            try:
                self.connection.settimeout(1)
                n = int(self.headers.get("Content-Length", "0"))
                if not 0 < n <= 32768:
                    raise ValueError("invalid body size")
                data = json.loads(self.rfile.read(n))
                if not isinstance(data, dict):
                    raise ValueError("object required")
                self.reply(control.command(data))
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                state = control.status()
                self.reply({**state, "ok": False, "state_reason": state["reason"], "reason": str(exc)}, 409)

        def log_message(self, *args):
            pass

    return ThreadingHTTPServer((host, port), Handler)
