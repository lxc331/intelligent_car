"""Vehicle-agnostic business service, structured log buffer, and SSE hub."""
from __future__ import annotations

from collections import OrderedDict, deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import math
import queue
import threading
import time
from typing import Any

from adapter.protocol import VehicleAdapter


class ConsoleBusinessService:
    """Orchestrates vehicle snapshots, structured logs, SSE push, and safety guards."""

    version = "0.9.0-rc.1"

    def __init__(self, adapter: VehicleAdapter, *, max_logs: int = 300) -> None:
        self._adapter = adapter
        self._lock = threading.RLock()
        self._logs: deque[dict[str, Any]] = deque(maxlen=max_logs)
        self._log_seq: int = 0
        self._external_seq: int = 0
        self._external_cruise_cache: OrderedDict[str, dict[str, Any]] = OrderedDict()
        self._subscribers: set[queue.Queue[dict[str, Any]]] = set()
        self._stopped = False

        self._adapter.set_event_callback(self._on_adapter_event)
        self.add_log(
            "info",
            "system",
            f"WHEELTEC 独立上位机已启动 (adapter={adapter.adapter_name})，驾驶条件以逐车状态为准",
        )
        self.add_log(
            "info",
            "gate",
            "巡航节点独立连接。回放和模拟不会切换真实控制目标。",
        )

    @property
    def stopped(self) -> bool:
        return self._stopped

    def _on_adapter_event(self, event_type: str, payload: dict[str, Any]) -> None:
        if event_type == "log":
            self.add_log(
                str(payload.get("level", "info")),
                str(payload.get("category", "adapter")),
                str(payload.get("message", "")),
                vehicle_id=payload.get("vehicle_id"),
            )
            return
        self._broadcast({"event": event_type, "data": payload})

    def add_log(
        self,
        level: str,
        category: str,
        message: str,
        *,
        vehicle_id: str | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            self._log_seq += 1
            entry = {
                "seq": self._log_seq,
                "ts": datetime.now().strftime("%H:%M:%S.%f")[:-3],
                "unix": round(time.time(), 3),
                "level": level,
                "category": category,
                "vehicle_id": vehicle_id,
                "message": message,
            }
            self._logs.append(entry)
        self._broadcast({"event": "log", "data": entry})
        return entry

    def get_logs(
        self,
        *,
        vehicle_id: str | None = None,
        category: str | None = None,
        limit: int = 120,
    ) -> list[dict[str, Any]]:
        with self._lock:
            items = list(self._logs)
        if vehicle_id:
            items = [e for e in items if e["vehicle_id"] in (None, vehicle_id)]
        if category and category != "all":
            items = [e for e in items if e["category"] == category]
        lim = max(1, min(300, int(limit)))
        return items[-lim:]

    def clear_logs(self) -> None:
        with self._lock:
            self._logs.clear()
        self.add_log("info", "system", "开发者日志视图已清空")

    def subscribe(self) -> queue.Queue[dict[str, Any]]:
        q: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=128)
        with self._lock:
            self._subscribers.add(q)
        return q

    def unsubscribe(self, q: queue.Queue[dict[str, Any]]) -> None:
        with self._lock:
            self._subscribers.discard(q)

    def _broadcast(self, item: dict[str, Any]) -> None:
        with self._lock:
            subs = list(self._subscribers)
        for q in subs:
            try:
                q.put_nowait(item)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(item)
                except queue.Empty:
                    pass

    # ---- Generic Business Operations ----

    def health(self) -> dict[str, Any]:
        connected = [s for s in self.control_states() if s["connected"]]
        live = any(not s.get("simulated") for s in connected)
        return {
            "ok": True,
            "service": "wheeltec_web_dev_console",
            "version": self.version,
            "network_id": self.get_map_bundle()["map_meta"]["network_id"],
            "adapter": self._adapter.adapter_name,
            "motion_enabled": any(s["motion_enabled"] for s in connected),
            "any_vehicle_ready": any(s["ready"] for s in connected),
            "live_vehicle_enabled": live,
            "vehicle_contacted": live,
            "simulated": bool(connected) and not live,
            "api_prefix": "/api/v1",
            "timestamp_unix": round(time.time(), 3),
        }

    def list_vehicles(self) -> dict[str, Any]:
        vehicles = self._adapter.list_vehicles()
        return {
            "schema_version": "unified.console.v0.1",
            "adapter": self._adapter.adapter_name,
            "motion_enabled": any(v["control"]["motion_enabled"] for v in vehicles),
            "any_vehicle_ready": any(v["control"]["ready"] for v in vehicles),
            "vehicles": vehicles,
        }

    def get_vehicle_snapshot(self, vehicle_id: str) -> dict[str, Any]:
        return self._adapter.get_vehicle_snapshot(vehicle_id)

    def get_fleet_overview(self) -> dict[str, Any]:
        lab_audit = (
            self._adapter.get_lab_ssh_audit()
            if hasattr(self._adapter, "get_lab_ssh_audit")
            else None
        )
        return {
            "health": self.health(),
            "vehicles": self._adapter.list_vehicles(),
            "snapshots": self._adapter.get_all_snapshots(),
            "traffic_signal": self.get_traffic_signal_snapshot(),
            "lab_ssh_audit": lab_audit,
        }

    def get_traffic_signal_snapshot(self) -> dict[str, Any]:
        if hasattr(self._adapter, "get_traffic_signal_snapshot"):
            return self._adapter.get_traffic_signal_snapshot()
        return {"readonly": True, "mode": "offline", "safety_gate": {"allow_proceed": False, "default_prohibit": True}}

    def configure_traffic_signal(self, action: str, params: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.configure_traffic_signal(action, params)

    def get_traffic_checkpoints(self) -> dict[str, Any]:
        return self._adapter.get_traffic_checkpoints()

    def save_traffic_checkpoints(self, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.save_traffic_checkpoints(payload)

    def list_teaching_files(self) -> dict[str, Any]:
        return self._adapter.list_teaching_files()

    def calibrate_traffic_checkpoints(self, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.calibrate_traffic_checkpoints(payload)

    def get_unified_fleet_snapshot(self) -> dict[str, Any]:
        return self._adapter.build_unified_fleet_snapshot()

    def get_upstream_app_fleet(self, requested_vehicle: str | None = None) -> dict[str, Any]:
        if hasattr(self._adapter, "build_upstream_app_fleet"):
            return self._adapter.build_upstream_app_fleet(requested_vehicle)
        return {"vehicles": []}

    def get_upstream_fleet_poses(self, *, include_sim: bool = False) -> dict[str, Any]:
        if hasattr(self._adapter, "build_upstream_fleet_poses"):
            return self._adapter.build_upstream_fleet_poses(include_sim=include_sim)
        return {"project_id": "", "frame_id": "map", "vehicles": []}

    def get_upstream_sandbox_state(self) -> dict[str, Any]:
        if hasattr(self._adapter, "build_upstream_sandbox_state"):
            return self._adapter.build_upstream_sandbox_state()
        return {"signal": {}, "cameras": []}

    def control_states(self):
        return [self._adapter.get_control_state(vid) for vid in ("wheeltec-02", "wheeltec-01")]

    def fleet_command(self, command: str, payload: dict[str, Any]) -> dict[str, Any]:
        req_id = payload.get("request_id")
        start = command == "cruise_start"
        if start and (not isinstance(req_id, str) or not req_id.strip() or len(req_id) > 80):
            raise ValueError("request_id is required (1–80 characters)")
        if start and payload.get("single_lap", False) is not False:
            raise ValueError("单圈停车请使用单车启动，双车联合启动仅支持连续巡航")
        if start and payload.get("red_demo_250", False) is not False:
            raise ValueError("250 闯红灯演示仅支持单车原速单圈")
        if start and ("cruise_speed" in payload or "turn_speed" in payload):
            raise ValueError("双车联合启动仅使用各车常规速度，不接受调速参数")
        states = self.control_states()
        if "vehicle_id" in payload:
            states = [s for s in states if s["vehicle_id"] == payload["vehicle_id"]]
            if not states:
                raise ValueError("unknown vehicle_id")
        if start and not all(s["ready"] and not s.get("running") and not s.get("route_start_block")
                             and s.get("route_closed")
                             and s.get("network_id") == self.get_map_bundle()["map_meta"]["network_id"]
                             for s in states):
            return dict(ok=False, state="blocked", request_id=req_id, reason="车辆未全部就绪",
                        vehicles=[dict(s, started=False) for s in states])

        def send(state):
            request = {"request_id": req_id, "sequence": payload.get("sequence"),
                       "input_source": payload.get("input_source")}
            if start:
                request.update(fleet=True, stop_id=state.get("stop_id"))
            return self._adapter.control_vehicle(state["vehicle_id"], command, request)

        with ThreadPoolExecutor(max_workers=2) as pool:
            results = list(pool.map(send, states))
        ok = all(s["ok"] for s in results)
        if start and not ok:
            # An HTTP timeout can also mean a lost reply after a successful start.
            for result in results:
                result["rollback"] = self._adapter.control_vehicle(result["vehicle_id"], "stop", {})
        for result in results:
            result["started"] = start and ok
        return dict(ok=ok, state=("started" if start else command) if ok else "failed",
                    reason="" if ok else "部分车辆未确认，请核对逐车结果",
                    request_id=req_id, vehicles=results)

    def submit_control(self, command: str, payload: dict[str, Any], vehicle_id=None):
        vid = vehicle_id or payload.get("vehicle_id")
        if not isinstance(vid, str) or not vid:
            raise ValueError("vehicle_id is required")
        if command == "press" and payload.get("action") in ("stop", "estop"):
            command = "estop"
        return self._adapter.control_vehicle(vid, command, payload)

    def external_cruise_start(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Simplified external POST entry: {request_id, speed} -> single-car continuous cruise."""
        req_id = payload.get("request_id")
        if not isinstance(req_id, str) or not req_id.strip() or len(req_id.strip()) > 80:
            raise ValueError("request_id 必填（1-80 字符）")
        req_id = req_id.strip()

        speed = payload.get("speed")
        if type(speed) not in (int, float) or not math.isfinite(speed):
            raise ValueError("speed 必填且须为有限数值（单位 m/s，范围 0.05-0.30）")
        speed_val = float(speed)
        if not 0.05 <= speed_val <= 0.30:
            raise ValueError("speed 超出允许范围（0.05-0.30 m/s）")

        with self._lock:
            cached = self._external_cruise_cache.get(req_id)
            if cached is not None:
                return dict(cached, duplicate=True)

        requested_vid = payload.get("vehicle_id")
        states = self.control_states()
        if requested_vid is not None:
            if not isinstance(requested_vid, str) or not requested_vid.strip():
                raise ValueError("vehicle_id 须为有效字符串")
            matched = [s for s in states if s.get("vehicle_id") == requested_vid.strip()]
            if not matched:
                raise KeyError(f"未知车辆: {requested_vid}")
            target = matched[0]
        else:
            connected = [s for s in states if s.get("connected")]
            if not connected:
                return {
                    "ok": False,
                    "state": "offline",
                    "request_id": req_id,
                    "speed": speed_val,
                    "reason": "当前没有已连接的车辆",
                    "vehicles": states,
                }
            if len(connected) == 1:
                target = connected[0]
            else:
                ready = [s for s in connected if s.get("ready") and not s.get("running")]
                if len(ready) == 1:
                    target = ready[0]
                elif len(ready) > 1:
                    return {
                        "ok": False,
                        "state": "ambiguous",
                        "request_id": req_id,
                        "speed": speed_val,
                        "reason": "当前有两辆车同时就绪，请传入 vehicle_id 指定单车（wheeltec-01 或 wheeltec-02）",
                        "vehicles": states,
                    }
                else:
                    return {
                        "ok": False,
                        "state": "blocked",
                        "request_id": req_id,
                        "speed": speed_val,
                        "reason": "已连接车辆均未就绪，请先复位急停或停车",
                        "vehicles": states,
                    }

        vid = str(target["vehicle_id"])
        with self._lock:
            self._external_seq = max(self._external_seq + 1, time.time_ns() // 1000)
            seq = self._external_seq

        control_payload: dict[str, Any] = {
            "vehicle_id": vid,
            "request_id": req_id,
            "stop_id": target.get("stop_id"),
            "sequence": seq,
            "single_lap": False,
            "cruise_speed": speed_val,
            "input_source": "external_api",
        }
        result = dict(
            self.submit_control("cruise_start", control_payload, vehicle_id=vid),
            request_id=req_id,
            speed=speed_val,
            vehicle_id=vid,
        )
        if result.get("ok"):
            with self._lock:
                self._external_cruise_cache[req_id] = dict(result)
                while len(self._external_cruise_cache) > 64:
                    self._external_cruise_cache.popitem(last=False)
            self.add_log(
                "info",
                "external_api",
                f"外部接口启动单车连续巡航 (request_id={req_id}, speed={speed_val:.2f} m/s)",
                vehicle_id=vid,
            )
        return result

    def get_map_bundle(self) -> dict[str, Any]:
        return self._adapter.get_map_bundle()

    def plan_route(self, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.plan_route(payload)

    def get_map_layer_png(self, layer_name: str) -> bytes:
        return self._adapter.get_map_layer_png(layer_name)

    def configure_source(self, vehicle_id: str, action: str, params: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.configure_source(vehicle_id, action, params)

    def plan_ssh_connection(self, vehicle_id: str, request: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.plan_ssh_connection(vehicle_id, request)

    def get_control_contract(self, vehicle_id: str) -> dict[str, Any]:
        return self._adapter.get_control_contract(vehicle_id)

    def get_control_state(self, vehicle_id: str) -> dict[str, Any]:
        return self._adapter.get_control_state(vehicle_id)

    def submit_teleop_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.validate_teleop_dry_run(vehicle_id, payload)

    def submit_stop_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.validate_stop_dry_run(vehicle_id, payload)

    def submit_gamepad_preview(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.validate_gamepad_preview(vehicle_id, payload)

    def submit_nav2_goal_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.validate_nav2_goal_dry_run(vehicle_id, payload)

    def submit_nav2_cancel_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        return self._adapter.validate_nav2_cancel_dry_run(vehicle_id, payload)

    def get_nav2_state(self, vehicle_id: str) -> dict[str, Any]:
        snap = self._adapter.get_vehicle_snapshot(vehicle_id)
        return {
            "vehicle_id": vehicle_id,
            "motion_enabled": False,
            "lock_reason": "v01_readonly_motion_locked",
            "nav2": snap["reserved"]["nav2"],
        }

    def shutdown(self) -> None:
        self._stopped = True
        self._broadcast({"event": "stop", "data": {"reason": "server_shutdown"}})
        self._adapter.shutdown()
