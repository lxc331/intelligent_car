# -*- coding: utf-8 -*-
"""Built-in loopback/LAN HTTP adapter for Android priority takeover.

Acquiring the lease is a :func:`release`-gated handover: the desktop cancels
its current navigation, waits until the vehicle has stopped, then keeps a
takeover hold in the existing cruise state machine while Android owns the car.
Releasing the lease only returns permission to operate the desktop; it never
resumes the cancelled route.  The operator must start navigation again
explicitly.  The desktop navigation launch entry itself is intentionally not
lease-gated, so the operator should not start a new route during a takeover.

The plugin deliberately uses only navigation coordination primitives:
``task.cruise`` (the existing hold state machine) and the
``NavigationSession`` snapshot/cancel API.  It does not import Tk,
drive ROS, or expose raw vehicle commands.  It starts enabled when the desktop
app opens, using an internal lab token so the Android app can cooperate
without setup.  Set ``CARPILOT_TAKEOVER_ENABLED=0`` to disable it, or override
the host, port and token with the other ``CARPILOT_TAKEOVER_*`` variables.

Protocol (compatible with the existing Android ``PcTakeoverClient``):
    POST /v1/takeover/acquire {plan_id, ttl_ms?}
    POST /v1/takeover/renew   {takeover_id, ttl_ms?}
    POST /v1/takeover/release {takeover_id}
    POST /v1/takeover/abort   {takeover_id, reason?}
    GET  /v1/health
All require ``Authorization: Bearer <token>``.
"""

from __future__ import annotations

import hmac
import json
import math
import os
import re
import secrets
import threading
import time
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SOURCE = "ai_takeover"
HOLD_REASON = "Android 已接管小车，电脑端巡航已取消"
DEFAULT_TTL_MS = 12_000
MIN_TTL_MS = 1_000
MAX_TTL_MS = 15_000
MAX_REQUEST_BYTES = 8_192
TERMINAL_KEEP = 32
DEFAULT_TOKEN = "1234123412341234"
DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 7900
_FALSE_VALUES = frozenset(("0", "false", "off", "no"))
_IDENTIFIER = re.compile(r"^[A-Za-z0-9_.:-]{1,128}$")
_ENDED_STATES = frozenset((
    "idle", "arrived", "succeeded", "canceled", "cancelled", "aborted",
    "failed", "rejected", "stopped", "error",
))


class TakeoverError(Exception):
    def __init__(self, status: int, code: str, message: str) -> None:
        super().__init__(message)
        self.status = int(status)
        self.code = code
        self.message = message


def _identifier(value, field: str) -> str:
    if not isinstance(value, str) or not _IDENTIFIER.fullmatch(value):
        raise TakeoverError(400, "invalid_" + field, field + " 格式无效")
    return value


def _ttl_ms(value) -> int:
    if value is None:
        return DEFAULT_TTL_MS
    if isinstance(value, bool) or not isinstance(value, int):
        raise TakeoverError(400, "invalid_ttl", "ttl_ms 必须是整数毫秒")
    if not MIN_TTL_MS <= value <= MAX_TTL_MS:
        raise TakeoverError(
            400, "invalid_ttl", "ttl_ms 必须在 %d–%d 之间" % (MIN_TTL_MS, MAX_TTL_MS)
        )
    return value


class AiTakeoverController:
    """One renewable, fail-closed lease that owns the PC navigation hold."""

    def __init__(self, navigation, *, clock=time.monotonic, sleep=time.sleep,
                 acquire_timeout=4.5, release_timeout=4.0, terminal_keep=TERMINAL_KEEP):
        # ``release_timeout`` stays in the signature for callers written for the
        # old pause/resume protocol; release no longer waits for a PC resume.
        self._navigation = navigation
        self._clock = clock
        self._sleep = sleep
        self._acquire_timeout = float(acquire_timeout)
        self._terminal_keep = int(terminal_keep)
        self._condition = threading.Condition(threading.RLock())
        self._active = None
        self._terminal = OrderedDict()

    # ---- adapter to the existing task/session objects (no Tk, no raw ROS) ----
    def _registry(self):
        getter = getattr(self._navigation, "task_registry", None)
        if callable(getter):
            return getter()
        registry = getattr(self._navigation, "_nav", None)
        if registry is not None:
            return registry
        registries = getattr(self._navigation, "_task_registries", None)
        return registries.get("navigation") if isinstance(registries, dict) else None

    def _default_vehicle(self) -> str:
        ctx = getattr(self._navigation, "ctx", None)
        return str(getattr(ctx, "active_vehicle_id", "") or "")

    def _items(self):
        registry = self._registry()
        return list(registry.items()) if registry is not None else []

    @staticmethod
    def _snapshot(task):
        session = getattr(task, "session", None)
        try:
            snap = dict(session.snapshot()) if session is not None else {}
            active = getattr(task, "active", None)
            if callable(active):
                snap["motion_active"] = bool(active())
            return snap
        except Exception:
            # Fail closed: an unreadable navigation state is not evidence that
            # the car is idle.
            return None

    @staticmethod
    def _holding(task) -> bool:
        cruise = getattr(task, "cruise", None)
        try:
            return bool(cruise is not None and cruise.holding(SOURCE))
        except Exception:
            return False

    @staticmethod
    def _has_hold(task) -> bool:
        """Any source (red light, obstacle, meeting, AI...) currently owns a hold."""
        cruise = getattr(task, "cruise", None)
        try:
            return bool(cruise is not None and cruise.blocked)
        except Exception:
            return False

    def _task(self, vehicle_id: str):
        registry = self._registry()
        if registry is None:
            return None
        try:
            return registry.peek(vehicle_id)
        except Exception:
            return None

    def _inventory(self):
        if self._registry() is None:
            raise TakeoverError(503, "state_unavailable", "无法读取电脑端导航状态")
        items = self._items()
        default = self._default_vehicle()
        if default and all(str(vid) != default for vid, _ in items):
            task = self._task(default)
            if task is not None:
                items.append((default, task))
        vehicles = []
        for vid, task in items:
            snap = self._snapshot(task)
            if snap is None:
                raise TakeoverError(503, "state_unavailable", "无法读取电脑端导航状态")
            state = str(snap.get("goal_state") or "idle")
            vehicles.append({
                "id": str(vid),
                "available": bool(snap.get("connected") and snap.get("running")),
                "goal_state": state,
                "motion_active": bool(snap.get("motion_active")),
                # 红绿灯/障碍/会车待处理时，即使上一次快照还是 navigating 也拒绝接管。
                "holding": self._has_hold(task),
            })
        return vehicles, default

    def _public(self, state):
        now = self._clock()
        phase = str(state["phase"])
        remaining = 0
        if phase in ("canceling", "pausing", "active"):
            remaining = max(0, int(round((state["deadline"] - now) * 1000)))
        return {
            "takeover_id": state["id"],
            "plan_id": state["plan_id"],
            "status": phase,
            "phase": phase,
            "vehicle_id": state["vehicle_id"],
            "cruising": bool(state["cruising"]),
            "ttl_ms": state["ttl_ms"],
            "expires_in_ms": remaining,
            "error": state.get("reason", ""),
        }

    def _remember(self, state, phase: str):
        now = self._clock()
        with self._condition:
            state["phase"] = phase
            state["finished_at"] = now
            state["deadline"] = 0.0
            self._terminal[state["id"]] = state
            while len(self._terminal) > self._terminal_keep:
                self._terminal.popitem(last=False)
            if self._active is state:
                self._active = None
            self._condition.notify_all()
            return self._public(state)

    # ---- hold helpers -------------------------------------------------------
    @staticmethod
    def _request_hold(task):
        cruise = getattr(task, "cruise", None)
        if cruise is None:
            raise TakeoverError(503, "hold_unavailable", "巡航状态机不可用，无法安全接管")
        cruise.request(SOURCE, HOLD_REASON)

    @staticmethod
    def _release_hold(task):
        cruise = getattr(task, "cruise", None)
        if cruise is not None:
            try:
                cruise.release(SOURCE)
            except Exception:
                pass

    def _task_stopped(self, task) -> bool:
        """True only when the task snapshot is terminal and no motion remains."""
        snap = self._snapshot(task)
        if snap is None:
            return False
        state = str(snap.get("goal_state") or "idle")
        return bool(not snap.get("motion_active") and state in _ENDED_STATES)

    def _stopped_and_held(self, vehicle_id: str) -> bool:
        """True only after the PC route is terminal and no motion remains."""
        task = self._task(vehicle_id)
        if task is None or not self._holding(task):
            return False
        return self._task_stopped(task)

    def _interrupt_task(self, task) -> bool:
        """Cancel this task's current and queued navigation; keep our hold."""
        cancel = getattr(task, "cancel_for_takeover", None)
        if callable(cancel):
            try:
                return bool(cancel())
            except Exception:
                return False
        # Compatibility for test/alternate task implementations.
        session = getattr(task, "session", None)
        if session is None:
            return True
        try:
            return bool(session.request_cancel())
        except Exception:
            return False

    def _cancel_navigation(self, vehicle_id: str) -> bool:
        task = self._task(vehicle_id)
        if task is None:
            return True
        if self._task_stopped(task):
            self._release_hold(task)
            return True
        accepted = self._interrupt_task(task)
        # Acceptance only records a cancellation request. Keep the hold until
        # the owning UI heartbeat confirms terminal + no motion; otherwise a
        # delayed stop could race with a new PC launch.
        if accepted and self._task_stopped(task):
            self._release_hold(task)
            return True
        return False

    # ---- public lease operations -------------------------------------------
    def acquire(self, plan_id, ttl_ms=None):
        plan_id = _identifier(plan_id, "plan_id")
        ttl = _ttl_ms(ttl_ms)
        now = self._clock()
        with self._condition:
            active = self._active
            if active is not None:
                if active["plan_id"] == plan_id and active["phase"] in ("canceling", "pausing", "active"):
                    active["deadline"] = now + ttl / 1000.0
                    active["ttl_ms"] = ttl
                    self._condition.notify_all()
                    return self._public(active)
                raise TakeoverError(409, "takeover_busy", "电脑端已有其他 AI 接管正在执行")
            try:
                vehicles, default = self._inventory()
            except Exception as exc:
                raise TakeoverError(503, "state_unavailable", "无法读取电脑端导航状态") from exc
            active_cruises = [item for item in vehicles if item["motion_active"]]
            if len(active_cruises) > 1:
                raise TakeoverError(409, "multiple_cruising", "电脑端有多辆车同时在巡航，无法确定接管对象")
            cruising = bool(active_cruises)
            if cruising:
                target = active_cruises[0]
                if not target["available"]:
                    raise TakeoverError(409, "navigation_unavailable", "巡航车辆当前不可用，无法确认停车，请稍后再接管")
                vehicle_id = target["id"]
            else:
                vehicle_id = default
                if not _IDENTIFIER.fullmatch(vehicle_id):
                    raise TakeoverError(409, "no_vehicle", "电脑端没有可用的默认车辆")
            state = {
                "id": secrets.token_urlsafe(18), "plan_id": plan_id,
                "vehicle_id": vehicle_id, "cruising": cruising,
                "phase": "canceling",
                "deadline": now + ttl / 1000.0, "ttl_ms": ttl, "reason": "",
                "terminal_status": "aborted",
            }
            self._active = state
            self._condition.notify_all()
        task = self._task(vehicle_id)
        if task is None:
            if not cruising:
                # No navigation instance exists yet: there is no PC route to
                # cancel and the launch gate cannot move a car without one.
                with self._condition:
                    if self._active is state and state["phase"] == "canceling":
                        state["phase"] = "active"
                        self._condition.notify_all()
                        return self._public(state)
            with self._condition:
                if self._active is state:
                    self._active = None
            raise TakeoverError(503, "vehicle_missing", "找不到要接管的巡航任务")
        try:
            self._request_hold(task)
        except Exception as exc:
            with self._condition:
                if self._active is state:
                    self._active = None
            raise TakeoverError(503, "hold_unavailable", "无法锁定电脑端巡航状态，未授予接管租约") from exc
        # Cancel first, then wait for both "goal terminal" and "motion inactive".
        # A cancel request being accepted is not proof that the car has stopped.
        # An already-idle task has nothing to cancel; registering a pending
        # cancel for it could fire after release and abort a new PC route.
        if not self._task_stopped(task):
            self._interrupt_task(task)
        deadline = self._clock() + self._acquire_timeout
        while True:
            with self._condition:
                if self._active is not state or state["phase"] != "canceling":
                    return self._public(state)
            if self._stopped_and_held(vehicle_id):
                with self._condition:
                    if self._active is state and state["phase"] == "canceling":
                        state["phase"] = "active"
                        self._condition.notify_all()
                        return self._public(state)
            if self._clock() >= deadline:
                break
            self._sleep(0.03)
        # Never let Android move a car whose PC navigation was not confirmed stopped.
        reason = "等待电脑端取消导航并停车超时，已保持接管锁定"
        try:
            self._abandon(state["id"], reason, "aborted")
        except TakeoverError as exc:
            if exc.code != "cancel_unconfirmed":
                raise
        raise TakeoverError(504, "takeover_timeout", reason)

    def renew(self, takeover_id, ttl_ms=None):
        takeover_id = _identifier(takeover_id, "takeover_id")
        ttl = _ttl_ms(ttl_ms)
        with self._condition:
            state = self._active
            if state is None or state["id"] != takeover_id:
                if takeover_id in self._terminal:
                    raise TakeoverError(410, "takeover_ended", "接管已结束，需要重新获取")
                raise TakeoverError(404, "takeover_not_found", "找不到这笔接管")
            if state["phase"] not in ("canceling", "pausing", "active"):
                raise TakeoverError(409, "takeover_busy", "接管正在结束，不能续租")
            state["deadline"] = self._clock() + ttl / 1000.0
            state["ttl_ms"] = ttl
            self._condition.notify_all()
            return self._public(state)

    def release(self, takeover_id):
        takeover_id = _identifier(takeover_id, "takeover_id")
        with self._condition:
            state = self._active
            if state is None or state["id"] != takeover_id:
                past = self._terminal.get(takeover_id)
                if past is not None and past["phase"] == "released":
                    return self._public(past)
                if past is not None:
                    raise TakeoverError(410, "takeover_ended", "接管已结束；电脑端不会自动继续原巡航")
                raise TakeoverError(404, "takeover_not_found", "找不到这笔接管")
            if state["phase"] in ("aborting", "releasing"):
                raise TakeoverError(409, "takeover_closing", "接管正在结束")
            state["phase"] = "releasing"
            state["deadline"] = 0.0
            vehicle_id = state["vehicle_id"]
        task = self._task(vehicle_id)
        if task is not None:
            self._release_hold(task)
        # Returning permission never restarts the cancelled PC route: the
        # operator must click "开始导航" again on the desktop.
        return self._remember(state, "released")

    def _abandon(self, takeover_id, reason, status):
        with self._condition:
            state = self._active
            if state is None or state["id"] != takeover_id:
                past = self._terminal.get(takeover_id)
                if past is not None:
                    return self._public(past)
                raise TakeoverError(404, "takeover_not_found", "找不到这笔接管")
            if state["phase"] != "aborting":
                state["phase"] = "aborting"
                state["terminal_status"] = status
                state["reason"] = reason
            state["deadline"] = 0.0
            vehicle_id = state["vehicle_id"]
        cancelled = self._cancel_navigation(vehicle_id)
        if cancelled:
            return self._remember(state, str(state.get("terminal_status") or status))
        # No confirmation: keep the hold (safe stop) and retry from tick().
        with self._condition:
            state["retry_at"] = self._clock() + 0.5
        raise TakeoverError(503, "cancel_unconfirmed", "无法确认取消电脑端导航，已保持接管锁定")

    def abort(self, takeover_id, reason=None):
        takeover_id = _identifier(takeover_id, "takeover_id")
        text = str(reason or "Android 请求结束接管").strip()[:160] or "Android 请求结束接管"
        with self._condition:
            past = self._terminal.get(takeover_id)
            if self._active is None or self._active["id"] != takeover_id:
                if past is not None:
                    return self._public(past)
                raise TakeoverError(404, "takeover_not_found", "找不到这笔接管")
        return self._abandon(takeover_id, text, "aborted")

    def tick(self):
        now = self._clock()
        with self._condition:
            state = self._active
            if state is None:
                return
            phase = state["phase"]
            if phase in ("canceling", "pausing", "active"):
                if now < state["deadline"]:
                    return
                status, reason = "expired", "Android 接管租约超时，已取消电脑端导航并解除锁定"
            elif phase == "aborting":
                if now < float(state.get("retry_at", 0.0)):
                    return
                status, reason = str(state.get("terminal_status") or "aborted"), str(state.get("reason") or "结束接管")
            else:
                return
            takeover_id = state["id"]
        try:
            self._abandon(takeover_id, reason, status)
        except TakeoverError:
            pass

    def status(self):
        with self._condition:
            return {"active": self._public(self._active) if self._active is not None else None}

    def close(self):
        active = self.status().get("active")
        if active is not None:
            try:
                    self.abort(active["takeover_id"], "电脑端关闭接管插件")
            except TakeoverError:
                pass
        with self._condition:
            for _vid, task in self._items():
                self._release_hold(task)


class _ThreadingServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def _make_handler(controller, token):
    class Handler(BaseHTTPRequestHandler):
        server_version = "CarPilotTakeoverPlugin/1"
        sys_version = ""

        def log_message(self, format, *args):
            return

        def _send(self, status, payload):
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def _fail(self, status, code, message):
            self._send(status, {"ok": False, "code": code, "message": message})

        def _authorized(self):
            supplied = self.headers.get("Authorization", "")
            expected = "Bearer " + token
            if hmac.compare_digest(supplied.encode("utf-8"), expected.encode("utf-8")):
                return True
            self._fail(401, "unauthorized", "桥接令牌无效")
            return False

        def _body(self):
            try:
                length = int(self.headers.get("Content-Length", "-1"))
            except ValueError:
                length = -1
            if length < 0 or length > MAX_REQUEST_BYTES:
                self._fail(413, "payload_too_large", "请求体为空或过大")
                return None
            try:
                data = json.loads(self.rfile.read(length).decode("utf-8"))
            except (UnicodeError, json.JSONDecodeError):
                self._fail(400, "invalid_json", "请求体必须是 JSON 对象")
                return None
            if not isinstance(data, dict):
                self._fail(400, "invalid_json", "请求体必须是 JSON 对象")
                return None
            return data

        def do_GET(self):
            if not self._authorized():
                return
            if self.path.split("?", 1)[0] != "/v1/health":
                self._fail(404, "not_found", "未知接口")
                return
            self._send(200, {"ok": True, "service": "carpilot-takeover-plugin", "version": 1, **controller.status()})

        def do_POST(self):
            if not self._authorized():
                return
            path = self.path.split("?", 1)[0]
            data = self._body()
            if data is None:
                return
            try:
                if path == "/v1/takeover/acquire":
                    result = controller.acquire(data.get("plan_id"), data.get("ttl_ms"))
                elif path == "/v1/takeover/renew":
                    result = controller.renew(data.get("takeover_id"), data.get("ttl_ms"))
                elif path == "/v1/takeover/release":
                    result = controller.release(data.get("takeover_id"))
                elif path in ("/v1/takeover/abort", "/v1/takeover/cancel"):
                    result = controller.abort(data.get("takeover_id"), data.get("reason"))
                else:
                    self._fail(404, "not_found", "未知接口")
                    return
            except TakeoverError as exc:
                self._fail(exc.status, exc.code, exc.message)
                return
            except Exception:
                self._fail(500, "internal_error", "电脑端接管插件内部错误")
                return
            self._send(200, {"ok": True, "takeover": result})

    return Handler


class AiTakeoverHttpServer:
    def __init__(self, controller, *, token, host="127.0.0.1", port=7900, tick_interval=0.05):
        self.controller = controller
        self._server = _ThreadingServer((host, int(port)), _make_handler(controller, token))
        self._tick_interval = max(0.01, float(tick_interval))
        self._stop = threading.Event()
        self._thread = None

    @property
    def address(self):
        return self._server.server_address[:2]

    def start(self):
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="carpilot-takeover-plugin", daemon=True)
        self._thread.start()

    def _run(self):
        self._server.timeout = self._tick_interval
        while not self._stop.is_set():
            self._server.handle_request()
            self.controller.tick()

    def stop(self):
        self._stop.set()
        try:
            self._server.server_close()
        except Exception:
            pass
        thread = self._thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        self._thread = None


class AiTakeoverPlugin:
    def __init__(self, navigation, *, host, port, token):
        self.controller = AiTakeoverController(navigation)
        self.server = AiTakeoverHttpServer(self.controller, token=token, host=host, port=port)
        self.started = False

    @property
    def address(self):
        return self.server.address

    def start(self):
        if self.started:
            return
        self.server.start()
        self.started = True

    def close(self):
        try:
            if self.started:
                self.controller.close()
        finally:
            self.server.stop()
            self.started = False


def start_plugin(app) -> AiTakeoverPlugin | None:
    """Called by main.py.  Enabled by default for the internal lab network."""
    if os.environ.get("CARPILOT_TAKEOVER_ENABLED", "1").strip().lower() in _FALSE_VALUES:
        return None
    token = os.environ.get("CARPILOT_TAKEOVER_TOKEN", "").strip() or DEFAULT_TOKEN
    if len(token) < 16 or any(ord(ch) < 32 or ord(ch) > 126 for ch in token):
        app.log("AI 接管插件未启动：CARPILOT_TAKEOVER_TOKEN 需至少 16 位可打印 ASCII 字符。")
        return None
    host = os.environ.get("CARPILOT_TAKEOVER_HOST", DEFAULT_HOST).strip() or DEFAULT_HOST
    try:
        port = int(os.environ.get("CARPILOT_TAKEOVER_PORT", str(DEFAULT_PORT)))
        if not 0 <= port <= 65535:
            raise ValueError
    except ValueError:
        app.log("AI 接管插件未启动：CARPILOT_TAKEOVER_PORT 必须是 0–65535 的整数。")
        return None
    navigation = next((f for f in app.features if getattr(f, "key", "") == "navigation"), None)
    if navigation is None:
        app.log("AI 接管插件未启动：找不到导航功能。")
        return None
    plugin = AiTakeoverPlugin(navigation, host=host, port=port, token=token)
    try:
        plugin.start()
    except Exception as exc:
        app.log("AI 接管插件启动失败：%s" % exc)
        return None
    app.log("AI 接管插件已启用：%s:%d（Android 可协作接管巡航；CARPILOT_TAKEOVER_ENABLED=0 可关闭）。" % plugin.address)
    return plugin
