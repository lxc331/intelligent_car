"""3、4 号车巡航后端（app_3_4）的预留对接。

大屏只调用 app_1_2 的四车巡航入口；app_1_2 负责 1、2 号车，并把同一请求转发给
``app_1_2/data/settings.json`` 里 ``fleet_cruise.legacy_origin`` 配置的旧车后端。
旧车后端未配置时，3、4 号车回报「旧车巡航后端待接入」；配置后按下面的接口约定
转发，旧车后端只处理 3、4 号车：

- ``GET /api/fleet/cruise/state``：返回 ``{"ok": true, "state": "idle|starting|
  cruising|stopping", "speed": 0.25, "vehicles": [{number, vehicle_id, name, state,
  state_label, ready, started, reason, gate, loop}]}``；
- ``POST /api/fleet/cruise/start``：请求 ``{"request_id": "...", "speed": 0.25}``，
  202 受理 / 409 阻塞，返回 ``{"ok", "state", "request_id", "reason", "speed",
  "vehicles": [...]}``，每车 ``accepted`` 标记本次是否受理；
- ``POST /api/fleet/cruise/stop``：请求 ``{}``，返回 ``{"ok", "state", "reason",
  "vehicles": [...]}``。

本模块只做 HTTP 转发与字段规整，不持有车辆状态；3、4 号车的实际控制由旧车后端
负责。旧车后端还没接入时，``LegacyCruiseClient.configured`` 为假，所有调用直接
返回「旧车巡航后端待接入」。
"""

from __future__ import annotations

import json
import math
import time
import urllib.error
import urllib.request
from urllib.parse import urlsplit

LEGACY_NUMBERS = (3, 4)
LEGACY_REASON = "旧车巡航后端待接入"
STATE_LABELS = {
    "idle": "待机",
    "connecting": "连接车端",
    "starting": "启动导航",
    "localizing": "定位标定",
    "launching": "下发路线",
    "cruising": "巡航中",
    "stopping": "正在停止",
    "stopped": "已停止",
    "failed": "启动失败",
}
VEHICLE_STATES = frozenset(STATE_LABELS)
STARTING_STATES = frozenset(("connecting", "starting", "localizing", "launching"))
OVERALL_STATES = ("idle", "starting", "cruising", "stopping")

# 本机旧车后端不走系统代理，避免代理设置把 127.0.0.1 的请求带偏。
_DIRECT = urllib.request.build_opener(urllib.request.ProxyHandler({}))
_DEFAULT = urllib.request.build_opener()


class LegacyCruiseError(RuntimeError):
    """旧车巡航后端不可用或返回了无法识别的结果；文本直接用作界面提示。"""


def normalize_origin(value):
    """只接受纯 HTTP(S) 来源（无账号、路径、查询和片段），否则返回 None。"""
    text = str(value or "").strip()
    if not text:
        return None
    try:
        parsed = urlsplit(text)
        port = parsed.port
    except ValueError:
        return None
    if (parsed.scheme not in ("http", "https") or not parsed.hostname
            or parsed.username or parsed.password
            or parsed.path not in ("", "/") or parsed.query or parsed.fragment):
        return None
    host = parsed.hostname
    if ":" in host and not host.startswith("["):
        host = "[%s]" % host
    return "%s://%s%s" % (parsed.scheme, host, ":%d" % port if port else "")


def legacy_entries(reason=LEGACY_REASON):
    """3、4 号车未接入或旧车后端不可用时的占位条目。"""
    return [{
        "number": number,
        "vehicle_id": None,
        "name": "%d 号车" % number,
        "state": "idle",
        "state_label": STATE_LABELS["idle"],
        "ready": False,
        "started": False,
        "reason": reason,
        "gate": None,
        "loop": None,
    } for number in LEGACY_NUMBERS]


def legacy_vehicles(payload, *, start_report=False):
    """从旧车后端的返回里取出 3、4 号车，缺失的车辆补占位条目。"""
    raw_by_number = {}
    items = payload.get("vehicles") if isinstance(payload, dict) else None
    for item in items if isinstance(items, list) else []:
        if not isinstance(item, dict):
            continue
        try:
            number = int(item.get("number"))
        except (TypeError, ValueError):
            continue
        if number in LEGACY_NUMBERS and number not in raw_by_number:
            raw_by_number[number] = item
    placeholders = {item["number"]: item for item in legacy_entries()}
    entries = []
    for number in LEGACY_NUMBERS:
        raw = raw_by_number.get(number)
        if raw is None:
            entry = dict(placeholders[number])
            entry["reason"] = "旧车巡航后端未返回 %d 号车状态" % number
        else:
            state = str(raw.get("state") or "idle")
            if state not in VEHICLE_STATES:
                state = "idle"
            entry = {
                "number": number,
                "vehicle_id": raw.get("vehicle_id"),
                "name": str(raw.get("name") or "%d 号车" % number),
                "state": state,
                "state_label": str(raw.get("state_label") or STATE_LABELS.get(state, state)),
                "ready": bool(raw.get("ready")),
                "started": bool(raw.get("started", state == "cruising")),
                "reason": str(raw.get("reason") or ""),
                "gate": raw.get("gate") if isinstance(raw.get("gate"), dict) else None,
                "loop": raw.get("loop") if isinstance(raw.get("loop"), dict) else None,
            }
        if start_report:
            entry["accepted"] = bool(raw.get("accepted")) if raw is not None else False
        entries.append(entry)
    return entries


def legacy_overall(payload, entries):
    """旧车后端的整体状态；缺省时按 3、4 号车状态推出。"""
    state = str(payload.get("state") or "") if isinstance(payload, dict) else ""
    if state in OVERALL_STATES:
        return state
    states = [item["state"] for item in entries]
    if any(value == "stopping" for value in states):
        return "stopping"
    if any(value in STARTING_STATES for value in states):
        return "starting"
    if any(value == "cruising" for value in states):
        return "cruising"
    return "idle"


def legacy_speed(payload):
    """旧车后端上报的速度（仅用于状态展示，非法值忽略）。"""
    try:
        value = float(payload.get("speed"))
    except (TypeError, ValueError, AttributeError):
        return None
    return value if math.isfinite(value) and 0.0 < value <= 1.0 else None


class LegacyCruiseClient:
    """转发给旧车后端（app_3_4）的 HTTP 客户端。"""

    def __init__(self, origin, *, timeout=1.2, action_timeout=4.5,
                 failure_ttl=3.0, log=None):
        raw = str(origin or "").strip()
        self.origin = normalize_origin(raw)
        self.invalid = bool(raw) and self.origin is None
        self._timeout = timeout
        self._action_timeout = action_timeout
        self._failure_ttl = failure_ttl
        self._failure = None
        self._log = log or (lambda text: None)
        if self.invalid:
            self._log("旧车巡航后端地址无效（需为 http://主机:端口）：%s" % raw)

    @property
    def configured(self):
        return bool(self.origin)

    # -- 对外接口 ---------------------------------------------------------
    def state(self):
        if not self.configured:
            return None
        now = time.monotonic()
        if self._failure and now - self._failure[0] < self._failure_ttl:
            raise LegacyCruiseError(self._failure[1])
        try:
            status, data = self._request("GET", "/api/fleet/cruise/state", timeout=self._timeout)
            if status != 200 or not data.get("ok"):
                reason = str(data.get("reason") or ("HTTP %d" % status))
                raise LegacyCruiseError("旧车巡航后端不可用：%s" % reason)
        except LegacyCruiseError as exc:
            self._failure = (now, str(exc))
            raise
        self._failure = None
        return data

    def start(self, request_id, speed):
        if not self.configured:
            return None
        status, data = self._request(
            "POST", "/api/fleet/cruise/start",
            {"request_id": request_id, "speed": float(speed)},
            timeout=self._action_timeout,
        )
        if status not in (200, 202, 409):
            reason = str(data.get("reason") or ("HTTP %d" % status))
            raise LegacyCruiseError("旧车巡航后端未受理启动：%s" % reason)
        return data

    def stop(self):
        if not self.configured:
            return None
        status, data = self._request(
            "POST", "/api/fleet/cruise/stop", {}, timeout=self._action_timeout,
        )
        if status != 200 or not data.get("ok"):
            reason = str(data.get("reason") or ("HTTP %d" % status))
            raise LegacyCruiseError("旧车巡航后端未受理停止：%s" % reason)
        return data

    # -- HTTP -------------------------------------------------------------
    def _request(self, method, path, payload=None, timeout=None):
        data = None
        headers = {"Accept": "application/json"}
        if payload is not None:
            data = json.dumps(payload).encode("utf-8")
            headers["Content-Type"] = "application/json"
        request = urllib.request.Request(self.origin + path, data=data, headers=headers, method=method)
        opener = _DIRECT if _is_loopback(self.origin) else _DEFAULT
        try:
            with opener.open(request, timeout=timeout or self._timeout) as response:
                status = response.status
                body = response.read(1024 * 1024)
        except urllib.error.HTTPError as exc:
            status = exc.code
            try:
                body = exc.read(1024 * 1024)
            except Exception:
                body = b""
            if status == 404:
                raise LegacyCruiseError("旧车巡航后端未提供巡航接口") from None
            parsed = _decode(body)
            if isinstance(parsed, dict):
                return status, parsed
            raise LegacyCruiseError("旧车巡航后端返回异常（HTTP %d）" % status) from None
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            reason = getattr(exc, "reason", exc)
            detail = str(reason).strip() or type(exc).__name__
            raise LegacyCruiseError("旧车巡航后端未连接：%s" % detail[-160:]) from None
        parsed = _decode(body)
        if not isinstance(parsed, dict):
            raise LegacyCruiseError("旧车巡航后端返回格式不正确")
        return status, parsed


def _decode(body):
    try:
        return json.loads(body.decode("utf-8"))
    except (UnicodeDecodeError, ValueError):
        return None


def _is_loopback(origin):
    host = (urlsplit(origin).hostname or "").lower()
    return host in ("127.0.0.1", "localhost", "::1")
