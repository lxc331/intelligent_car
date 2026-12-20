# -*- coding: utf-8 -*-
"""rosbridge 客户端：把 WebSocket 上的 JSON 协议封装成好用的对象。

对外提供三件事：
    publish(topic, msg)          发布话题（控制舵机就走这条）
    subscribe(topic, throttle)   订阅话题（里程计、电池走这条）
    call_service(srv, args)      调服务（查节点列表走这条）

内部单线程 while True，断线自动重连，状态变化通过 on_status 回调告诉 UI。
"""

import json
import threading
import time

from app_1_2.core.ws import WebSocket


class RosBridge:
    RETRY_SECONDS = 3
    # 刚启动/刚断线时用更短的等待节奏：车端业务服务开机后约 60~90 秒才就绪，
    # 3 秒退避叠加 6 秒连接超时会让"服务刚起来"到"界面连上"之间空转十几秒。
    FAST_RETRY_SECONDS = 1.0
    FAST_RETRY_ATTEMPTS = 20
    # 局域网内握手远用不到 6 秒；短超时让失败尝试尽快进入下一次重试。
    CONNECT_TIMEOUT = 2.5
    HEARTBEAT_SECONDS = 4
    DEAD_SECONDS = 12
    WATCHDOG_SECONDS = 1
    def __init__(self, host, port=9090, on_message=None, on_status=None, log=None,
                 connection_guard=None, label=None):
        self.host = host
        self.port = port
        # 多车并行时用来区分线程/日志/指标；缺省退化成地址。
        self.label = str(label or host)
        self.on_message = on_message or (lambda topic, msg: None)
        self.on_status = on_status or (lambda connected, detail="": None)
        self.log = log or (lambda text: None)
        self.connection_guard = connection_guard

        self._ws = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._connected = False
        self._thread = None
        self._subs = {}          # topic -> throttle_ms
        self._sub_types = {}     # topic -> explicit type, usable before publishers start
        self._pub_types = {}     # topic -> 已声明的发布类型，重连后补发
        self._svc_waiters = {}   # id -> callback
        self._svc_seq = 0

        # 连接质量指标：多车界面需要回答"哪台车多久没消息了"。
        # 只由接收线程写、任意线程读，统一走 _stats_lock。
        self._stats_lock = threading.Lock()
        self._messages = 0               # 收到的 publish 消息总数
        self._topics = {}                # topic -> 收到条数
        self._last_message_at = 0.0
        self._connected_since = 0.0
        self._connect_count = 0          # 成功建立的连接次数（含首次）
        # 重试节奏与看门狗：_attempts 记录「连续失败次数」，_last_attempt_at 供
        # 上层判断这条连接线程是还在努力、还是已经卡死需要重建。
        self._attempts = 0
        self._last_attempt_at = 0.0
        self._last_failure_text = ""

    # ---------- 对外接口 ----------
    @property
    def connected(self):
        return self._connected

    def stats(self):
        """当前连接质量快照；供 UI/诊断读取，不阻塞接收线程。"""
        now = time.monotonic()
        with self._stats_lock:
            last = self._last_message_at
            since = self._connected_since
            return {
                "label": self.label,
                "host": self.host,
                "port": self.port,
                "connected": self._connected,
                "connected_for": (now - since) if since else 0.0,
                "last_message_age": (now - last) if last else None,
                "messages": self._messages,
                "topics": dict(self._topics),
                "reconnects": max(0, self._connect_count - 1),
            }

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run,
                                        name="rosbridge:%s" % self.label, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._close()
        # 让调用方（切车/退出）能确认线程真的退出了，避免多车时线程堆积。
        thread = self._thread
        if (thread is not None and thread.is_alive()
                and thread is not threading.current_thread()):
            thread.join(timeout=2.0)

    def publish(self, topic, msg):
        return self._send({"op": "publish", "topic": topic, "msg": msg})

    def advertise(self, topic, message_type):
        """先声明话题类型，再 publish。

        ``/lcd_display/emotion`` 这类话题只有订阅者、没有发布者，rosbridge
        不一定能从图里推断出类型；显式 advertise 一次更稳。声明过的类型会
        在重连后自动补发，避免断线重连后第一次发布丢失。
        """
        if not topic or not message_type:
            return False
        self._pub_types[topic] = message_type
        return self._send({"op": "advertise", "topic": topic, "type": message_type})

    def subscribe(self, topic, throttle_ms=0, *, message_type=None):
        self._subs[topic] = throttle_ms
        if message_type is not None:
            self._sub_types[topic] = message_type
        return self._send(self._subscription_payload(topic, throttle_ms))

    def unsubscribe(self, topic):
        """退订一个话题：立刻发 unsubscribe，重连时也不再补发它。"""
        self._subs.pop(topic, None)
        self._sub_types.pop(topic, None)
        return self._send({"op": "unsubscribe", "topic": topic})

    def clear_subscriptions(self):
        """清空订阅表；连接即将关闭时用，不再逐个发 unsubscribe。"""
        self._subs.clear()
        self._sub_types.clear()
        self._pub_types.clear()

    def _subscription_payload(self, topic, throttle_ms):
        payload = {"op": "subscribe", "topic": topic}
        if throttle_ms:
            payload["throttle_rate"] = throttle_ms
        if topic in self._sub_types:
            payload["type"] = self._sub_types[topic]
        return payload

    def call_service(self, service, args=None, callback=None):
        self._svc_seq += 1
        sid = "srv-%d" % self._svc_seq
        if callback:
            self._svc_waiters[sid] = (time.monotonic(), callback)
        sent = self._send({"op": "call_service", "id": sid, "service": service,
                           "args": args or {}})
        if not sent:
            self._svc_waiters.pop(sid, None)
        for key, (created, _) in list(self._svc_waiters.items()):
            if time.monotonic() - created > 15:
                self._svc_waiters.pop(key, None)
        return sent

    # ---------- 内部 ----------
    def _send(self, obj):
        with self._lock:
            if not self._ws or not self._connected or self._stop.is_set():
                return False
            try:
                self._ws.send_text(json.dumps(obj))
                return True
            except Exception:
                return False

    def _close(self):
        with self._lock:
            if self._ws:
                self._ws.close()
            self._ws = None
        self._svc_waiters.clear()
        if self._connected:
            self._connected = False
            self.on_status(False, "连接已断开")

    def _set_connected(self, value, detail=""):
        if self._connected != value:
            self._connected = value
            if value:
                with self._stats_lock:
                    self._connect_count += 1
                    self._connected_since = time.monotonic()
            else:
                with self._stats_lock:
                    self._connected_since = 0.0
            self.on_status(value, detail)

    def _run(self):
        while not self._stop.is_set():
            heartbeat_done = threading.Event()
            self._attempts += 1
            self._last_attempt_at = time.monotonic()
            connected_ok = False
            try:
                if self.connection_guard:
                    self.connection_guard()
                ws = WebSocket(self.host, self.port, timeout=self.CONNECT_TIMEOUT)
                with self._lock:
                    if self._stop.is_set():
                        ws.close()
                        return
                    self._ws = ws
                connected_ok = True
                self._attempts = 0
                self._set_connected(True, "ws://%s:%d" % (self.host, self.port))
                self.log("已连接 rosbridge ws://%s:%d" % (self.host, self.port))
                # 重连后把之前的订阅补回来
                for topic, throttle in list(self._subs.items()):
                    ws.send_text(json.dumps(self._subscription_payload(topic, throttle)))
                for topic, message_type in list(self._pub_types.items()):
                    ws.send_text(json.dumps({"op": "advertise", "topic": topic,
                                             "type": message_type}))
                ws.sock.settimeout(None)
                threading.Thread(target=self._heartbeat, args=(ws, heartbeat_done),
                                 name="ros-heartbeat:%s" % self.label, daemon=True).start()
                while not self._stop.is_set():
                    raw = ws.recv_text()
                    if raw:
                        self._dispatch(raw)
            except Exception as exc:
                self._set_connected(False, str(exc))
                if not self._stop.is_set():
                    self._log_failure(exc, connected_ok)
            finally:
                heartbeat_done.set()
                self._close()
            self._stop.wait(self.retry_delay(connected_ok))

    def _log_failure(self, exc, was_connected=False):
        """失败日志要节流：一台离线车按 1 秒节奏重试会把日志面板刷满。"""
        text = str(exc)
        first = self._attempts <= 1
        changed = text != self._last_failure_text
        self._last_failure_text = text
        if not (first or changed or self._attempts % 10 == 0):
            return
        self.log("rosbridge 连接失败：%s，%s后重试（第 %d 次）"
                 % (exc, self.retry_delay_text(was_connected), self._attempts))

    def retry_delay(self, was_connected=False):
        """连续失败时先快后慢；刚断线的重试用正常间隔，避免抖动时刷屏。

        ``min`` 是给测试留的：把 ``RETRY_SECONDS`` 调小之后，快节奏也要跟着
        变小，否则"连接恢复"的用例会白等。
        """
        if was_connected:
            return self.RETRY_SECONDS
        if self._attempts <= self.FAST_RETRY_ATTEMPTS:
            return min(self.FAST_RETRY_SECONDS, self.RETRY_SECONDS)
        return self.RETRY_SECONDS

    def retry_delay_text(self, was_connected=False):
        delay = self.retry_delay(was_connected)
        return ("%.0f 秒" % delay) if delay >= 1 else ("%.1f 秒" % delay)

    def stalled(self, seconds=12.0):
        """连接线程是否已经不再努力（死了或长时间没有发起新尝试）。

        正常情况下线程每轮都会更新 _last_attempt_at，所以这里为真只可能是
        线程异常退出、或卡在某个不返回的调用里，需要上层重建。
        """
        thread = self._thread
        if thread is not None and not thread.is_alive():
            return True
        last = self._last_attempt_at
        return bool(last) and (time.monotonic() - last) > seconds

    def restart(self):
        """强制重建连接线程；供看门狗和"点一下车就重连"使用。

        ``stop()`` 会等服务线程退出（最多 2 秒），因此调用方应在后台线程里
        调用，或接受这次短暂等待。
        """
        self.stop()
        self.start()

    def _heartbeat(self, ws, done):
        """有线拔插/断电可能不产生 TCP EOF，用 ping/pong 检测失活。"""
        last_ping = 0.0
        while not done.wait(self.WATCHDOG_SECONDS) and not self._stop.is_set():
            now = time.monotonic()
            if now - ws.last_received > self.DEAD_SECONDS:
                ws.close()
                return
            if now - last_ping >= self.HEARTBEAT_SECONDS:
                try:
                    if self.connection_guard:
                        self.connection_guard()
                    ws.ping()
                    last_ping = now
                except Exception:
                    ws.close()
                    return

    def _dispatch(self, raw):
        try:
            data = json.loads(raw)
        except Exception:
            return
        op = data.get("op")
        if op == "publish":
            topic = data.get("topic", "")
            with self._stats_lock:
                self._messages += 1
                self._topics[topic] = self._topics.get(topic, 0) + 1
                self._last_message_at = time.monotonic()
            try:
                self.on_message(topic, data.get("msg"))
            except Exception as exc:
                # 单条消息的处理异常不能拖垮整条连接：否则一台车上的一个坏消息
                # 会让它陷入"断开-重连"循环，还会连带影响同车的其他话题。
                self.log("处理 %s 上的消息失败：%s" % (topic or "未知话题", exc))
        elif op == "service_response":
            waiter = self._svc_waiters.pop(data.get("id"), None)
            if waiter:
                try:
                    _, cb = waiter
                    cb(data.get("values", {}), data.get("result"))
                except Exception:
                    pass
        elif op == "status":
            level = data.get("level")
            if level in ("error", "warning"):
                self.log("rosbridge 提示：%s" % data.get("msg"))
