# -*- coding: utf-8 -*-
"""会话注册表：多台车的容器与并行准入规则。

为什么需要单独一层：连接对象、状态、指令都要按车隔离，而"哪台车能被
同时连上"是一条**业务规则**（当前只允许 STA 局域网）。把规则放在注册表
里，界面和以后的脚本入口都必须经过同一道检查，不会出现"界面拦了、别处
绕过去"的情况。
"""

import threading

# 多车并行只允许 STA：AP 热点模式下两台车的地址都是 192.168.149.1，
# 电脑一次只能连一个热点，物理上不可能并行。要放开有线，改这一行即可。
MULTI_VEHICLE_TRANSPORTS = frozenset({"sta"})


def can_parallel(sessions, candidate):
    """判断能否把 ``candidate`` 加入已有会话集合。

    返回 ``(True, "")`` 或 ``(False, 原因)``。原因直接给用户看，所以要写
    成人话，并且指出是哪台车冲突。
    """
    existing = list(sessions or ())
    if not existing:
        return True, ""
    if candidate.transport not in MULTI_VEHICLE_TRANSPORTS:
        return False, ("多车模式仅支持 STA 局域网：%s 当前是「%s」。"
                       "AP 热点下两台车地址都是 192.168.149.1，无法同时连接。"
                       % (candidate.name, candidate.transport))
    for session in existing:
        if session.transport not in MULTI_VEHICLE_TRANSPORTS:
            return False, ("已有车辆 %s 使用「%s」接入，多车模式要求全部为 STA。"
                           % (session.name, session.transport))
        if session.id == candidate.id:
            return False, "车辆 %s 已经在连接列表中" % candidate.id
        if session.host == candidate.host:
            return False, ("地址 %s 已被 %s 占用，两台车不能使用同一地址"
                           % (candidate.host, session.name))
        if (session.sta_ssid and candidate.sta_ssid
                and session.sta_ssid != candidate.sta_ssid):
            return False, ("两车所在 Wi-Fi 不同（%s / %s），电脑无法同时连接"
                           % (session.sta_ssid, candidate.sta_ssid))
    return True, ""


class VehicleRegistry:
    """按 ``session.id`` 管理所有车；``active`` 只表示界面当前指向谁。"""

    def __init__(self, log=None):
        self.log = log or (lambda text: None)
        self._sessions = {}
        self._active_id = ""
        self._lock = threading.RLock()

    # ---------------------------------------------------------------- 增删查
    def add(self, session, start=False):
        with self._lock:
            ok, reason = can_parallel(self._sessions.values(), session)
            if not ok:
                raise ValueError(reason)
            self._sessions[session.id] = session
            if not self._active_id:
                self._active_id = session.id
        if start:
            session.start()
        self.log("加入车辆：%s（%s）" % (session.name, session.host))
        return session

    def remove(self, session_id, stop=True):
        with self._lock:
            session = self._sessions.pop(session_id, None)
            if session is None:
                return False
            if self._active_id == session_id:
                self._active_id = next(iter(self._sessions), "")
        if stop:
            # 连接还在时先显式 unsubscribe 功能话题，再断开；否则旧 bridge
            # 重连时会把 /map、/tf、/scan_raw 一直补发下去。
            clear = getattr(session, "clear_feature_subscriptions", None)
            if callable(clear):
                clear()
            session.stop()
        self.log("移除车辆：%s" % session.name)
        return True

    def get(self, session_id):
        with self._lock:
            return self._sessions.get(session_id)

    def all(self):
        with self._lock:
            return list(self._sessions.values())

    def ids(self):
        with self._lock:
            return list(self._sessions)

    def __len__(self):
        with self._lock:
            return len(self._sessions)

    # ---------------------------------------------------------------- active
    @property
    def active_id(self):
        with self._lock:
            return self._active_id

    def set_active(self, session_id):
        with self._lock:
            if session_id and session_id not in self._sessions:
                raise ValueError("没有这台车的会话：%s" % session_id)
            self._active_id = session_id or ""
            return self._active_id

    @property
    def active(self):
        with self._lock:
            return self._sessions.get(self._active_id)

    # ---------------------------------------------------------------- 批量
    def snapshots(self):
        """所有车的状态快照，按注册顺序；界面每帧读它即可。"""
        with self._lock:
            sessions = list(self._sessions.values())
        return [session.snapshot() for session in sessions]

    def stop_all(self):
        with self._lock:
            sessions = list(self._sessions.values())
        for session in sessions:
            try:
                session.stop()
            except Exception as exc:
                self.log("停止 %s 失败：%s" % (session.name, exc))

    def publish_twist(self, session_id, vx=0.0, vy=0.0, wz=0.0, quiet=False):
        """向指定车下发；找不到就返回 False，绝不回退到 active。"""
        session = self.get(session_id)
        if session is None:
            self.log("没有这台车的会话：%s" % session_id)
            return False
        return session.publish_twist(vx, vy, wz, quiet=quiet)
