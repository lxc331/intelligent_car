# -*- coding: utf-8 -*-
"""后端运行日志统一出口：同时写控制台（带时间戳、立即 flush）并保留环形缓冲。

命令行窗口（``启动大屏.bat`` → ``tools/start_dashboard.py``）即使复用了已经在后台运行的
后端，也可以通过 ``GET /api/logs?since=<seq>`` 把这里的日志实时拉过去打印，不会丢行。
"""
from __future__ import annotations

import sys
import threading
import time
from collections import deque


class RunLog:
    """多线程安全的日志收集与广播器（每条带单调递增 ``seq``）。"""

    def __init__(self, capacity=5000, stream=None, err_stream=None, wall_clock=time.time):
        self._lock = threading.Lock()
        self._entries = deque(maxlen=int(capacity))
        self._seq = 0
        self._stream = stream
        self._err_stream = err_stream
        self._wall_clock = wall_clock

    def emit(self, text, level="INFO"):
        text = str(text if text is not None else "").rstrip("\r\n")
        if not text:
            return 0
        level = str(level or "INFO").upper()
        now = self._wall_clock()
        written = []
        with self._lock:
            for part in text.splitlines():
                self._seq += 1
                entry = {
                    "seq": self._seq,
                    "time": time.strftime("%H:%M:%S", time.localtime(now)),
                    "ts": now,
                    "level": level,
                    "text": part,
                }
                self._entries.append(entry)
                written.append(entry)
        for entry in written:
            tag = {"INFO": "", "WARN": "[警告] ", "ERROR": "[错误] "}.get(entry["level"], "[%s] " % entry["level"])
            line = "[%s] %s%s" % (entry["time"], tag, entry["text"])
            if self._stream is not None or self._err_stream is not None:
                stream = self._err_stream if entry["level"] == "ERROR" else self._stream
            else:
                stream = sys.stderr if entry["level"] == "ERROR" else sys.stdout
            if stream is None:
                stream = sys.stdout
            try:
                print(line, file=stream, flush=True)
            except Exception:
                pass
        return written[-1]["seq"] if written else 0

    def info(self, text):
        return self.emit(text, "INFO")

    def warn(self, text):
        return self.emit(text, "WARN")

    def error(self, text):
        return self.emit(text, "ERROR")

    @property
    def latest_seq(self):
        with self._lock:
            return self._seq

    def query(self, since=0, limit=500):
        """返回 ``{"latest", "entries", "truncated"}``。

        ``since >= 0`` 返回 ``seq > since`` 的增量日志；``since < 0`` 表示取最近 ``-since`` 条。
        ``truncated=True`` 表示缓冲中更早的日志已被覆盖，调用方已跳过部分历史。
        """
        try:
            limit = max(1, min(2000, int(limit)))
        except (TypeError, ValueError):
            limit = 500
        try:
            seq = int(since)
        except (TypeError, ValueError):
            seq = 0
        with self._lock:
            latest = self._seq
            if seq < 0:
                items = list(self._entries)[seq:][:limit]
                return {"latest": latest, "entries": [dict(item) for item in items], "truncated": False}
            oldest = self._entries[0]["seq"] if self._entries else self._seq + 1
            truncated = bool(self._entries and seq + 1 < oldest)
            items = [dict(item) for item in self._entries if item["seq"] > seq][:limit]
            return {"latest": latest, "entries": items, "truncated": truncated}
