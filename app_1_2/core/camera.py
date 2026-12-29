# -*- coding: utf-8 -*-
"""摄像头拉流：从车上 web_video_server 抓 MJPEG / PNG 连续流。

两种模式：
    jpeg —— 需要 Pillow 解码（画质好、带宽约 4~6 Mbps、约 10 fps）
    png  —— 用 Tk 自带解码，零依赖（带宽约 20 Mbps、约 7 fps）

JPEG 模式默认带 quality=75：车端 q95 每帧约 138 KB，q75 约减半，
画面在 480 宽下看不出差别；改成 0 则退回服务端默认值。

线程只负责"拆帧 + 计数 + 可选落盘"，解码交给 UI 主线程，避免 Tk 跨线程崩溃。
"""

import os
import queue
import struct
import threading
import time
import urllib.parse
import urllib.request

JPEG_SOI = b"\xff\xd8"
JPEG_EOI = b"\xff\xd9"
PNG_SIG = b"\x89PNG\r\n\x1a\n"

# web_video_server 的 quality 默认 95；降到 75 时车端 JPEG 编码负担和空口占用
# 都明显下降，画面细节在 480 宽下几乎看不出差别。
DEFAULT_QUALITY = 75


def normalize_quality(value):
    """把配置里的质量值收敛成 0（不追加参数）或 1-100。"""
    try:
        quality = int(value or 0)
    except (TypeError, ValueError, OverflowError):
        return 0
    if quality <= 0:
        return 0
    return max(1, min(100, quality))


def parse_size(payload, mode):
    """不依赖 Pillow，直接从文件头读分辨率。"""
    try:
        if mode == "png":
            if len(payload) > 24 and payload[:8] == PNG_SIG:
                w, h = struct.unpack(">II", payload[16:24])
                return int(w), int(h)
            return None
        # JPEG: 逐段找 SOF0/SOF2
        i = 2
        n = len(payload)
        while i < n - 9:
            if payload[i] != 0xFF:
                i += 1
                continue
            marker = payload[i + 1]
            if marker in (0xC0, 0xC1, 0xC2):
                h, w = struct.unpack(">HH", payload[i + 5:i + 9])
                return int(w), int(h)
            if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
                i += 2
                continue
            seg_len = struct.unpack(">H", payload[i + 2:i + 4])[0]
            i += 2 + seg_len
        return None
    except Exception:
        return None


class CameraStream(threading.Thread):
    RETRY_SECONDS = 3
    def __init__(self, host, http_port, topic, mode, frame_q, log=None, connection_guard=None,
                 frame_handler=None, width=0, quality=DEFAULT_QUALITY):
        super().__init__(daemon=True, name="camera")
        self.host = host
        self.http_port = http_port
        self.topic = topic
        self.mode = mode
        # 画面宽度（像素）；0 表示不缩放，直接用相机原始分辨率。
        # web_video_server 支持 width/-1 的组合：只给宽度，高度按原始比例算。
        self.width = max(0, int(width or 0))
        # JPEG 质量（1-100）；0 表示不追加该参数，用服务端默认值。
        # 只在 jpeg 模式生效：png 是无损格式，没有质量档位。
        self.quality = normalize_quality(quality)
        self.frame_q = frame_q
        self.log = log or (lambda text: None)
        self.connection_guard = connection_guard
        self.frame_handler = frame_handler

        self.url = "http://%s:%d/stream?topic=%s&type=%s" % (
            host, http_port, topic, "mjpeg" if mode == "jpeg" else "png")
        if self.mode == "jpeg" and self.quality:
            self.url += "&quality=%d" % self.quality
        if self.width:
            self.url += "&width=%d&height=-1" % self.width

        self._halt = threading.Event()
        self._resp = None
        self._rec_fp = None
        self._rec_dir = None
        self._rec_count = 0
        self._lock = threading.Lock()

        self.frames = 0
        self.bytes = 0
        self.t0 = time.time()
        self.size = None
        self.last_error = None
        self.connected = False
        self.last_frame_at = 0.0

    # ---------- 统计 ----------
    def set_frame_handler(self, handler):
        """运行中替换帧处理器：只改“谁消费这一帧”，不重建视频连接。

        红绿灯联锁按车切换 handler 时如果走重建，会让显示中的每一路画面
        黑屏重连（“全部车”模式下尤其明显）。接收线程只读该属性，UI 线程
        整体赋值在 CPython 下是原子的，不需要加锁。
        """
        self.frame_handler = handler

    def fps(self):
        dt = time.time() - self.t0
        return self.frames / dt if dt > 0 else 0.0

    def mbps(self):
        dt = time.time() - self.t0
        return (self.bytes * 8 / 1e6) / dt if dt > 0 else 0.0

    # ---------- 录制 ----------
    def start_record(self, outdir):
        os.makedirs(outdir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        with self._lock:
            if self._rec_dir is not None:
                return self._rec_dir
            if self.mode == "jpeg":
                path = os.path.join(outdir, "预览录像_%s.mjpg" % stamp)
                self._rec_fp = open(path, "wb")
                self._rec_dir = path
            else:
                self._rec_dir = os.path.join(outdir, "帧序列_%s" % stamp)
                os.makedirs(self._rec_dir, exist_ok=True)
                self._rec_count = 0
        return self._rec_dir

    def stop_record(self):
        with self._lock:
            path = self._rec_dir
            if self._rec_fp:
                try:
                    self._rec_fp.close()
                except Exception:
                    pass
            self._rec_fp = None
            self._rec_dir = None
        return path

    @property
    def recording(self):
        return self._rec_dir is not None

    @property
    def record_path(self):
        """Current PC recording identity, for features which share this stream."""
        with self._lock:
            return self._rec_dir

    # ---------- 主循环 ----------
    # 视频服务返回 200 只代表"HTTP 连上了"，不代表话题有图像。只有真正切出
    # 第一帧才算连上，否则界面会一边显示"已连接"一边黑屏——这在车端相机节点
    # 没启动时最容易误判。
    NO_DATA_SECONDS = 6.

    def run(self):
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        while not self._halt.is_set():
            try:
                if self.connection_guard:
                    self.connection_guard()
                req = urllib.request.Request(self.url, headers={"User-Agent": "carapp"})
                response = opener.open(req, timeout=8)
                self._resp = response
                if self._halt.is_set():
                    break
                self.log("视频服务已响应 %s，等待图像…" % self.url)
                self.frames = self.bytes = 0
                self.t0 = time.time()
                self.size = None
                buf = bytearray()
                checked = time.monotonic()
                opened_at = time.monotonic()
                got_frame = False
                while not self._halt.is_set():
                    if self.connection_guard and time.monotonic() - checked >= 4:
                        self.connection_guard()
                        checked = time.monotonic()
                    try:
                        chunk = response.read1(8192)
                    except Exception as exc:
                        # 连上了服务但一直没图像：socket 会先超时。这里换成
                        # 用户能看懂的原因，而不是裸的 "timed out"。
                        if not got_frame:
                            raise ConnectionError(
                                "视频服务在线，但话题 %s 没有图像数据"
                                "（检查车端相机节点是否启动）" % self.topic)
                        raise exc
                    if not chunk:
                        if got_frame:
                            raise ConnectionError("流已结束")
                        raise ConnectionError(
                            "视频服务在线，但话题 %s 没有图像数据" % self.topic)
                    buf.extend(chunk)
                    while True:
                        frame = self._cut_frame(buf)
                        if not frame:
                            break
                        if not got_frame:
                            got_frame = True
                            self.log("摄像头已连接（收到首帧）%s" % self.url)
                        self._deliver(frame)
                    if not got_frame and time.monotonic() - opened_at > self.NO_DATA_SECONDS:
                        raise ConnectionError(
                            "视频服务在线，但 %d 秒内话题 %s 没有图像"
                            "（检查车端相机节点是否启动）" % (int(self.NO_DATA_SECONDS), self.topic))
            except Exception as exc:
                self.last_error = "摄像头连接中断：%s" % exc
                if not self._halt.is_set():
                    self.log(self.last_error + "，3 秒后重连")
            finally:
                self.connected = False
                if self._resp:
                    try:
                        self._resp.close()
                    except Exception:
                        pass
                self._resp = None
            self._halt.wait(self.RETRY_SECONDS)
        self.stop_record()

    def _cut_frame(self, buf):
        """从缓冲区切出一帧，切不出返回 None。"""
        if self.mode == "jpeg":
            a = buf.find(JPEG_SOI)
            if a < 0:
                if len(buf) > 4 * 1024 * 1024:
                    del buf[:-2]
                return None
            b = buf.find(JPEG_EOI, a + 2)
            if b < 0:
                if a > 0:
                    del buf[:a]
                return None
            data = bytes(buf[a:b + 2])
            del buf[:b + 2]
            return data

        a = buf.find(PNG_SIG)
        if a < 0:
            if len(buf) > 4 * 1024 * 1024:
                del buf[:-8]
            return None
        b = buf.find(b"IEND", a + 8)
        if b < 0:
            if a > 0:
                del buf[:a]
            return None
        data = bytes(buf[a:b + 8])  # IEND + 4 字节 CRC
        del buf[:b + 8]
        return data

    def _deliver(self, payload):
        if self._halt.is_set():
            return
        self.connected = True
        self.last_error = None
        self.last_frame_at = time.monotonic()
        if self.frame_handler:
            self.frame_handler(self.last_frame_at, payload, self.mode)
        self.frames += 1
        self.bytes += len(payload)
        if self.size is None:
            self.size = parse_size(payload, self.mode)

        rec = self._rec_dir
        if rec:
            try:
                if self._rec_fp:
                    self._rec_fp.write(payload)
                else:
                    self._rec_count += 1
                    with open(os.path.join(rec, "%05d.%s" % (self._rec_count, self.mode), "wb")) as f:
                        f.write(payload)
            except Exception:
                pass

        # 只保留最新一帧，防止显示端积压导致越来越延迟
        try:
            while True:
                self.frame_q.get_nowait()
        except queue.Empty:
            pass
        try:
            # 与实时回调共用接收时刻（time.monotonic()），避免视觉避障时间戳时钟不一致。
            self.frame_q.put_nowait((self.last_frame_at, payload))
        except queue.Full:
            pass

    def stop(self):
        self._halt.set()
        self.connected = False
        response = self._resp
        if response:
            # HTTPResponse.close 可能等待阻塞读取结束，不阻塞 Tk 主线程。
            def close_response():
                try:
                    response.close()
                except Exception:
                    pass
            threading.Thread(target=close_response, daemon=True).start()


MAX_SNAPSHOT_BYTES = 3 * 1024 * 1024
SNAPSHOT_TIMEOUT = 6.


def snapshot_url(host, http_port, topic="/image_raw", width=0):
    """web_video_server 的单帧快照地址；不启动 MJPEG 流。

    默认沿用车上文档里的 ``/snapshot?topic=`` 原始分辨率写法；给出 width 时
    才追加缩放参数。
    """
    url = "http://%s:%d/snapshot?topic=%s" % (host, int(http_port),
                                             urllib.parse.quote(topic, safe="/"))
    if width:
        url += "&width=%d" % int(width)
    return url


def fetch_snapshot(host, http_port, topic="/image_raw", *, timeout=SNAPSHOT_TIMEOUT,
                   max_bytes=MAX_SNAPSHOT_BYTES, opener=None, width=0):
    """取一帧 JPEG 快照给视觉模型用。

    只下载、不解码，也不碰界面队列：调用方应在后台线程调用。返回的字节以
    ``\\xff\\xd8`` 开头（JPEG），可以直接做 base64 放进多模态请求。
    """
    if not isinstance(host, str) or not host.strip():
        raise ValueError("没有可用的车辆地址")
    if not topic.startswith("/") or any(char.isspace() for char in topic):
        raise ValueError("图像话题名称无效")
    open_url = opener.open if opener is not None else urllib.request.urlopen
    request = urllib.request.Request(snapshot_url(host.strip(), http_port, topic, width),
                                     headers={"User-Agent": "ClawPi-Desktop-AI/1"})
    try:
        with open_url(request, timeout=timeout) as response:
            payload = response.read(max_bytes + 1)
    except Exception as exc:
        raise ValueError("取画面失败：%s" % str(exc)[:80]) from None
    if not payload:
        raise ValueError("画面为空")
    if len(payload) > max_bytes:
        raise ValueError("画面过大（超过 %d MB）" % (max_bytes // (1024 * 1024)))
    if not (payload.startswith(JPEG_SOI) or payload.startswith(PNG_SIG)):
        raise ValueError("画面既不是 JPEG 也不是 PNG")
    return payload
