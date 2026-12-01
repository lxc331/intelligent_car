"""巡航沿途的正方形色块检测；不依赖 Tk，可在后台线程跑。

只回答一个问题：**正前方地面上是不是出现了一个够得着的小方块**。判定分三层：

1. `ColorTracker` 在自己的线程里对最新一帧做颜色分割（不占界面线程）；
2. `match_block` 按面积、长宽比、画面位置筛掉路灯、大片红色遮挡物、侧面杂物；
3. `BlockWatch` 要求连续若干帧都成立才确认，避免闪一下就停车。
"""
import math
import threading
import time

from carapp.core.color_tracker import ColorTracker

# 车端 lab_data.yaml 的键；界面上的中文在这里换算。
COLOR_KEYS = {"红色": "red", "绿色": "green", "蓝色": "blue", "黄色": "yellow"}
COLOR_LABELS = {value: name for name, value in COLOR_KEYS.items()}

# 「小方块」的形状/位置门槛，全部按画面归一化比例算。
BLOCK_DEFAULTS = dict(area_min=.0015, area_max=.12, ratio_min=.55, ratio_max=1.8,
                      center_y=.45, center_x_low=.12, center_x_high=.88)


def block_reject(blob, area_min=None, area_max=None, ratio_min=None, ratio_max=None,
                 center_y=None, center_x_low=None, center_x_high=None):
    """返回不通过的原因（空串表示通过），便于现场日志说清「为什么没停车」。

    太小的多半是远处反光/噪点，太大的是一整片同色遮挡物；长宽比接近 1 才算
    方块；位置必须在前方地面上、水平居中——侧面的色块不夹。
    """
    if not blob:
        return "没有目标"
    limits = dict(BLOCK_DEFAULTS)
    for key, value in (("area_min", area_min), ("area_max", area_max),
                       ("ratio_min", ratio_min), ("ratio_max", ratio_max),
                       ("center_y", center_y), ("center_x_low", center_x_low),
                       ("center_x_high", center_x_high)):
        if value is not None:
            limits[key] = float(value)
    try:
        width, height = float(blob.get("width") or 0), float(blob.get("height") or 0)
        area, x, y = (float(blob.get("area") or 0), float(blob.get("x") or 0),
                      float(blob.get("y") or 0))
    except (TypeError, ValueError):
        return "数据无效"
    if not (math.isfinite(width) and math.isfinite(height) and width > 0 and height > 0):
        return "数据无效"
    if not limits["ratio_min"] <= width / height <= limits["ratio_max"]:
        return "不是方块（长宽比 %.1f）" % (width / height)
    if not limits["area_min"] <= area <= limits["area_max"]:
        return ("面积太小 %.3f%%（门槛 %.2f%%）"
                % (area * 100, limits["area_min"] * 100) if area < limits["area_min"]
                else "面积太大 %.1f%%" % (area * 100))
    if y < limits["center_y"]:
        return "离得太远（y=%.2f < %.2f）" % (y, limits["center_y"])
    if not limits["center_x_low"] <= x <= limits["center_x_high"]:
        return "不在正前方（x=%.2f）" % x
    return ""


def match_block(blob, **limits):
    """判断一个已检出的色块是不是「车前的小方块」。"""
    return not block_reject(blob, **limits)


def block_limits(section):
    """从配置段取出 match_block 的参数（键名与配置一致）。"""
    section = section or {}
    return dict(area_min=section.get("block_area_min"),
                area_max=section.get("block_area_max"),
                ratio_min=section.get("block_ratio_min"),
                ratio_max=section.get("block_ratio_max"),
                center_y=section.get("block_center_y"))


class BlockWatch:
    """持续检测：相机线程 `submit()`，后台 tick `poll()`，确认后返回那个方块。"""

    def __init__(self, color="red", frames=3, limits=None, clock=time.monotonic, tracker=None):
        self.color = COLOR_KEYS.get(color, color)
        self.frames = max(1, int(frames))
        self.limits = dict(BLOCK_DEFAULTS, **(limits or {}))
        self.clock = clock
        self.tracker = tracker if tracker is not None else ColorTracker(self.color)
        self._started = False
        self._lock = threading.Lock()
        self._hits = 0
        self._last_frame = None
        self._confirmed_at = 0.

    # ---- 生命周期 ----
    def start(self):
        """开始检测。追踪线程只建一次：停了再启动 Thread 会抛异常。"""
        if self._started:
            return
        self._started = True
        self.reset()
        alive = getattr(self.tracker, "is_alive", None)
        start = getattr(self.tracker, "start", None)
        if callable(start) and not (callable(alive) and alive()):
            start()

    def stop(self):
        """停止检测但保留追踪线程，下一段巡航直接复用，不再重建。"""
        self._started = False
        self.reset()

    def reset(self):
        with self._lock:
            self._hits, self._last_frame = 0, None
        reset = getattr(self.tracker, "reset", None)
        if callable(reset):
            try:
                reset(self.color)
            except TypeError:
                reset()

    # ---- 数据 ----
    def submit(self, payload):
        """相机线程里调用：只投递最新一帧，不在这里做图像计算。"""
        if not self._started:
            return
        self.tracker.submit(payload)

    def sample(self):
        """诊断用：最新一帧看到的红块和判定结果（不计入连续帧）。"""
        if not self._started:
            return None, "检测未启动"
        snap = self.tracker.snapshot() or {}
        blob = snap.get("target")
        return blob, block_reject(blob, **self.limits)

    def poll(self):
        """后台 tick 里调用：连续 ``frames`` 个新帧都成立时返回该方块，否则 None。"""
        if not self._started:
            return None
        snap = self.tracker.snapshot() or {}
        with self._lock:
            frame = snap.get("frame_id")
            if frame == self._last_frame:
                return None                      # 没有新帧，不重复计数
            self._last_frame = frame
            if match_block(snap.get("target"), **self.limits):
                self._hits += 1
            else:
                self._hits = 0
            if self._hits < self.frames:
                return None
            self._hits = 0                       # 确认一次就重新计数，避免连续触发
            self._confirmed_at = self.clock()
            return dict(snap.get("target") or {})

    @property
    def confirmed_at(self):
        return self._confirmed_at
