"""巡航中断状态机：把「打断巡航 → 执行其他操作 → 继续巡航」抽成公共接口。

任何一个需要临时占用道路的功能（红绿灯、避障、会车、人工让行）都只做两件事：
告诉状态机「我现在要打断」，等它做完自己的事再告诉状态机「解除」。巡航方每
个周期问一次 `blocked`，被挡住就发 0 速，解除后在确认控制数据就绪时自动恢复。

    gate = CruiseStateMachine()
    gate.begin()                                  # 巡航开始
    gate.sync("traffic_light", blocked, reason,   # 每周期同步一次（红绿灯）
              PRIORITY_TRAFFIC_LIGHT)
    gate.request("meeting", "对面来车，靠边等待", PRIORITY_MEETING)   # 事件式
    gate.release("meeting")
    if gate.blocked:    ...                       # 发 0 速
    gate.end()                                    # 巡航结束

状态：

    idle         没有巡航在跑
    running      巡航正在控制车辆
    interrupted  被至少一个中断源挡住，巡航只发 0 速
    resuming     中断已全部解除，等控制方确认数据就绪后自动回到 running

约定：

* `blocked` 只看「有没有中断」，不看状态里是否已经 tick 过——中断请求到达的
  那一个周期就必须生效，不能等到下一次 `step()`。
* 中断的持有权属于中断源，不属于巡航：巡航停止不清空中断。红灯还亮着时重新
  启动巡航，它依然应该停在原地。
* 多个中断源同时存在时按优先级取一个显示（数字小的优先），其余保留；高优先级
  解除后低优先级的理由立刻接管。
"""
import threading
import time
from dataclasses import dataclass

IDLE = "idle"
RUNNING = "running"
INTERRUPTED = "interrupted"
RESUMING = "resuming"

# 常用优先级：数字小的先占位、先显示。留出 0–9 给「人工/急停」这类压倒性请求。
PRIORITY_MANUAL = 0
PRIORITY_TRAFFIC_LIGHT = 10
PRIORITY_OBSTACLE = 20
PRIORITY_PICK = 25
PRIORITY_MEETING = 30
DEFAULT_PRIORITY = 50

# 展示名：状态机只认来源标识，界面/日志用这里的中文。
SOURCE_LABELS = {
    "manual": "手动",
    "traffic_light": "红绿灯",
    "obstacle": "避障",
    "pick": "夹取",
    "meeting": "会车",
}


@dataclass(frozen=True)
class MotionHold:
    """一个打断请求。同一来源重复申请只会更新理由，不会叠加。"""
    source: str
    reason: str
    priority: int
    since: float


class CruiseStateMachine:
    """单一巡航任务的中断开关；每条巡航一个实例，不要跨车共用。"""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self._lock = threading.RLock()
        self._holds = {}
        self._phase = IDLE
        self._ready = False

    # ---- 巡航方接口 ----
    def begin(self):
        """巡航启动：进入 running。"""
        with self._lock:
            self._ready = False
            self._phase = RUNNING

    def end(self):
        """巡航结束：回到 idle，但保留中断源持有的请求。"""
        with self._lock:
            self._ready = False
            self._phase = IDLE

    def step(self):
        """推进由中断请求驱动的状态迁移；返回当前状态。"""
        with self._lock:
            if self._phase == IDLE:
                return self._phase
            if self._holds:
                self._phase = INTERRUPTED
            elif self._phase == INTERRUPTED:
                # 中断解除：先进入 resuming，等控制方确认数据就绪再放行。
                self._ready = False
                self._phase = RESUMING
            return self._phase

    def observe(self, ready):
        """控制方报告「雷达/规划数据是否就绪」；resuming 下就绪即恢复巡航。"""
        with self._lock:
            self._ready = bool(ready)
            if self._phase == RESUMING and self._ready:
                self._phase = RUNNING
            return self._phase

    # ---- 中断源接口（任何功能都可以调，幂等）----
    def request(self, source, reason, priority=DEFAULT_PRIORITY):
        """申请打断巡航。返回 True 表示这次调用改变了状态。"""
        name = str(source or "").strip()
        if not name:
            raise ValueError("中断源名称不能为空")
        text = str(reason or "").strip()[:160] or "等待放行"
        with self._lock:
            previous = self._holds.get(name)
            if previous is not None and previous.reason == text and previous.priority == int(priority):
                return False
            since = previous.since if previous is not None else self.clock()
            self._holds[name] = MotionHold(name, text, int(priority), since)
            return True

    def release(self, source):
        """解除打断。返回 True 表示确实撤销了一个请求。"""
        with self._lock:
            return self._holds.pop(str(source or "").strip(), None) is not None

    def sync(self, source, active, reason="", priority=DEFAULT_PRIORITY):
        """轮询式中断源用一次调用表达「当前要不要打断」。

        红绿灯这类状态一直在变、又不需要事件的来源，每个周期调一次即可自愈：
        漏掉一次 release 也会在下一周期被收回去。
        """
        if active:
            return self.request(source, reason, priority)
        return self.release(source)

    # ---- 查询 ----
    def holding(self, source):
        with self._lock:
            return str(source or "").strip() in self._holds

    @property
    def phase(self):
        with self._lock:
            return self._phase

    @property
    def holds(self):
        with self._lock:
            return dict(self._holds)

    @property
    def hold(self):
        """当前生效的中断请求：优先级最高（数字最小），同级取先来的。"""
        with self._lock:
            if not self._holds:
                return None
            return min(self._holds.values(), key=lambda item: (item.priority, item.since))

    @property
    def blocked(self):
        """巡航是否必须停车。

        只看有没有中断请求，既不等状态 tick，也不要求先把状态切到 running：
        漏调 `begin()` 或状态还没推进时也必须停，宁可多停一次。
        """
        with self._lock:
            return bool(self._holds)

    @property
    def owner(self):
        hold = self.hold
        return hold.source if hold else ""

    @property
    def reason(self):
        hold = self.hold
        if hold:
            return hold.reason
        return "等待控制数据，准备继续巡航" if self.phase == RESUMING else ""

    @property
    def notice(self):
        """给日志/界面用的一句话（没有中断时为空）。"""
        hold = self.hold
        if hold:
            return "%s打断巡航：%s（解除后自动继续）" % (self.label(hold.source), hold.reason)
        return self.reason

    def label(self, source):
        return SOURCE_LABELS.get(source, source)

    def held_seconds(self, now=None):
        hold = self.hold
        if hold is None:
            return 0.
        return max(0., (self.clock() if now is None else now) - hold.since)
