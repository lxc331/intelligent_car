"""打点法路线：单链表存储，每个新点只与上一个点相连。

与手绘（按住左键连续拖出轨迹）不同，打点法是一次点击落一个节点：
第一个节点是起始点，之后每个节点都由上一个节点的 ``next`` 指向它，
整条路线因此是一条单向链，天然不会分叉、也不会回头连到更早的点。
"""
import math

# 提交前把相邻节点之间按这个间距插值：线段中段的障碍也要被校验到。
CHAIN_STEP = .05


class RouteNode:
    """单链表节点：只保存自己的坐标和指向下一个节点的引用。"""

    __slots__ = ("x", "y", "node_id", "next")

    def __init__(self, x, y, node_id=None):
        self.x, self.y = float(x), float(y)
        self.node_id = node_id
        self.next = None

    def __repr__(self):
        return "RouteNode(%.3f, %.3f)" % (self.x, self.y)


class RouteChain:
    """从起始点到最新点的单向链；``head`` 即起始点，``tail`` 即最新点。"""

    def __init__(self):
        self.head = None
        self.tail = None
        self._size = 0

    def __len__(self):
        return self._size

    @property
    def start(self):
        return None if self.head is None else (self.head.x, self.head.y)

    @property
    def end(self):
        return None if self.tail is None else (self.tail.x, self.tail.y)

    def append(self, x, y, node_id=None):
        """追加一个点，且只把它接到当前尾节点上。"""
        node = RouteNode(x, y, node_id)
        if self.head is None:
            self.head = node
        else:
            self.tail.next = node
        self.tail = node
        self._size += 1
        return node

    def undo(self):
        """撤销最后一个点。单链表没有前驱指针，所以从头走到倒数第二个。"""
        if self.head is None:
            return None
        removed = self.tail
        if self.head is self.tail:
            self.head = self.tail = None
        else:
            node = self.head
            while node.next is not self.tail:
                node = node.next
            node.next = None
            self.tail = node
        self._size -= 1
        return (removed.x, removed.y)

    def clear(self):
        self.head = self.tail = None
        self._size = 0

    def points(self):
        """按 head → next → … → tail 展开成坐标元组。"""
        result = []
        node = self.head
        while node is not None:
            result.append((node.x, node.y))
            node = node.next
        return tuple(result)

    def labelled_points(self):
        """带路网节点号的点列，供地图显示「序号·节点号」。"""
        result = []
        node = self.head
        while node is not None:
            result.append((node.x, node.y, node.node_id))
            node = node.next
        return tuple(result)

    def segments(self):
        points = self.points()
        return tuple(zip(points, points[1:]))


def dotted_path(points, step=CHAIN_STEP):
    """按标号顺序把相邻点用**直线**连接，生成 ``(x, y, yaw)`` 下发点列。

    这里刻意不做圆角拟合、不查最短路、不吸附路网：第 1 个标号点到第 2 个
    标号点就是一条有向线段，yaw 恒为该线段方向，车头始终朝着这条线走。
    最后一个点沿用最后一段的朝向。
    """
    points = tuple(points or ())
    if len(points) < 2:
        return ()
    result = []
    for a, b in zip(points, points[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            continue
        yaw = math.atan2(dy, dx)
        count = max(1, math.ceil(length / step))
        for index in range(count):
            t = index / count
            result.append((a[0] + dx * t, a[1] + dy * t, yaw))
    if not result:
        return ()
    last = points[-1]
    result.append((last[0], last[1], result[-1][2]))
    return tuple(result)


def dotted_path_on_network(points, labels, network, step=CHAIN_STEP):
    """Dotted route using a direct curved network edge when one exists."""
    points = tuple(points or ())
    labels = tuple(labels or ())
    if len(points) < 2:
        return ()
    if network is None or len(labels) != len(points):
        return dotted_path(points, step)
    result = []
    for index, (a, b) in enumerate(zip(points, points[1:])):
        segment = ()
        try:
            source, target = int(labels[index]), int(labels[index + 1])
            if network.curve(source, target) is not None:
                segment = network.edge_points(source, target, step)
        except (AttributeError, TypeError, ValueError):
            segment = ()
        if not segment:
            segment = dotted_path((a, b), step)
        result.extend(segment if index == 0 else segment[1:])
    return tuple(result)


def chain_stroke(points, step=CHAIN_STEP):
    """把节点序列按段线性加密，供现有的校验 / 拟合链路使用。

    只校验节点本身会漏掉「两点之间穿墙」：这里把每一段插值成 5 cm 间隔的点，
    再交给 ``clean_stroke`` / ``valid_target`` 就能逐点检查整条线。
    """
    points = tuple(points or ())
    if len(points) < 2:
        return points
    result = [points[0]]
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        count = max(1, math.ceil(length / step))
        for index in range(1, count + 1):
            t = index / count
            result.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return tuple(result)
