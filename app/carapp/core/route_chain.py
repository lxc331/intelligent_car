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

    __slots__ = ("x", "y", "next")

    def __init__(self, x, y):
        self.x, self.y = float(x), float(y)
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

    def append(self, x, y):
        """追加一个点，且只把它接到当前尾节点上。"""
        node = RouteNode(x, y)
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

    def segments(self):
        points = self.points()
        return tuple(zip(points, points[1:]))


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
        count = max(1, int(length / step))
        for index in range(1, count + 1):
            t = index / count
            result.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return tuple(result)
