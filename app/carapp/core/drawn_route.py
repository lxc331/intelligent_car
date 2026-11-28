"""手绘路线：清洗 → 曲线拟合 → 贴合路网。与 ROS / Tk 无关，便于单测。

绘制线是用户随手画出的折线；拟合线用圆角平滑把它变成车能连续跟踪的
``(x, y, yaw)`` 点序列；贴路网线再把拟合线吸附到沙盘路网节点序列。
三层结果各自保留，发车优先用贴路网结果，没有路网时退回拟合线。
"""
import math

from carapp.core.navigation_path import checked_path, rounded_path

MIN_DRAW_LENGTH = .15       # m：短于这个距离视为误触
MIN_SAMPLE_GAP = .04        # m：绘制点抽稀间距
MAX_SNAP_DISTANCE = .35     # m：采样点离最近路网节点太远就不吸附
MAX_RAW_POINTS = 5000


def clean_stroke(raw, min_gap=MIN_SAMPLE_GAP):
    """过滤无效/重复点，按最小间距抽稀；始终保留起点与终点。"""
    if not isinstance(raw, (list, tuple)) or len(raw) > MAX_RAW_POINTS:
        raise ValueError("绘制点过多或格式错误")
    result = []
    for point in raw:
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            continue
        try:
            x, y = float(point[0]), float(point[1])
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if result and math.hypot(x - result[-1][0], y - result[-1][1]) < min_gap:
            continue
        result.append((x, y))
    # 抽稀可能吃掉末点；补回来，若与倒数第二点太近则替换末点。
    last = raw[-1] if raw else None
    if result and isinstance(last, (list, tuple)) and len(last) >= 2:
        try:
            x, y = float(last[0]), float(last[1])
        except (TypeError, ValueError):
            x = y = float("nan")
        if math.isfinite(x) and math.isfinite(y) and (x, y) != result[-1]:
            if len(result) > 1 and math.hypot(x - result[-1][0], y - result[-1][1]) < min_gap:
                result[-1] = (x, y)
            else:
                result.append((x, y))
    return tuple(result)


def stroke_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def validate_stroke(points):
    """返回 ``(ok, reason)``：短线条、点数不足、长度不足都算无效绘制。"""
    if len(points) < 2:
        return False, "绘制线路太短，请按住左键拖出一条线"
    length = stroke_length(points)
    if length < MIN_DRAW_LENGTH:
        return False, "绘制线路太短（%.2f m），请至少画 %.2f m" % (length, MIN_DRAW_LENGTH)
    return True, ""


def fit_stroke(points, radius=.10, step=.025):
    """折线 → 圆角平滑 + 插值的 ``(x, y, yaw)`` 路径。"""
    vertices = [(float(x), float(y), 0.) for x, y in points]
    return checked_path(rounded_path(vertices, radius=radius, step=step))


def _sample_by_distance(path, step):
    if not path:
        return ()
    result = [tuple(path[0])]
    carried = 0.
    for a, b in zip(path, path[1:]):
        length = math.dist(a[:2], b[:2])
        if length < 1e-9:
            continue
        distance = step - carried
        while distance <= length:
            t = distance / length
            result.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, b[2]))
            distance += step
        carried = (carried + length) % step
    last = tuple(path[-1])
    if result[-1] != last:
        result.append(last)
    return tuple(result)


def snap_stroke(fitted, network, sample_step=.12, max_distance=MAX_SNAP_DISTANCE):
    """把拟合线吸附到路网，返回 ``(snapped_points, node_ids)``；失败返回空。

    采样点按弧长取，映射到最近节点并去掉连续重复；相邻节点之间用最短路
    补全，保证交给 ``dense_path`` 的序列每段都有边，不会生成穿墙直线。
    """
    if network is None or len(fitted) < 2:
        return (), ()
    ids = []
    for x, y, _yaw in _sample_by_distance(fitted, sample_step):
        try:
            node, distance = network.nearest_node(x, y)
        except (ValueError, AttributeError, TypeError):
            return (), ()
        if distance > max_distance:
            continue
        if not ids or ids[-1] != node.id:
            ids.append(node.id)
    if len(ids) < 2:
        return (), ()
    full = []
    for source, target in zip(ids, ids[1:]):
        if source == target:
            continue
        try:
            segment = network.shortest_path(source, target)
        except (ValueError, AttributeError, TypeError):
            return (), ()
        full.extend(segment if not full else segment[1:])
    if len(full) < 2:
        return (), ()
    try:
        snapped = network.dense_path(tuple(full))
    except (ValueError, AttributeError, TypeError):
        return (), ()
    return tuple(tuple(float(v) for v in point) for point in snapped), tuple(full)
