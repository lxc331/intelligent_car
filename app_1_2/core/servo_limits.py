"""ClawPi servo bounds and target validation from the experiment app."""

import math


SAFE_LIMITS = {"pitch": [1150, 2250], "yaw": [650, 2350],
               "arm": [1200, 2000], "gripper": [1500, 2000]}


def validate_servo_targets(cfg, targets):
    """发送前原子校验；拒绝整个越界请求，不偷偷移动到另一个位置。"""
    if not targets:
        raise ValueError("没有舵机目标")
    result = {}
    for key, value in targets.items():
        if key not in SAFE_LIMITS or key not in cfg["servo"]["ids"]:
            raise ValueError("未知舵机：%s" % key)
        number = float(value)
        lo, hi = cfg["servo"]["limits"][key]
        safe_lo, safe_hi = SAFE_LIMITS[key]
        lo, hi = max(lo, safe_lo), min(hi, safe_hi)
        if not math.isfinite(number) or not number.is_integer() or not lo <= number <= hi:
            raise ValueError("%s=%s 超出允许范围 %d–%d" % (key, value, lo, hi))
        result[key] = int(number)
    return result
