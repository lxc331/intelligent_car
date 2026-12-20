"""夹取标定与视觉准备姿态的查找规则；不依赖 Tk。

「夹取」页和导航途中自动夹取必须用同一套键，否则同一次标定在其中一处会
找不到。标定属于**这台车本身**（profile_id），不是连它的地址：换过接入地址、
WiFi/有线互换之后仍然要能读出来。
"""
from app_1_2.core.servo_limits import validate_servo_targets

# 视觉伺服只认原始图。压缩流和带标注的结果图（巡线 /line_following/image_result
# 之类）颜色阈值与像素位置都被改过，拿它算出来的偏差会把车带偏。
PICK_FRAME_TOPIC = "/image_raw"


def frame_topic_ok(camera):
    """这一路相机画面能不能用于夹取伺服。没有话题信息时按原图处理。"""
    return getattr(camera, "topic", PICK_FRAME_TOPIC) == PICK_FRAME_TOPIC


def car_identity(car):
    """这台车的身份：优先车辆档案 id，没有档案时退回地址。"""
    car = car or {}
    return car.get("profile_id") or car.get("host") or ""


def calibration_key(car, color):
    car = car or {}
    profile = car.get("profile_id")
    if profile:
        return "%s:%s" % (profile, color)
    return "manual:%s:%s" % (car.get("host"), color)


def find_calibration(cfg, car, color):
    """按「车辆身份 → 各种接入地址 → 纯地址」的顺序找这台车这个颜色的标定。"""
    cfg, car = cfg or {}, car or {}
    calibrations = ((cfg.get("tracking_pick") or {}).get("calibrations")) or {}
    identity, host = car_identity(car), car.get("host")
    profile = next((p for p in (cfg.get("cars") or []) if p.get("id") == car.get("profile_id")), {})
    keys = [calibration_key(car, color)]
    if car.get("profile_id"):
        keys.append("%s:%s:%s" % (identity, host, color))
    keys.append("%s:%s" % (host, color))
    for endpoint in (profile.get("host"), profile.get("sta_host"),
                     None if car.get("transport") == "wifi" else profile.get("wifi_host")):
        if endpoint:
            keys.extend(["%s:%s:%s" % (identity, endpoint, color),
                         "%s:%s" % (endpoint, color)])
    cal = None
    for key in dict.fromkeys(keys):
        cal = calibrations.get(key)
        if cal:
            break
    endpoints = {str(value) for value in (host, profile.get("host"), profile.get("sta_host")) if value}
    if car.get("transport") != "wifi" and profile.get("wifi_host"):
        endpoints.add(str(profile["wifi_host"]))
    if cal and cal.get("host") != identity and cal.get("host") in endpoints:
        # 旧标定存的是地址；迁移成车辆身份后再校验。
        cal = dict(cal, host=identity)
    return cal


def preparation_pose(cfg, car):
    """视觉准备姿态：默认俯视+降臂，逐车标定里存过就用那台车的高度。"""
    cfg, car = cfg or {}, car or {}
    actions = (cfg.get("servo") or {}).get("actions") or {}
    pose = {"pitch": actions.get("look_down"), "yaw": 1500, "arm": actions.get("arm_down")}
    profile = car.get("profile_id")
    override = (((cfg.get("tracking_pick") or {}).get("preparation_poses") or {})
                .get(profile, {}) if profile else {})
    pose.update({key: override[key] for key in pose if key in override})
    return validate_servo_targets(cfg, pose)
