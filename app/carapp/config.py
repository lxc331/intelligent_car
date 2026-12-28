# -*- coding: utf-8 -*-
"""配置加载：读取 config/settings.json，缺失项用内置默认值补齐。

设计要点：
- 配置文件是"用户可编辑"的唯一入口，改 IP 只需要改这里
- 文件不存在时自动按默认值生成，保证"复制到别人电脑双击就能跑"
"""

import copy
import json
import os
import math

from carapp.core.connection_profiles import normalize_profiles
from carapp.core.route_speed import JOINT_SPEED

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_DIR = os.path.join(APP_DIR, "config")
CONFIG_PATH = os.path.join(CONFIG_DIR, "settings.json")

# 通用范围：2026-10-23 提供的物理范围，相机两端各缩进 150。
# 另有逐车俯仰限位的档案按本车范围校验，不能把它用作其他车的默认值。
HARDWARE_LIMITS = {"pitch": [1000, 2400], "yaw": [500, 2500],
                   "arm": [1200, 2000], "gripper": [1500, 2000]}
SAFE_LIMITS = {"pitch": [1150, 2250], "yaw": [650, 2350],
               "arm": [1200, 2000], "gripper": [1500, 2000]}

# 逐车标定：装配方向、限位、动作值、预设和红绿灯视角。
# 方向用 signs 表示「数值增大的方向」：pitch +1 = 更仰视、-1 = 更俯视；
# yaw +1 = 更左、-1 = 更右。标定值覆盖 settings.json 里的同名项（切车生效），
# 之后仍会过一次 normalize_servo_config，越界值被夹回限位。
CALIBRATIONS = {
    # 1 号车：数值增大为俯视。800–1900 是本车指定的指令范围，并非通用机械极限。
    "HW-10CCA58E": {
        "servo": {
            "limits": {"pitch": [800, 1900], "yaw": [650, 2350],
                       "arm": [1200, 2000], "gripper": [1500, 2000]},
            "actions": {"open": 2000, "close": 1500, "half_open": 1750,
                        "arm_up": 1200, "arm_down": 1700,
                        "look_down": 1750, "look_forward": 1550},
            "presets": {
                "待机（张爪）": {"pitch": 1750, "yaw": 1500, "arm": 1700, "gripper": 2000},
                "俯视观察": {"pitch": 1750, "yaw": 1500, "arm": 1700, "gripper": 2000},
                "夹取准备": {"pitch": 1750, "yaw": 1500, "arm": 1700, "gripper": 2000},
                "抬起持物": {"pitch": 1750, "yaw": 1500, "arm": 1200, "gripper": 1500},
            },
            "signs": {"pitch": -1, "yaw": 1},
            "teleop_pitch_origin": "look_forward",
        },
        "traffic_light": {"dip_pitch": 1750, "confirm_pitch": 1400, "restore_pitch": 1550},
        # 2026-10-29 实测：指令 0.06 m/s 实际 0.112 m/s，比例 1.87（车头前路障 + 雷达当尺）
        "junction": {"speed_scale": 1.87},
    },
    # 2 号车：保留 2026-10-31 本车复核的 1300 俯视、1700 降臂及原限位。
    "HW-A0857935": {
        "servo": {
            "limits": {"pitch": [1150, 2250], "yaw": [650, 2350],
                       "arm": [1200, 2000], "gripper": [1500, 2000]},
            "actions": {"open": 2000, "close": 1500, "half_open": 1750,
                        "arm_up": 1200, "arm_down": 1700,
                        "look_down": 1300, "look_forward": 1500},
            "presets": {
                "待机（张爪）": {"pitch": 1300, "yaw": 1500, "arm": 1700, "gripper": 2000},
                "俯视观察": {"pitch": 1300, "yaw": 1500, "arm": 1700, "gripper": 2000},
                "夹取准备": {"pitch": 1300, "yaw": 1500, "arm": 1700, "gripper": 2000},
                "抬起持物": {"pitch": 1300, "yaw": 1500, "arm": 1200, "gripper": 1500},
            },
            "signs": {"pitch": 1, "yaw": 1},
        },
        "traffic_light": {"dip_pitch": 1450, "confirm_pitch": 1720, "restore_pitch": 1500},
        "junction": {"speed_scale": 1.87},
    },
}

DEFAULTS = {
    "car": {
        "host": "192.168.150.3",
        "http_port": 8080,
        "ws_port": 9090,
        "subnet_prefix": "192.168.150",
        # 两条接入路径：有线直连 192.168.150.x、车自身 WiFi 热点 192.168.149.x
        "subnet_prefixes": ["192.168.150", "192.168.149"],
    },
    # 多车档案：顶部下拉一键切换。host 是"当前使用"的地址，由切换动作更新。
    # 按两台车采集文档记录的 NetworkManager 持久地址配置。
    "cars": [
        {"id": "HW-10CCA58E", "name": "1 号车", "host": "192.168.150.3",
         "wifi_host": "192.168.149.1", "ssid": "HW-10CCA58E", "sta_host": "", "sta_ssid": ""},
        {"id": "HW-A0857935", "name": "2 号车", "host": "192.168.150.2",
         "wifi_host": "192.168.149.1", "ssid": "HW-A0857935", "sta_host": "", "sta_ssid": ""},
    ],
    "base": {
        "topic": "/controller/cmd_vel",
        # 三档线速度 (m/s)，实车麦轮慢速对位足够
        "speed_levels": {"慢": 0.06, "中": 0.10, "快": 0.15},
        "default_level": "慢",
        # 转向角速度 (rad/s)
        "turn_speed": 0.40,
        # 按住方向键时的发布频率
        "publish_hz": 10,
        # 一键夹取序列里默认前进/后退时长（秒）
        "pick_forward_sec": 0.6,
        "pick_backward_sec": 0.4,
    },
    "camera": {
        # 画面显示模式：active=只显示顶栏选中的车；all=所有已连接车辆同屏。
        "show_mode": "active",
        # 拉流宽度（像素，0=相机原始分辨率）；高度按原始比例由车端算。
        # 这项对所有车同时生效，弱网时降到 640/480 能明显减少空口占用。
        "width": 0,
        # 车端 JPEG 质量（1-100，0=用服务端默认 95）；只影响 jpeg 模式。
        # 75 与 95 在 480 宽下肉眼差别很小，码率约减半，车端编码负担也更低。
        "quality": 75,
        "default_topic": "/image_raw",
        "topics": [
            "/image_raw",
            "/color_track_pick/image_result",
            "/line_following/image_result",
            "/object_tracking/image_result",
            "/llm_control/image_result",
        ],
        "max_width": 860,
        "save_dir": "捕获",
    },
    "servo": {
        "ids": {"pitch": 1, "yaw": 2, "arm": 3, "gripper": 4},
        "names": {
            "pitch": "云台俯仰",
            "yaw": "云台水平",
            "arm": "升降臂",
            "gripper": "夹爪",
        },
        "limits": copy.deepcopy(SAFE_LIMITS),
        # 数值增大的方向：pitch +1 = 更仰视，yaw +1 = 更左。逐车标定会覆盖。
        "signs": {"pitch": 1, "yaw": 1},
        "actions": {"open": 2000, "close": 1500, "half_open": 1750,
                    # 用户实机确认：1200 抬起，1700 降下。
                    "arm_up": 1200, "arm_down": 1700,
                    "look_down": 1300, "look_forward": 1500},
        "presets": {
            # 2026-10-23 本次 2 号车稳定画面核对：1300 俯视夹取区，1500 前视。
            # 旧记录方向相反；另一台车需单独校准，不根据注释推断方向。
            "待机（张爪）": {"pitch": 1300, "yaw": 1500, "arm": 1700, "gripper": 2000},
            "俯视观察": {"pitch": 1300, "yaw": 1500, "arm": 1700, "gripper": 2000},
            "夹取准备": {"pitch": 1300, "yaw": 1500, "arm": 1700, "gripper": 2000},
            "抬起持物": {"pitch": 1300, "yaw": 1500, "arm": 1200, "gripper": 1500},
        },
    },
    "tracking_pick": {
        "color": "red", "max_speed": .06, "min_speed": .02,
        "max_turn": .30, "turn_gain": 1.2, "control_hz": 10,
        "x_tolerance": .035, "arrive_margin": .0, "overshoot_margin": .08,
        "straight_margin": .12, "near_align_enter": .04, "near_align_exit": .015,
        "close_x_tolerance": .02,
        "stable_frames": 3, "frame_timeout": .6, "lost_timeout": 2.,
        "odom_timeout": .8, "max_seconds": 45., "max_distance": .8,
        "calibrations": {},
    },
    "cruise": {"detection_distance": .60, "speed": .06, "mode": "avoid",
               "scan_angle": 90., "lidar_type": "standard"},
    "terminal": {"port": 22, "username": "pi", "auto_connect": True},
    "mapping": {"remote_dir": "/home/ubuntu/ros2_ws/src/slam/maps",
                "scope": "container", "serialize": True},
    "navigation": {
        "speed": .06,
        # 沙盘路网在电脑端按 keepout 规划，车端再用这一档复核实时代价图：
        # 253=整块机身（含夹爪）必须完全避开障碍；254=允许机身内切圈贴住障碍，
        # 即擦碰余量为零，只在场地窄道确实过不去时用。
        "sandbox_pass_cost": 254,
        # 沙盘路网校验用的车体尺寸（米，车身坐标：front 朝前、rear 朝后、
        # half 半宽）。只用于电脑端窄道判定与人工标注器的连线检查；车端
        # Nav2 另有一套 footprint。实测后可在这里改，改完重新载入工程即可。
        "sandbox_footprint": {"front": .19, "rear": .09, "half": .08},
        # 车端是否在发车前用实时代价图复核整条路径；默认关闭，避免窄道被误判。
        "sandbox_verify_path": False,
        # 路线规划方式：stroke=按住左键手绘，dots=逐点打点（单链表逐段连接）。
        "route_style": "stroke",
        # 打点路线的拐角圆滑半径（米）。打点是节点直连，节点处航向整段突变，
        # 纯追踪会切内角或原地转向；只把拐角附近点内收成小圆弧，直线段不动。
        # 设 0 关闭；圆滑后越出可行驶区会自动回退为原折线。
        "corner_radius": .05,
        # 路网节点上的红绿灯检查点：进入观察区即低速并读取沙盘广播，
        # 到检查点仍为红/黄灯或广播无效则停车；绿灯确认通过后恢复原速度。
        "traffic_checkpoint": {
            "enabled": True,
            "approach_distance": .20,
            "stop_distance": .10,
            "red_speed": .08,
            "settle_seconds": .3,
            "signal_timeout": 1.2,
        },
        # 旧版通用前向走廊保护已移除。以下字段仅为旧配置兼容保留。
        "avoid_enabled": False,
        "avoid_stop_distance": .30,
        "avoid_slow_distance": .40,
        "avoid_clear_distance": .32,
        "avoid_half_width": .06,
        "avoid_lookahead": .55,
        # 障碍稳定多久才尝试绕行；等待多久后升级一次提示（不取消导航）
        "avoid_reroute_after": 1.0,
        "avoid_wait_seconds": 10.,
        # 0 = 一直等待（推荐：障碍移开后自动续跑）；>0 才在等这么久后停车放弃
        "avoid_give_up_seconds": 0.,
        # 新路线首段与当前车头最大夹角，超过就是"要求掉头"，直接判无路
        "avoid_max_turn_degrees": 75.,
        # 红色锥桶触发的视觉+雷达联合避障；雷达只取正前方 30°。
        "joint_avoid": {
            "enabled": True,
            "cone_frames": 3,
            "cone_hold": 1.5,
            "radar_distance": .57,
            "slow_distance": .90,
            "radar_confirm": .20,
            "cooldown": 3.,
            "linear_speed": JOINT_SPEED,
            # 标定曲线的峰值曲率约 5.35/m，0.12 m/s 时需要约 0.642 rad/s。
            "angular_speed": .65,
            "model": "models/vision/red_cone_yolov8n_320_int8_openvino_model",
            "confidence": .25,
            "imgsz": 320,
        },
        # 启动配置：固定加载这套工程；连接/启动定位由「启用导航」手动触发，
        # 进入本页不再自动执行（自动 arm 已移除）。
        # 工程自带地图与路网（SandboxNavigation.install 会一并装入），
        # map_path 留空即用工程自带地图；只有两者不在同一目录时才另填。
        # 密码不落盘：仍由 core.credentials.local_password() 从本地文件读取。
        "startup": {
            "enabled": False,
            "project_path": "savedMap/sandbox_track_20261102/sandbox.json",
            "map_path": "",
            "username": "pi",
        },
    },
    "vision": {
        # 相对路径以 app/ 为基准；官方 yolov8n/s/m/l/x 权重缺失时会自动下载到
        # models/vision/。换成自训权重时把这里指向 .pt 即可。
        "model": "models/vision/yolov8n.pt",
        # "auto" = 有 CUDA 用 cuda:0，否则退回 cpu；也可写死 "cuda:0" / "cpu"。
        "device": "auto",
        "imgsz": 640,
        "confidence": .25,
        # 需要放大检测时填归一化矩形（小目标在整帧缩放下会消失）；
        # 空列表表示只做一次全帧推理。
        "tiles": [],
        "tile_confidence": None,
        # 跨块同类别框的 IoU 合并阈值。
        "merge_iou": .45,
        "verbose": False,
    },
    "traffic_light": {
        # 全帧之外再对七块区域裁切放大后推理：640x480 里一盏灯只有十几到
        # 三十像素，整帧缩到 320 后模型看不到，而模型对取景非常敏感——同一
        # 盏灯换个位置分数就从 0.8 掉到 0.05。按「车离路口多远」分三条带：
        # 远处灯在画面上部（顶部三块 45% 宽、30% 高，y 0–30%）、1–2 m 时
        # 在中部（两块 45%×40%，y 28%–68%）、停车位时灯在头顶只露出画面
        # 下沿（两块 55%×28%，y 72%–100%）。实测十张实车帧该组合每帧都出红框，
        # 最差帧置信度 0.43（单条带各自最差 0.24–0.12 甚至 0）。
        "confidence": .5,
        "zoom": [[.15, 0., .45, .3], [.35, 0., .45, .3], [.55, 0., .45, .3],
                 [.25, .28, .45, .4], [.45, .28, .45, .4],
                 [0., .72, .55, .28], [.45, .72, .55, .28]],
        # 放大区域用更低阈值：实测同一盏灯分数在 0.40–0.64 抖动
        "zoom_confidence": .35,
        # 放大区域的候选门限：分数落在 0.06–0.35 的红框不直接算检出，而是
        # 以框中心裁一块带上下文的正方形再推理一次（换一种取景复检）。模型
        # 对取景极其敏感，同一盏灯换个裁切就从 0.5 掉到 0；换车后顶部灯带
        # 分数只有 0.08，走这条路复检能回到 0.41–0.47。
        "candidate_confidence": .06,
        # 红灯停车面积门限（折算到 640x480 的像素²）。厂家原值 700 是车停在
        # 近处、灯约 28×28 时定的；上述放大区在 1–2 m 处只剩 270–600 px²，
        # 所以默认降到 450，等实车标定后再改 settings.json。
        "red_area": 450.,
        # 红灯框的高宽比窗口（h/w）。实测十张实车帧的灯框都在 0.88–1.05
        # 之间（圆灯近方形），而红白锥桶、红屋顶明显更细长，用宽松窗口
        # 0.6–1.6 去掉这类误检；设成空列表即关闭该过滤。
        "red_aspect": [.6, 1.6],
        # 连续 3 帧看到红灯才判停（0.5 s）；短暂漏检保持 1.5 s，避免红灯
        # LED 闪烁或云台压下确认斑马线（最长 1.2 s 看不到灯）时误松刹车。
        # 红灯是独立证据：先看红灯，再让云台俯视确认斑马线，所以车已经停在
        # 停止线、画面里没有斑马线时，红灯照样能判停。
        "red_frames": 3,
        "red_hold": 1.5,
        # 看到红灯后先把云台压到 1450 俯视确认斑马线（实测 pitch 1450 时最近
        # 斑马线中心 y≈438、置信度 0.96），确认到就转入仰视监控红灯。
        "dip_pitch": 1450,
        "confirm_dip": 1.2,
        # 停在斑马线前时红绿灯几乎在头顶，前视画面里没有灯：确认斑马线后把
        # 云台仰起（实测 pitch 1720 时红灯在画面下方 45%×28% 块里，置信度
        # 0.73、面积 528 px²），离开路口再复位到前视。
        "confirm_pitch": 1720,
        "restore_pitch": 1500,
        "confirm_delay": 1.4,
        # 仰视最长保持时间：红灯可见时一直保持仰视（切回前视会让红灯消失、
        # 看起来像放行），只有红灯消失或始终没确认到红灯才按这个时长回前视
        "confirm_hold": 8.,
        # 回前视后多久再抬头复核（红灯消失后若仍在路口，用它循环看灯）
        "confirm_retry": .8,
        # 换视角后先丢掉这一段画面（云台还在动、图像不可信），只吃稳定后的帧
        "confirm_settle": .3,
        # 绿灯确认起步（默认关）：0 = 红灯消失即放行（现在的行为）；>0 = 必须再
        # 连续看到这么多帧绿灯才松刹车。默认关的原因：实车仰视 1380 / 1720 时
        # 右侧竖直绿灯目前召回是 0，开了会一直停着。等测到绿灯样本再打开。
        "green_area": 300.,
        "release_green_frames": 0,
        # 等绿灯的兜底超时：红灯消失后还没确认到绿灯，超过这个秒数自动放行，
        # 避免绿灯漏检把车永久钉在停止线前。
        "release_timeout": 12.,
    },
    # 路口停车/起步的驾驶层框架参数（纯逻辑，尚未接车轮）。
    # 明天实测「车到停止线的距离」和实际速度后，把这些值标定成真值即可用。
    "junction": {
        "slow_distance": 3.0,     # 离停止线多远开始限速接近
        "stop_distance": .9,      # 进入停止线前的低速区
        "brake_distance": .35,    # 离停止线这么近就开始刹停
        "approach_speed": .12,    # 接近段速度上限（m/s）
        "slow_speed": .08,        # 减速段速度上限
        "crawl_speed": .04,       # 爬行段速度上限
        "go_speed": .10,          # 绿灯起步速度上限
        "crawl_timeout": 8.0,     # 爬行最长时长，超时保持停车
        # 2026-10-29 实车标定（1 号车、前视 1500）：近处斑马线下沿像素行 ↔ 离停止线距离。
        # 三点拟合 distance = row_intercept + row_slope * row（0.53/0.42/0.31 m → 378/418/476）。
        "row_slope": -.002220,    # 每 1 像素对应多少米（负值：行号越大离车越近）
        "row_intercept": 1.36125,  # 行号为 0 时的外推距离（仅用于同一条直线）
        "row_trigger": 470.,      # 触发行号 ≈ 0.32 m，之后改由里程计收尾
        "finish_travel": .22,     # 触发后按真实米数再走这么多就停车
        # 厂家 /odom 是用 cmd_vel 积分出来的假里程计（odom_publisher_node 用 linear_x*dt），
        # 2026-10-29 用车前路障雷达实测：指令 0.06 m/s 实际约 0.112 m/s，比例 1.87。
        "speed_scale": 1.87,      # 真实速度 / 指令速度，用于把里程换算成真实米数
    },
    # 路侧红绿灯广播（UDP + JSON）。广播页只读展示，沙盘检查点也读取它。
    "signal": {"port": 8765, "timeout": 3.0},
    "status": {"poll_interval": 1.0, "nodes_interval": 6.0, "log_lines": 300},
}


def _merge(base, override):
    """把 override 深度合并到 base 的副本上（列表整体替换）。"""
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def sandbox_footprint(cfg, padding=.01):
    """电脑端窄道判定用的车体半尺寸 (front, rear, half)，含栅格/控制余量。

    配置里的值是车身实测尺寸；这里加 padding（默认 1 cm）作为离散化与
    跟踪误差余量。三项都是米。
    """
    size = ((cfg or {}).get("navigation") or {}).get("sandbox_footprint") or {}
    def number(key, fallback):
        try:
            value = float(size.get(key, fallback))
        except (TypeError, ValueError):
            return fallback
        return value if value > 0 else fallback
    front = number("front", .19)
    rear = number("rear", .09)
    half = number("half", .08)
    pad = max(0.0, float(padding))
    return (front + pad, rear + pad, half + pad)


def avoid_settings(cfg):
    """Compatibility settings for the removed generic forward guard."""
    navigation = (cfg or {}).get("navigation") or {}
    def number(key, fallback):
        try:
            value = float(navigation.get(key, fallback))
        except (TypeError, ValueError):
            return fallback
        return value if math.isfinite(value) else fallback
    return dict(enabled=False,
                    stop_distance=number("avoid_stop_distance", .30),
                    slow_distance=number("avoid_slow_distance", .40),
                    clear_distance=number("avoid_clear_distance", .32),
                    half_width=number("avoid_half_width", .06),
                    lookahead=number("avoid_lookahead", .55),
                    reroute_after=number("avoid_reroute_after", 1.0),
                    wait_seconds=number("avoid_wait_seconds", 10.),
                    give_up_seconds=number("avoid_give_up_seconds", 0.),
                    max_turn=math.radians(number("avoid_max_turn_degrees", 75.)))


def joint_avoid_settings(cfg):
    """Validated settings for red-cone-gated radar avoidance."""
    from carapp.core.joint_avoidance import JointAvoidSettings
    navigation = (cfg or {}).get("navigation") or {}
    raw = dict(navigation.get("joint_avoid") or {})
    defaults = JointAvoidSettings()
    def value(key):
        return raw.get(key, getattr(defaults, key))
    try:
        settings = JointAvoidSettings(
            enabled=bool(value("enabled")),
            cone_frames=int(value("cone_frames")),
            cone_hold=float(value("cone_hold")),
            radar_distance=float(value("radar_distance")),
            slow_distance=float(value("slow_distance")),
            radar_confirm=float(value("radar_confirm")),
            cooldown=float(value("cooldown")),
            linear_speed=float(value("linear_speed")),
            angular_speed=float(value("angular_speed")),
            model=str(value("model") or ""),
            confidence=float(value("confidence")),
            imgsz=int(value("imgsz")))
    except (TypeError, ValueError, OverflowError):
        settings = defaults
    return settings


def load_config(path=None):
    """读取配置；``path`` 为空时用模块级 CONFIG_PATH（测试可重定向）。"""
    path = path or CONFIG_PATH
    cfg = copy.deepcopy(DEFAULTS)
    if os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                cfg = _merge(DEFAULTS, migrate_cruise_config(json.load(f)))
        except Exception:
            # 配置写坏了也不能让程序起不来，退回默认值
            pass
    else:
        save_config(cfg, path)
    # 逐车标定不再写进全局 cfg：每台车用 effective_config() 现场计算。
    # 否则「上次选中车」的限位/视角会变成所有车的基线（未知车辆直接继承，
    # 两车标定分化后可能顶到机械限位），并会被任意一次 save 落盘。
    # 全局 car.profile_id 只是上次选择，不能用它放宽共享配置的限位。
    cfg["servo"].pop("_calibration_profile", None)
    normalize_servo_config({"servo": cfg["servo"]})
    return normalize_connection_config(cfg)


def calibration_overrides(profile_id):
    """这台车的逐车实测覆盖项（深拷贝）；未知车辆返回空字典。

    单独抽出来是为了让"每台车一份有效标定"成为可能：多车并行时不能像
    以前那样把选中车的数值写回全局 cfg，否则两车会互相覆盖云台限位。
    """
    entry = CALIBRATIONS.get(profile_id or "")
    return copy.deepcopy(entry) if isinstance(entry, dict) else {}


def _deep_merge(base, extra):
    """递归合并，extra 覆盖 base；列表和标量整体替换。"""
    out = copy.deepcopy(base)
    for key, value in (extra or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def effective_calibration(cfg, profile_id):
    """计算某台车的有效标定，**不修改 cfg**。

    合并顺序：内置默认 <- settings.json <- 逐车实测（CALIBRATIONS）。
    已知车辆的实测项是完整的，因此不会继承别的车的数值；L4 会移除加载时
    对全局 cfg 的改写，这里就不再依赖调用顺序。
    """
    merged = {
        "servo": _deep_merge(DEFAULTS.get("servo") or {}, cfg.get("servo") or {}),
        "traffic_light": _deep_merge(DEFAULTS.get("traffic_light") or {},
                                     cfg.get("traffic_light") or {}),
        "junction": _deep_merge(DEFAULTS.get("junction") or {}, cfg.get("junction") or {}),
    }
    overrides = calibration_overrides(profile_id)
    merged["servo"].pop("_calibration_profile", None)
    for section in ("servo", "traffic_light", "junction"):
        if isinstance(overrides.get(section), dict):
            merged[section] = _deep_merge(merged[section], overrides[section])
    presets = (overrides.get("servo") or {}).get("presets")
    if isinstance(presets, dict):
        # 与 apply_calibration 一致：预设整组替换，不是逐键叠加
        merged["servo"]["presets"] = copy.deepcopy(presets)
    return merged


def effective_config(cfg, profile_id, *, profile=None, transport=None, host=None):
    """某台车的**完整配置视图**，不修改传入的全局 cfg。

    逐车标定只在这里生效（servo / traffic_light / junction），car 段补上这台车
    自己的连接信息。多车并行时页面按 vehicle_id 取这份视图，而不是读全局
    ``cfg["car"]`` / ``cfg["servo"]``——切车不再把任何一台车的参数写回全局，
    旧车后台任务的舵机限位、SSH 目标、身份信息也就不会被新车覆盖。

    ``profile`` 是工厂用的车辆档案（含 endpoints / sta_ssid / ssid）。
    """
    out = copy.deepcopy(cfg)
    calibration = effective_calibration(cfg, profile_id)
    out["servo"] = calibration["servo"]
    out["traffic_light"] = copy.deepcopy(calibration["traffic_light"])
    out["junction"] = copy.deepcopy(calibration["junction"])
    car = dict(out.get("car") or {})
    car["profile_id"] = profile_id or ""
    if host:
        car["host"] = str(host)
    if transport:
        car["transport"] = transport
    if profile:
        car["sta_ssid"] = profile.get("sta_ssid") or ""
        if profile.get("ssid"):
            car["ssid"] = profile["ssid"]
        endpoints = profile.get("endpoints") or {}
        for key in ("host", "wifi_host", "sta_host"):
            if endpoints.get(key):
                car[key] = endpoints[key]
    out["car"] = car
    return normalize_servo_config(out)


def apply_calibration(cfg, profile_id=None):
    """按车辆档案套用逐车标定（方向/限位/动作/预设/红绿灯视角）。

    标定表是实车实测结果：不同车的云台方向或限位可能不同，用错车的数值会把
    云台顶到机械限位，所以这里覆盖 settings.json 的同名项，而不是只做默认值
    填充。未知车辆保持配置文件里的值。

    多车改造后这个函数只在"单车模式/兼容旧调用"时使用；并行会话请改用
    :func:`effective_calibration` 取每台车自己的一份，不要写回 cfg。
    """
    profile = profile_id if profile_id is not None else (
        (cfg.get("car") or {}).get("profile_id") or "")
    calibration = calibration_overrides(profile)
    # 兼容旧调用显式指定另一台车：只绑定舵机校验，不改变连接身份。
    servo = cfg.setdefault("servo", {})
    servo.pop("_calibration_profile", None)
    if not calibration:
        return cfg
    if profile != (cfg.get("car") or {}).get("profile_id"):
        servo["_calibration_profile"] = profile
    values = calibration.get("servo") or {}
    for key in ("limits", "actions", "signs"):
        if isinstance(values.get(key), dict):
            servo.setdefault(key, {})
            servo[key].update(copy.deepcopy(values[key]))
    servo["teleop_pitch_origin"] = values.get("teleop_pitch_origin", "look_down")
    if isinstance(values.get("presets"), dict):
        servo["presets"] = copy.deepcopy(values["presets"])
    light = cfg.setdefault("traffic_light", {})
    for key, value in (calibration.get("traffic_light") or {}).items():
        light[key] = value
    junction = cfg.setdefault("junction", {})
    for key, value in (calibration.get("junction") or {}).items():
        junction[key] = value
    return cfg


def migrate_cruise_config(cfg):
    """Move prior cruise settings to the vendor threshold without touching other features."""
    cruise = cfg.get("cruise")
    if isinstance(cruise, dict):
        value = cruise.get("detection_distance", cruise.get("front_back_distance", .60))
        try:
            distance = float(value)
            if not math.isfinite(distance):
                raise ValueError("nonfinite distance")
        except (ValueError, TypeError, OverflowError):
            distance = DEFAULTS["cruise"]["detection_distance"]
        cruise["detection_distance"] = max(.30, min(1.50, distance))
        cruise.pop("front_back_distance", None)
        cruise.pop("side_distance", None)
        try:
            speed = float(cruise.get("speed", .06))
            if not math.isfinite(speed) or not .02 <= speed <= .15:
                raise ValueError("invalid speed")
        except (ValueError, TypeError, OverflowError):
            speed = DEFAULTS["cruise"]["speed"]
        cruise["speed"] = speed
        if cruise.get("mode", "avoid") not in ("avoid", "follow", "guard"):
            cruise["mode"] = "avoid"
    return cfg


def normalize_connection_config(cfg):
    """补全旧的两车档案；共享热点地址不用于推断车辆身份。"""
    profiles = cfg.get("cars") or copy.deepcopy(DEFAULTS["cars"])
    for index, profile in enumerate(profiles):
        known = next((p for p in DEFAULTS["cars"]
                      if p["host"] == profile.get("host") or p["id"] == profile.get("id")), None)
        if known:
            for key, value in known.items():
                profile.setdefault(key, value)
        profile.setdefault("id", "car-%d" % (index + 1))
        profile.setdefault("name", profile["id"])
    cfg["cars"] = profiles
    return normalize_profiles(cfg)


def _servo_bounds(cfg):
    """俯仰按目标车标定表封顶，不能由 settings.json 或运行时请求自行放宽。"""
    profile = cfg["servo"].get("_calibration_profile") or (cfg.get("car") or {}).get("profile_id")
    limits = CALIBRATIONS.get(profile, {}).get("servo", {}).get("limits", {})
    if "pitch" in limits:
        return dict(SAFE_LIMITS, pitch=limits["pitch"])
    return SAFE_LIMITS


def normalize_servo_config(cfg):
    """旧配置迁移到当前安全包络，旧预设也必须经过同一限位。"""
    servo = cfg["servo"]
    for key, (safe_lo, safe_hi) in _servo_bounds(cfg).items():
        requested = servo["limits"].get(key, [safe_lo, safe_hi])
        lo, hi = max(safe_lo, int(requested[0])), min(safe_hi, int(requested[1]))
        servo["limits"][key] = [lo, hi] if lo <= hi else [safe_lo, safe_hi]
    action_keys = {"open": "gripper", "close": "gripper", "half_open": "gripper",
                   "arm_up": "arm", "arm_down": "arm",
                   "look_down": "pitch", "look_forward": "pitch"}
    for name, key in action_keys.items():
        lo, hi = servo["limits"][key]
        servo["actions"][name] = max(lo, min(hi, int(servo["actions"][name])))
    for pose in servo["presets"].values():
        for key, value in list(pose.items()):
            if key in SAFE_LIMITS:
                lo, hi = servo["limits"][key]
                pose[key] = max(lo, min(hi, int(value)))
    return cfg


def validate_servo_targets(cfg, targets):
    """发送前原子校验；拒绝整个越界请求，不偷偷移动到另一个位置。"""
    if not targets:
        raise ValueError("没有舵机目标")
    bounds = _servo_bounds(cfg)
    result = {}
    for key, value in targets.items():
        if key not in bounds or key not in cfg["servo"]["ids"]:
            raise ValueError("未知舵机：%s" % key)
        number = float(value)
        lo, hi = cfg["servo"]["limits"][key]
        safe_lo, safe_hi = bounds[key]
        lo, hi = max(lo, safe_lo), min(hi, safe_hi)
        if not math.isfinite(number) or not number.is_integer() or not lo <= number <= hi:
            raise ValueError("%s=%s 超出允许范围 %d–%d" % (key, value, lo, hi))
        result[key] = int(number)
    return result


def save_preferences(cfg, sections, path=None):
    """只把调用方声明改过的段写回配置文件，其余段保持文件原样。

    与整份 :func:`save_config` 的区别：内存里的 ``cfg`` 可能混入启动期标定、
    测试注入的键或别的车的临时状态，整份 dump 会把这些一起写进现场文件。
    这里读-改-写，只覆盖 ``sections`` 里列出的顶层段。
    """
    path = path or CONFIG_PATH
    current = {}
    if os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                current = json.load(f)
        except Exception:
            current = {}
    if not isinstance(current, dict):
        current = {}
    for key in sections:
        if key in cfg:
            current[key] = copy.deepcopy(cfg[key])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(current, f, ensure_ascii=False, indent=2)
    return current


def save_config(cfg, path=None):
    """写配置；``path`` 为空时用模块级 CONFIG_PATH（测试可重定向到临时文件）。

    路径必须在调用时解析，不能绑成默认参数：单元测试会把
    :data:`CONFIG_PATH` 指向临时目录，防止测试用 DEFAULTS 覆盖现场配置。
    """
    path = path or CONFIG_PATH
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)
