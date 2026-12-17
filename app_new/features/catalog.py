"""Read-only catalog of the existing Tk application surfaces.

The dashboard intentionally describes the current feature pages instead of
reimplementing their controls. Each entry maps to one visible tab in the
existing application.
"""

FEATURES = (
    {
        "id": "gripper",
        "icon": "grip",
        "title": "夹取搬运",
        "english": "MANIPULATION",
        "entry": "夹取",
        "accent": "cyan",
        "description": "夹爪、云台与视觉抓取流程的统一入口。",
        "capabilities": ("云台姿态", "夹爪开合", "视觉抓取", "动作预设", "画面预览"),
    },
    {
        "id": "remote",
        "icon": "gamepad",
        "title": "遥控驾驶",
        "english": "TELEOPERATION",
        "entry": "遥控",
        "accent": "blue",
        "description": "键盘遥控、速度档位与底盘运动管理。",
        "capabilities": ("键盘遥控", "速度档位", "横向移动", "紧急停止"),
    },
    {
        "id": "assistant",
        "icon": "bot",
        "title": "AI 助手",
        "english": "AI COPILOT",
        "entry": "AI 助手",
        "accent": "violet",
        "description": "自然语言操作、工具调用与会话记录。",
        "capabilities": ("自然语言指令", "语音输入", "工具调用", "动作确认", "会话日志"),
    },
    {
        "id": "cruise",
        "icon": "route",
        "title": "自动巡航",
        "english": "AUTO CRUISE",
        "entry": "巡航",
        "accent": "green",
        "description": "雷达、视觉与车道目标驱动的基础巡航。",
        "capabilities": ("雷达跟随", "车道巡航", "视觉跟随", "红绿灯停车"),
    },
    {
        "id": "mapping",
        "icon": "layers",
        "title": "远程建图",
        "english": "MAPPING",
        "entry": "建图",
        "accent": "gold",
        "description": "车辆远程建图、地图保存与节点检查。",
        "capabilities": ("远程建图", "地图保存", "节点检查", "地图预览"),
    },
    {
        "id": "navigation",
        "icon": "navigation",
        "title": "自主导航",
        "english": "NAVIGATION",
        "entry": "导航",
        "accent": "cyan",
        "description": "地图加载、路线规划、导航执行与避障。",
        "capabilities": ("地图加载", "单点导航", "多点路线", "导航避障", "红绿灯检查点", "任务日志"),
    },
    {
        "id": "terminal",
        "icon": "terminal",
        "title": "集成终端",
        "english": "TERMINAL",
        "entry": "终端",
        "accent": "steel",
        "description": "SSH 终端、远程目录与车端运行检查。",
        "capabilities": ("SSH 终端", "远程目录", "进程查看"),
    },
    {
        "id": "traffic",
        "icon": "traffic",
        "title": "红绿灯联动",
        "english": "TRAFFIC LINK",
        "entry": "红绿灯广播",
        "accent": "red",
        "description": "红绿灯识别、广播接收与导航检查点联动。",
        "capabilities": ("红绿灯识别", "信号接收", "导航检查点", "联动日志"),
    },
)
