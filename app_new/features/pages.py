"""Stable page routes exposed by the dashboard shell.

The four destinations are navigation contracts. Their real page bodies can be
added later without changing the dashboard matrix or URL structure.
"""

PAGE_ROUTES = (
    {
        "id": "basic_control",
        "hash": "#/basic-control",
        "title": "基础功能",
        "short_title": "基础功能",
        "english": "BASIC FUNCTIONS",
        "icon": "gamepad",
        "accent": "cyan",
        "description": "底盘遥控、速度档位与运动安全入口。",
        "legacy_entries": ("遥控", "巡航"),
        "capabilities": ("底盘遥控", "速度档位", "横移控制", "紧急停止"),
    },
    {
        "id": "sandbox",
        "hash": "#/sandbox",
        "title": "沙盘生态",
        "short_title": "沙盘生态",
        "english": "SANDBOX ECOSYSTEM",
        "icon": "layers",
        "accent": "green",
        "description": "沙盘地图、场景任务、路线与设备联动。",
        "legacy_entries": ("建图", "导航"),
        "capabilities": ("沙盘地图", "场景配置", "路线任务", "设备联动"),
    },
    {
        "id": "assistant",
        "hash": "#/ai-assistant",
        "title": "AI助手",
        "short_title": "AI助手",
        "english": "AI COPILOT",
        "icon": "bot",
        "accent": "violet",
        "description": "自然语言交互、工具调用与动作确认。",
        "legacy_entries": ("AI 助手",),
        "capabilities": ("会话交互", "语音输入", "工具调用", "动作确认", "上下文日志"),
    },
    {
        "id": "real_navigation",
        "hash": "#/real-navigation",
        "title": "实景导航",
        "short_title": "实景导航",
        "english": "REAL-WORLD NAVIGATION",
        "icon": "navigation",
        "accent": "gold",
        "description": "真实地图加载、目标点导航与避障执行。",
        "legacy_entries": ("导航", "红绿灯广播"),
        "capabilities": ("地图选择", "目标点导航", "路线执行", "导航避障", "红绿灯联动"),
    },
    {
        "id": "terminal",
        "hash": "#/integrated-terminal",
        "title": "集成终端",
        "short_title": "集成终端",
        "english": "INTEGRATED TERMINAL",
        "icon": "terminal",
        "accent": "steel",
        "description": "车端 SSH、命令交互与远程目录入口。",
        "legacy_entries": ("终端",),
        "capabilities": ("SSH 终端", "命令交互", "远程目录", "连接状态"),
    },
)
