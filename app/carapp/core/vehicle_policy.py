# -*- coding: utf-8 -*-
"""车辆配置的读取与迁移：把"配置里有什么"翻译成"要连哪几台车"。

这一层不碰网络、不碰界面，只做纯数据转换，因此可以完整离线验证：

    vehicle_specs(cfg)       每台车一条：id / 名称 / 接入方式 / 地址 / Wi-Fi / 是否自动连接
    auto_connect_specs(cfg)  启动时应该尝试连接的那几条
    migrate_to_vehicles(cfg) 旧结构（car + cars[]）→ 新结构（vehicles{active,items[]}）

"多车只能用 STA" 的准入判定不在这里，而在 :mod:`carapp.core.vehicle_registry`：
本层只负责如实描述配置，是否允许并行由注册表统一裁决。
"""

# 旧配置用 host/wifi_host/sta_host；新配置用 endpoints{...}
_ENDPOINT_KEYS = {"wired": "host", "wifi": "wifi_host", "sta": "sta_host"}
DEFAULT_TRANSPORT = "wired"


def profile_endpoints(profile):
    """把一台车的三种地址统一成 {"wired","wifi","sta"}，缺的留空串。"""
    profile = profile or {}
    endpoints = profile.get("endpoints") or {}
    result = {}
    for transport in ("wired", "wifi", "sta"):
        value = endpoints.get(transport) or profile.get(_ENDPOINT_KEYS[transport]) or ""
        result[transport] = str(value)
    return result


def _spec(profile, default_transport):
    profile = profile or {}
    profile_id = str(profile.get("id") or "").strip()
    endpoints = profile_endpoints(profile)
    transport = profile.get("transport") or default_transport or DEFAULT_TRANSPORT
    endpoint = endpoints.get(transport, "")
    return {
        "id": profile_id,
        "name": profile.get("name") or profile_id,
        "transport": transport,
        "endpoints": endpoints,
        "endpoint": endpoint,
        "sta_ssid": (profile.get("sta_ssid") or "") if transport == "sta" else "",
        "auto_connect": bool(profile.get("auto_connect", True)),
    }


def vehicle_specs(cfg):
    """配置里所有车辆；保持配置文件中的顺序（界面按这个顺序显示）。"""
    default_transport = ((cfg or {}).get("car") or {}).get("transport") or DEFAULT_TRANSPORT
    return [_spec(profile, default_transport)
            for profile in ((cfg or {}).get("cars") or []) if profile.get("id")]


def auto_connect_specs(cfg):
    """启动时值得尝试连接的车辆：开了自动连接、且该接入方式有地址。

    地址为空的车不参与（否则只会每 3 秒刷一次连接失败日志）；是否为 STA
    由注册表在真正加入会话时裁决。
    """
    return [spec for spec in vehicle_specs(cfg)
            if spec["auto_connect"] and spec["endpoint"]]


def migrate_to_vehicles(cfg):
    """生成新的 ``vehicles`` 配置块；**不修改 cfg**。

    L4 切换到新结构时只需把返回值写进配置，读写代码同步改用
    ``vehicles.active`` / ``vehicles.items``，旧的 ``car`` / ``cars`` 再删除。
    """
    car = (cfg or {}).get("car") or {}
    items = []
    for spec in vehicle_specs(cfg):
        items.append({
            "id": spec["id"],
            "name": spec["name"],
            "endpoints": dict(spec["endpoints"]),
            "transport": spec["transport"],
            "sta_ssid": spec["sta_ssid"],
            "auto_connect": spec["auto_connect"],
        })
    active = str(car.get("profile_id") or "")
    if active and active not in [item["id"] for item in items]:
        active = ""
    if not active and items:
        active = items[0]["id"]
    return {"active": active, "items": items}
