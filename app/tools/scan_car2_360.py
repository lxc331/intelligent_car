"""只读采集 2 号车的一圈 /scan_raw，按车头 0°、逆时针每度列出最近回波。"""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import threading
import time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from carapp.config import CONFIG_DIR, CONFIG_PATH
from carapp.core.connection_profiles import get_profile
from carapp.core.credentials import local_password
from carapp.core.laser_scan import LaserMonitor
from carapp.core.realtime_ros import RealtimeRosDelivery
from carapp.core.rosbridge import RosBridge
from carapp.core.vehicle_factory import resolve_endpoint
from carapp.core.vehicle_identity import verify_vehicle_identity
from carapp.features.base import Feature


CAR_ID = "HW-A0857935"
TOPIC = "/scan_raw"


def car2_endpoint(cfg):
    """不跟随 App 的当前车辆；DHCP 地址可能换车，订阅前核对实机序列号。"""
    host = resolve_endpoint(get_profile(cfg, CAR_ID), "sta").strip()
    if not host:
        raise ValueError("请先在 App 中保存 2 号车的 STA 地址")
    terminal = cfg.get("terminal") or {}
    result = verify_vehicle_identity(
        host, terminal.get("username") or "pi", local_password(),
        port=int(terminal.get("port") or 22),
        known_hosts=str(Path(CONFIG_DIR) / "ssh_known_hosts"))
    if not result["ok"]:
        raise RuntimeError(f"{host} 身份核对失败：{result['detail']}")
    if result["identity"] != CAR_ID:
        raise RuntimeError(f"{host} 实际为 {result['identity']}，不是 2 号车，已取消订阅")
    return host, int(cfg.get("car", {}).get("ws_port", 9090))


class ScanProbe(Feature):
    """独立的实时接收器，不启动 App、视频或运动控制。"""

    def __init__(self):
        super().__init__(None)
        self.monitor = LaserMonitor()
        self.changed = threading.Event()

    def realtime_ros_handlers(self):
        return {TOPIC: self.receive}

    def receive(self, msg, received_at):
        if self.monitor.update(msg, received_at):
            self.changed.set()

    def reset_realtime_ros(self):
        self.monitor.reset()
        self.changed.clear()


def read_scan(host, port, timeout):
    probe = ScanProbe()
    delivery = RealtimeRosDelivery()
    handlers = {topic: (cb,) for topic, cb in probe.realtime_ros_handlers().items()}
    delivery.begin(1, handlers, (probe.reset_realtime_ros,))
    bridge = RosBridge(
        host, port, label=CAR_ID,
        on_status=lambda connected, detail="": delivery.set_connected(1, connected),
        on_message=lambda topic, msg: delivery.deliver(1, topic, msg, time.monotonic()),
        log=lambda message: print(message, file=sys.stderr))
    try:
        bridge.subscribe(TOPIC, throttle_ms=100)
        bridge.start()
        deadline = time.monotonic() + timeout
        reason = "未收到 /scan_raw"
        while probe.changed.wait(max(0, deadline - time.monotonic())):
            probe.changed.clear()
            scan = probe.monitor.snapshot()
            if not scan["error"]:
                step = scan["angle_increment"]
                # 兼容末尾包含或不包含起始角的两种全周表示。
                if abs(len(scan["ranges"]) * step - math.tau) <= step + 1e-5:
                    return scan
                reason = "扫描未覆盖完整一圈"
            else:
                reason = scan["error"]
            if time.monotonic() >= deadline:
                break
        if not bridge.connected:
            reason = f"无法连接 rosbridge {host}:{port}"
        raise TimeoutError(f"等待雷达超时：{reason}")
    finally:
        delivery.invalidate()
        bridge.unsubscribe(TOPIC)
        bridge.stop()


def nearest_by_degree(scan):
    """每个角度覆盖左右各半度；同一格取最近点，不跨空格插值。"""
    distances = [None] * 360
    for index, value in enumerate(scan["ranges"]):
        if value is None or not scan["range_min"] <= value <= scan["range_max"]:
            continue
        angle = scan["angle_min"] + index * scan["angle_increment"]
        degree = math.floor(math.degrees(angle) + 0.5) % 360
        if distances[degree] is None or value < distances[degree]:
            distances[degree] = value
    return distances


def show(distances):
    def label(degree):
        value = distances[degree]
        return "--" if value is None else f"{value:.3f}"

    valid = [d for d, value in enumerate(distances) if value is not None]
    print("单位：米（从雷达中心算起），每度取最近回波；-- 表示无有效读数。")
    for offset, names in ((0, ("前", "左", "后", "右")), (45, ("左前", "左后", "右后", "右前"))):
        print("  ".join(f"{name} {d}°: {label(d)}" for d, name in zip(range(offset, 360, 90), names)))
    if valid:
        closest = min(distances[d] for d in valid)
        angles = [d for d in valid if distances[d] == closest]
        where = "、".join(f"{d}°" for d in angles[:4])
        if len(angles) > 4:
            where += f" 等 {len(angles)} 个方向"
        print(f"最近回波：{where}，{closest:.3f} 米；有读数的方向：{len(valid)}/360")
    else:
        print("整圈无有效回波，不能据此判断周围无障碍物。")
    print("角度    " + "".join(f"{'+' + str(d):>7}" for d in range(10)))
    for start in range(0, 360, 10):
        print(f"{start:03d}°    " + "".join(f"{label(d):>7}" for d in range(start, start + 10)))


def save_csv(path, distances):
    with path.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("angle_deg", "distance_m"))
        for degree, value in enumerate(distances):
            writer.writerow((degree, "" if value is None else f"{value:.3f}"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=8, help="等待雷达帧的秒数（默认 8）")
    parser.add_argument("--csv", type=Path, help="另存 360 行角度和距离，不覆盖已有文件")
    args = parser.parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为有限正数")
    try:
        cfg = json.loads(Path(CONFIG_PATH).read_text(encoding="utf-8-sig"))
        host, port = car2_endpoint(cfg)
        scan = read_scan(host, port, args.timeout)
        received = datetime.fromtimestamp(time.time() - (time.monotonic() - scan["received_at"]))
        print(f"2 号车 {CAR_ID} | {host} | 接收时间 {received:%Y-%m-%d %H:%M:%S}"
              f" | 原始测点 {len(scan['ranges'])}")
        distances = nearest_by_degree(scan)
        show(distances)
        if args.csv:
            save_csv(args.csv, distances)
            print(f"已保存：{args.csv}")
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"测距脚本：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
