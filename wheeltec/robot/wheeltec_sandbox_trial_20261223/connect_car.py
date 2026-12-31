"""Workstation entry point for a physical car. Upload a fresh copy and start idle."""
from __future__ import annotations

import argparse
import io
import os
from pathlib import Path
import re
import socket
import subprocess
import tarfile

from cruise_control import CARS
from route_controller import CRUISE_TRIALS, MANUAL_TRIALS, NETWORKS, START_POSES, network_file
from run_car1_sandbox_trial import DEPLOY_FILES, HERE, PROJECT_ROOT, load_vehicle_profile


def cruise_bundle(sticker, network="current", *, voltage_only=False):
    files = dict(DEPLOY_FILES)
    files["road_network.yaml"] = network_file(PROJECT_ROOT, network)
    if network != "legacy":
        for name in ("sandbox.json", "wheeltec_bends.json", "traffic_checkpoints.json", "right_loop_preset.json"):
            candidate = files["road_network.yaml"].with_name(name)
            if candidate.is_file() or name in ("sandbox.json", "wheeltec_bends.json"):
                files[name] = candidate
    for layer in ("roads.pgm", "keepout.pgm"):
        files["map/" + layer] = files["map/map.pgm"].with_name(layer)
    if not voltage_only:
        files.pop("voltage_probe_readonly.py")
    if sticker == "1":
        # Sticker 1 uses the localization parameters on its own Jetson.
        files.pop("amcl_params.yaml")
    for name in ("cruise_control.py", "cruise_follow.py", "road_planner.py", "start_cruise.sh"):
        files[name] = HERE / name
    if voltage_only:
        files = {k: files[k] for k in ("route_controller.py", "voltage_probe_readonly.py", "test_voltage.json")}
    data = io.BytesIO()
    with tarfile.open(fileobj=data, mode="w:gz") as archive:
        for name, path in files.items():
            archive.add(path, arcname=name, recursive=False)
    return data.getvalue()


def ssh_error(profile, stderr):
    # A timed out jump may look like a target-side handshake failure in OpenSSH.
    from ssh_proxyjump import classify_ssh_failure

    jump = profile.jump_host
    reason, detail = classify_ssh_failure(stderr, connect_host=profile.connect_host,
                                          jump_host=jump.host if jump else None)
    if jump and reason in ("ssh_handshake_incomplete", "ssh_transport_failed", "ssh_jump_tcp_failed"):
        try:
            with socket.create_connection((jump.host, jump.port), timeout=2):
                pass
        except OSError:
            return "笔电跳板 SSH 不可达，请检查笔电网络、Tailscale 和 SSH 服务"
    return detail


def main():
    parser = argparse.ArgumentParser(description="上传至实车临时目录，启动待机节点并保持 SSH 转发")
    parser.add_argument("sticker", choices=("1", "2"), help="车身贴纸号，1 对应大屏 3，2 对应大屏 4")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="只读检查 SSH、板卡、串口占用和服务端口，随后退出")
    mode.add_argument("--check-voltage", action="store_true", help="核对身份与占用后仅短读底盘电压，不启动驱动或转发")
    parser.add_argument("--start-node", type=int, choices=START_POSES, default=1,
                        help="单车默认 1 朝 123，双车时车贴 1 号可指定 278 朝 296")
    parser.add_argument("--network", choices=NETWORKS, default="current",
                        help="须与 8780 一致，默认 dc2be242，previous 为 10dee651，legacy 为 88e73312")
    parser.add_argument("--traffic-lights", action=argparse.BooleanOptionalAction,
                        help="覆盖随车默认的 UDP 8765 信号灯开关")
    mapping = parser.add_mutually_exclusive_group()
    mapping.add_argument("--swap-red-green", action=argparse.BooleanOptionalAction,
                         help="默认在车端将 UDP 8765 的 H、V 红绿互换以对齐沙盘实灯，黄灯不变。可用 --no-swap-red-green 保持原始报文色")
    mapping.add_argument("--swap-signal-axes", action="store_true",
                         help="仅在实物 2 号车确认两轴互换时启用，250 看 V、296 看 H")
    parser.add_argument("--stop-250-m", type=float, choices=(0.05, 0.10, 0.15, 0.20, 0.27),
                        help="仅调整原速单圈 271 → 250 的定位点判停距离，默认 0.27 m")
    mode.add_argument("--start-estopped", action="store_true", help="启动时锁存急停，复位后保持待机")
    mode.add_argument("--monitor-only", action="store_true", help="只看实车传感器和定位，隔离底盘速度输入并禁止复位")
    parser.add_argument("--legacy-obstacle", action="store_true", help="使用原扇区停车，不做跟车限速；保留新帧放行保护")
    parser.add_argument("--rear-verified", action="store_true", help="仅在本车后向感知现场验证通过后，本次连接允许按住 S 直线倒车")
    parser.add_argument("--bend-assist", action="store_true", help="按当前路网的有向路段启用旧车弯道修正，两车均可选")
    trial = parser.add_mutually_exclusive_group()
    trial.add_argument("--regular-only", action="store_true", help="关闭新路网单车直行试验档")
    trial.add_argument("--manual-trial", type=float, choices=MANUAL_TRIALS, help="仅开放指定的手动直行试验档，仍需在网页选择")
    trial.add_argument("--cruise-trial", type=float, choices=CRUISE_TRIALS, help="仅开放指定的巡航直道试验档，仍需在网页选择")
    parser.add_argument("--known-hosts", type=Path, help="本次连接使用的已核实公钥记录，保留原 SSH 别名")
    args = parser.parse_args()
    if args.bend_assist and args.network == "legacy":
        parser.error("--bend-assist 不适用于 legacy 路网")
    if args.stop_250_m is not None and (args.network == "legacy" or args.traffic_lights is False
                                      or (args.sticker == "1" and not args.traffic_lights)):
        parser.error("--stop-250-m 需要开启灯控且非 legacy 路网")
    if (args.swap_red_green is not None or args.swap_signal_axes) and (
            args.traffic_lights is False or (args.sticker == "1" and not args.traffic_lights)
            or args.check or args.check_voltage or (args.swap_signal_axes and args.sticker != "2")):
        parser.error("灯色选项需要启用信号灯监听，换轴仅适用于车贴 2 号")
    vehicle = f"wheeltec-0{args.sticker}"
    _, domain, serial, port = CARS[vehicle]
    profile = load_vehicle_profile(vehicle, serial, domain, known_hosts=args.known_hosts)
    ssh = profile.build_ssh_options()
    # Verify the board before writing any files. Never overwrite a previous run.
    verify = f"""set -e
test "$(id -un)" = {profile.user}
test "$(tr -d '\\000\\n' < /proc/device-tree/serial-number)" = {serial} ||
    exit 71
"""
    if args.check or args.check_voltage:
        command = verify + f"""echo '车贴 {args.sticker} 号 · SSH 与板卡匹配 · 预设 Domain {domain} · SN {serial}'
command -v fuser >/dev/null
busy=0
for dev in /dev/wheeltec_controller /dev/wheeltec_IMU /dev/wheeltec_lidar; do
    if ! test -c "$dev"; then echo "$dev 缺失"; busy=1
    elif fuser -s "$dev"; then echo "$dev 占用中"; busy=1
    else echo "$dev → $(readlink -f "$dev") 空闲"; fi
done
listeners=$(ss -ltnH 'sport = :{port}')
if test -n "$listeners"; then echo '车端 {port} 正在监听'; busy=1
else echo '车端 {port} 未监听'; fi
"""
        if args.check:
            command += "test \"$busy\" = 0 || exit 72\n"
        if args.check_voltage:
            command += f"""test "$busy" = 0 || exit 72
work=$(mktemp -d /tmp/wheeltec-voltage.XXXXXXXX)
tar -xzf - -C "$work"
cd "$work"
fuser -s /dev/wheeltec_controller && exit 72
exec /usr/bin/python3 -B voltage_probe_readonly.py --vehicle-id {vehicle} --voltage-config test_voltage.json
"""
    else:
        command = verify + """work=$(mktemp -d /tmp/wheeltec-cruise.XXXXXXXX)
tar -xzf - -C "$work"
echo "$work"
"""
    try:
        bundle = b"" if args.check else cruise_bundle(args.sticker, args.network, voltage_only=args.check_voltage)
        result = subprocess.run([*ssh, command], input=bundle,
                                capture_output=True, timeout=45)
    except subprocess.TimeoutExpired:
        raise SystemExit("SSH 等待超时，未启动驱动") from None
    if result.returncode == 255:
        raise SystemExit(ssh_error(profile, result.stderr.decode(errors="replace")))
    if result.returncode == 71:
        raise SystemExit("车贴与板卡不匹配，已中止")
    remote = result.stdout.decode().strip()
    if args.check or args.check_voltage:
        print(remote, flush=True)
        if args.check and result.returncode == 72:
            raise SystemExit("设备缺失、占用或车端已监听，未启动驱动")
        if args.check_voltage and result.returncode in (2, 3, 72):
            raise SystemExit({2: "电压帧不足或无效", 3: "低电压，请停车充电", 72: "设备缺失或占用，未读电压"}[result.returncode])
        if result.returncode:
            raise SystemExit("车端只读检查未完成")
        return
    if result.returncode or not re.fullmatch(r"/tmp/wheeltec-cruise\.[A-Za-z0-9]{8}", remote):
        raise SystemExit("未确认上传成功，未启动驱动")

    # A PTY delivers hangup on disconnect. The two forwarding ports exclude the simulator.
    local = port + 10000
    ssh.remove("-T")
    ssh[1:1] = ["-tt", "-o", "ExitOnForwardFailure=yes", "-L", f"127.0.0.1:{local}:127.0.0.1:{port}"]
    command = f"cd {remote} && exec bash start_cruise.sh {args.sticker} --start-node={args.start_node}"
    if args.traffic_lights is not None:
        command += " --traffic-lights" if args.traffic_lights else " --no-traffic-lights"
    if args.start_estopped:
        command += " --start-estopped"
    if args.rear_verified and not args.monitor_only:
        command += " --rear-verified"
    if not args.monitor_only:
        if args.legacy_obstacle:
            command += " --legacy-obstacle"
        if args.bend_assist:
            command += " --bend-assist"
        if args.regular_only:
            command += " --regular-only"
        if args.manual_trial:
            command += f" --manual-trial={args.manual_trial:.2f}"
        if args.cruise_trial:
            command += f" --cruise-trial={args.cruise_trial:.2f}"
    if args.swap_red_green is not None:
        command += " --swap-red-green" if args.swap_red_green else " --no-swap-red-green"
    if args.swap_signal_axes:
        command += " --swap-signal-axes"
    if args.stop_250_m is not None:
        command += f" --stop-250-m={args.stop_250_m:.2f}"
    if args.monitor_only:
        command += " --monitor-only"
    print(f"车贴 {args.sticker} 号 · {args.start_node} → {START_POSES[args.start_node][0]} · "
          f"路网 {NETWORKS[args.network]} · 127.0.0.1:{local} · {remote} · Ctrl+C 退出", flush=True)
    os.execvp(ssh[0], [*ssh, command])


if __name__ == "__main__":
    main()
