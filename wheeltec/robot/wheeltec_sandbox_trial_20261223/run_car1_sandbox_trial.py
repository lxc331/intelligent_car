#!/usr/bin/env python3
"""Host orchestrator for wheeltec-02 (Domain 1 / SN LOCAL_SN2_HERE) sandbox trial.

Modes:
  --self-test         Offline tests only (zero SSH, zero hardware).
  --preflight-only    Verify wheeltec-02 identity, frozen binaries, serial CLEAR, and read-only voltage.
  --localize-only     Deploy candidate, check voltage, start sensors+EKF+AMCL (cmd_vel blocked),
                      verify Node 1 localization & scan-map alignment, clean up and recheck ports.
  --run-authorized    Full authorized sandbox trial along 1 -> 123 -> 271 -> 250, stop at 250,
                      clean up, verify zero stray processes & serial CLEAR, write redacted evidence.
"""
from __future__ import annotations

import argparse
import base64
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
from typing import Any

from route_controller import CRUISE_DEFAULT, network_file

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parents[1]
VEHICLE_ID = "wheeltec-02"
DOMAIN_ID = 1
BOARD_SN = "LOCAL_SN2_HERE"
DDS_REMOTE = "/home/wheeltec/wheeltec_ros2/DISABLE_MULTICAST.xml"
DDS_SHA256 = "ef7b97aa97efb27cc8ecefd47218859030142570a14376e3be4e7fc907d79a2b"
BASE_EXE = "/home/wheeltec/vehicle_overlay_runs/LOCAL_OVERLAY2_HERE/build_runs/LOCAL_BASE2_HERE/install/turn_on_wheeltec_robot/lib/turn_on_wheeltec_robot/wheeltec_robot_node"
BASE_SHA256 = "b54b123cfe56ecb33176cd4ddba0c86f10c09eb5feb623503ae8930d67b22ba5"
LIDAR_EXE = "/home/wheeltec/vehicle_overlay_runs/LOCAL_OVERLAY2_HERE/build_runs/LOCAL_LIDAR2_HERE/install/lslidar_driver/lib/lslidar_driver/lslidar_driver_node"
LIDAR_SHA256 = "3b3167bc70c215bd020259dd3f416db8b618c155066c8564eb796ed527894b5d"
REMOTE_DIR = "/home/wheeltec/vehicle_audit_runs/sandbox_trial_20261223"

DEPLOY_FILES = [
    ("route_controller.py", HERE / "route_controller.py"),
    ("voltage_probe_readonly.py", HERE / "voltage_probe_readonly.py"),
    ("sandbox_trial_stack.launch.py", HERE / "sandbox_trial_stack.launch.py"),
    ("car1_trial_node.py", HERE / "car1_trial_node.py"),
    ("test_voltage.json", PROJECT_ROOT / "config/test_voltage.json"),
    ("road_network.yaml", network_file(PROJECT_ROOT)),
    ("amcl_params.yaml", PROJECT_ROOT / "config/amcl_params.yaml"),
    ("map/map.yaml", PROJECT_ROOT / "maps/sandbox_track_20261102_9610ae51/original/map.yaml"),
    ("map/map.pgm", PROJECT_ROOT / "maps/sandbox_track_20261102_9610ae51/original/map.pgm"),
]


def load_vehicle_profile(vehicle_id=VEHICLE_ID, serial=BOARD_SN, domain=DOMAIN_ID, *, known_hosts=None):
    adapter_dir = PROJECT_ROOT / "console/wheeltec_web_console_v01/adapter"
    if str(adapter_dir) not in sys.path:
        sys.path.insert(0, str(adapter_dir))
    from ssh_proxyjump import LAB_SSH_CONFIG_PATH, lab_profile

    ssh_bin = shutil.which("ssh")
    if not ssh_bin:
        raise RuntimeError("ssh binary not found")
    profile = lab_profile(vehicle_id, LAB_SSH_CONFIG_PATH, ssh_binary=ssh_bin, known_hosts=known_hosts)
    pins = profile.verify_public_pins()
    if (profile.vehicle_id != vehicle_id or profile.binding.board_sn != serial
            or profile.binding.domain_id != domain or not pins.get("dual_hop_pinned")):
        raise RuntimeError(f"{vehicle_id} strict dual-hop identity/hostkey verification failed")
    return profile


def _run_ssh(profile, script: str, *, timeout_s: float = 40.0) -> tuple[int, str, str]:
    argv = profile.build_ssh_options() + ["/bin/bash --noprofile --norc -s"]
    proc = subprocess.run(
        argv, input=script, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, timeout=timeout_s, check=False,
    )
    return proc.returncode, proc.stdout, proc.stderr


def _last_json(text: str) -> dict[str, Any]:
    dec = json.JSONDecoder()
    best = None
    best_end = -1
    for i, ch in enumerate(text):
        if ch != "{":
            continue
        try:
            obj, end = dec.raw_decode(text, i)
            if isinstance(obj, dict) and end > best_end:
                best, best_end = obj, end
        except json.JSONDecodeError:
            continue
    return best or {}


def _check_identity_and_ports(profile) -> dict[str, Any]:
    script = f"""set -eo pipefail
arch=$(uname -m); test "$arch" = aarch64
user=$(id -un); test "$user" = wheeltec
sn=$(tr -d '\\000' < /proc/device-tree/serial-number); test "$sn" = {BOARD_SN}
boot_id=$(cat /proc/sys/kernel/random/boot_id)
dds_sha=$(sha256sum {shlex.quote(DDS_REMOTE)} | awk '{{print $1}}'); test "$dds_sha" = {DDS_SHA256}
base_sha=$(sha256sum {shlex.quote(BASE_EXE)} | awk '{{print $1}}'); test "$base_sha" = {BASE_SHA256}
lidar_sha=$(sha256sum {shlex.quote(LIDAR_EXE)} | awk '{{print $1}}'); test "$lidar_sha" = {LIDAR_SHA256}
ports=""
for pair in '/dev/wheeltec_controller /dev/ttyCH343USB2' '/dev/wheeltec_IMU /dev/ttyCH343USB0' '/dev/wheeltec_lidar /dev/ttyCH343USB1'; do
  set -- $pair; alias=$1; expected=$2; target=$(readlink -f "$alias" 2>/dev/null || true)
  state=UNKNOWN
  if test "$target" = "$expected" && test -c "$target"; then
    if out=$(fuser "$alias" 2>&1); then state=BUSY
    elif test "$?" = 1 && test -z "$out"; then state=CLEAR
    fi
  fi
  ports="$ports $alias:$state"
done
python3 -c 'import json,sys; print(json.dumps({{"ok":True,"arch":sys.argv[1],"board_sn":sys.argv[2],"boot_id":sys.argv[3],"ports":dict(p.split(":") for p in sys.argv[4].split())}}))' "$arch" "$sn" "$boot_id" "$ports"
"""
    rc, out, err = _run_ssh(profile, script, timeout_s=25.0)
    data = _last_json(out)
    if rc != 0 or not data.get("ok"):
        raise RuntimeError(f"wheeltec-02 preflight failed (rc={rc}): {(out + err)[-600:]}")
    if any(v != "CLEAR" for v in data.get("ports", {}).values()):
        raise RuntimeError(f"Serial ports not all CLEAR: {data.get('ports')}")
    return data


def _deploy_candidate(profile, boot_id: str) -> dict[str, str]:
    expected_hashes: dict[str, str] = {}
    lines = [
        "set -eo pipefail",
        f'test "$(cat /proc/sys/kernel/random/boot_id)" = {shlex.quote(boot_id)}',
        f"test \"$(tr -d '\\000' < /proc/device-tree/serial-number)\" = {BOARD_SN}",
        f"mkdir -p {shlex.quote(REMOTE_DIR)}/map",
    ]
    for rel, local_path in DEPLOY_FILES:
        raw = local_path.read_bytes()
        expected_hashes[rel] = hashlib.sha256(raw).hexdigest()
        b64 = base64.b64encode(raw).decode("ascii")
        dst = f"{REMOTE_DIR}/{rel}"
        lines.append(f"printf '%s' {shlex.quote(b64)} | base64 -d > {shlex.quote(dst)}")
    lines.append(f"cd {shlex.quote(REMOTE_DIR)}")
    for rel, sha in expected_hashes.items():
        lines.append(f'test "$(sha256sum {shlex.quote(rel)} | awk \'{{print $1}}\')" = {sha}')
    lines.append('echo \'{"deployed":true}\'')
    rc, out, err = _run_ssh(profile, "\n".join(lines), timeout_s=30.0)
    if rc != 0 or not _last_json(out).get("deployed"):
        raise RuntimeError(f"Deploy failed (rc={rc}): {(out + err)[-600:]}")
    return expected_hashes


def _probe_voltage_readonly(profile, boot_id: str) -> dict[str, Any]:
    script = f"""set -eo pipefail
test "$(cat /proc/sys/kernel/random/boot_id)" = {shlex.quote(boot_id)}
test "$(tr -d '\\000' < /proc/device-tree/serial-number)" = {BOARD_SN}
exec /usr/bin/python3 -B {shlex.quote(REMOTE_DIR)}/voltage_probe_readonly.py --voltage-config {shlex.quote(REMOTE_DIR)}/test_voltage.json
"""
    rc, out, err = _run_ssh(profile, script, timeout_s=15.0)
    data = _last_json(out)
    data["rc"] = rc
    if not data:
        raise RuntimeError(f"Voltage probe produced no JSON (rc={rc}): {(out + err)[-400:]}")
    return data


def _independent_cleanup_check(profile, boot_id: str) -> dict[str, Any]:
    script = f"""set -eo pipefail
test "$(cat /proc/sys/kernel/random/boot_id)" = {shlex.quote(boot_id)}
test "$(tr -d '\\000' < /proc/device-tree/serial-number)" = {BOARD_SN}
python3 - <<'PY'
import json, os, pathlib, subprocess
names = ("wheeltec_robot_node", "lslidar_driver_node", "yesense_node_publisher", "ekf_node",
         "map_server", "amcl", "lifecycle_manager", "car1_trial_node.py", "sandbox_trial_stack.launch.py")
anc = set(); p = os.getpid()
while p > 1:
    anc.add(p)
    try: p = int(pathlib.Path(f"/proc/{{p}}/stat").read_text().rsplit(")", 1)[1].split()[1])
    except Exception: break
rem = []
for entry in pathlib.Path("/proc").iterdir():
    if not entry.name.isdigit() or int(entry.name) in anc: continue
    try: cmd = (entry / "cmdline").read_bytes().replace(b"\\0", b" ").decode(errors="ignore")
    except Exception: continue
    if any(n in cmd for n in names): rem.append(entry.name)
ports = {{}}
for alias, exp in [('/dev/wheeltec_controller', '/dev/ttyCH343USB2'),
                   ('/dev/wheeltec_IMU', '/dev/ttyCH343USB0'),
                   ('/dev/wheeltec_lidar', '/dev/ttyCH343USB1')]:
    target = os.path.realpath(alias)
    state = "UNKNOWN"
    if target == exp and os.path.exists(target):
        r = subprocess.run(["fuser", alias], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        state = "BUSY" if r.returncode == 0 else ("CLEAR" if r.returncode == 1 and not r.stdout.strip() and not r.stderr.strip() else "UNKNOWN")
    ports[alias] = state
print(json.dumps({{"ros_remaining": rem, "ports": ports, "all_clear": (not rem) and all(v == "CLEAR" for v in ports.values())}}))
PY
"""
    rc, out, err = _run_ssh(profile, script, timeout_s=15.0)
    data = _last_json(out)
    data["rc"] = rc
    return data


def _execute_remote_session(profile, boot_id: str, *, mode: str, speed: float,
                            max_run_s: float) -> tuple[int, dict[str, Any], str]:
    enable_cmd = "true" if mode == "run" else "false"
    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out_dir = f"/tmp/car1_sandbox_trial_{run_id}"
    script = f"""set -eo pipefail
test "$(cat /proc/sys/kernel/random/boot_id)" = {shlex.quote(boot_id)}
test "$(tr -d '\\000' < /proc/device-tree/serial-number)" = {BOARD_SN}
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
source /home/wheeltec/vehicle_overlay_runs/LOCAL_OVERLAY2_HERE/build_runs/LOCAL_BASE2_HERE/install/local_setup.bash
source /home/wheeltec/vehicle_overlay_runs/LOCAL_OVERLAY2_HERE/build_runs/LOCAL_LIDAR2_HERE/install/local_setup.bash
export ROS_DOMAIN_ID=1 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE={shlex.quote(DDS_REMOTE)}
export FASTDDS_DEFAULT_PROFILES_FILE={shlex.quote(DDS_REMOTE)}
export PYTHONDONTWRITEBYTECODE=1
mkdir -p {shlex.quote(out_dir)}

STACK_PID=""
cleanup() {{
  if [ -n "$STACK_PID" ]; then
    kill -INT -"$STACK_PID" 2>/dev/null || kill -INT "$STACK_PID" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do
      kill -0 "$STACK_PID" 2>/dev/null || break
      sleep 0.3
    done
    kill -TERM -"$STACK_PID" 2>/dev/null || true
    sleep 0.5
    kill -KILL -"$STACK_PID" 2>/dev/null || true
    wait "$STACK_PID" 2>/dev/null || true
  fi
}}
trap cleanup EXIT INT TERM

setsid ros2 launch {shlex.quote(REMOTE_DIR)}/sandbox_trial_stack.launch.py \
  map_yaml:={shlex.quote(REMOTE_DIR)}/map/map.yaml \
  amcl_params:={shlex.quote(REMOTE_DIR)}/amcl_params.yaml \
  enable_cmd_vel:={enable_cmd} > {shlex.quote(out_dir)}/stack.log 2>&1 &
STACK_PID=$!

sleep 3
set +e
/usr/bin/python3 -B {shlex.quote(REMOTE_DIR)}/car1_trial_node.py \
  --mode {shlex.quote(mode)} \
  --road-network {shlex.quote(REMOTE_DIR)}/road_network.yaml \
  --map-yaml {shlex.quote(REMOTE_DIR)}/map/map.yaml \
  --voltage-config {shlex.quote(REMOTE_DIR)}/test_voltage.json \
  --output-dir {shlex.quote(out_dir)} \
  --speed {speed:.3f} \
  --max-run-s {max_run_s:.1f}
NODE_RC=$?
set -e
cleanup
STACK_PID=""
echo "===TRAJ_BEGIN==="
cat {shlex.quote(out_dir)}/trajectory.jsonl 2>/dev/null || true
echo "===TRAJ_END==="
echo "===STACKLOG_BEGIN==="
tail -n 60 {shlex.quote(out_dir)}/stack.log 2>/dev/null || true
echo "===STACKLOG_END==="
exit $NODE_RC
"""
    rc, out, err = _run_ssh(profile, script, timeout_s=max_run_s + 55.0)
    traj = ""
    stack_tail = ""
    if "===STACKLOG_BEGIN===" in out and "===STACKLOG_END===" in out:
        stack_tail = out.split("===STACKLOG_BEGIN===", 1)[1].split("===STACKLOG_END===", 1)[0].strip()
    if "===TRAJ_BEGIN===" in out and "===TRAJ_END===" in out:
        traj = out.split("===TRAJ_BEGIN===", 1)[1].split("===TRAJ_END===", 1)[0].strip()
        head = out.split("===TRAJ_BEGIN===", 1)[0]
    else:
        head = out
    result = _last_json(head)
    if not result:
        result = {"outcome": "REMOTE_ERROR", "rc": rc, "tail": (out + "\n" + err)[-1200:]}
    if result.get("outcome") not in ("LOCALIZED_OK", "GOAL_REACHED") and stack_tail:
        result["stack_log_tail"] = stack_tail[-1800:]
    return rc, result, traj


def _save_evidence(mode: str, summary: dict[str, Any], traj_jsonl: str) -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    ev_dir = PROJECT_ROOT / "evidence" / f"physical1_sandbox_trial_{stamp}"
    ev_dir.mkdir(parents=True, exist_ok=False)
    (ev_dir / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    if traj_jsonl:
        (ev_dir / "trajectory.jsonl").write_text(traj_jsonl + "\n", encoding="utf-8")
    sums = []
    for p in sorted(ev_dir.iterdir()):
        if p.is_file():
            sums.append(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.name}")
    (ev_dir / "SHA256SUMS").write_text("\n".join(sums) + "\n", encoding="utf-8")
    return ev_dir


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--self-test", action="store_true")
    group.add_argument("--preflight-only", action="store_true")
    group.add_argument("--localize-only", action="store_true")
    group.add_argument("--run-authorized", action="store_true")
    parser.add_argument("--speed", type=float, default=CRUISE_DEFAULT)
    parser.add_argument("--max-run-s", type=float, default=35.0)
    args = parser.parse_args()
    if not 0 < args.speed <= CRUISE_DEFAULT:
        parser.error("有限路线只使用常规速度，最高 0.10 m/s")

    if args.self_test:
        proc = subprocess.run([sys.executable, "-B", str(HERE / "test_sandbox_trial.py")], check=False)
        return proc.returncode

    profile = load_vehicle_profile()
    preflight = _check_identity_and_ports(profile)
    boot_id = preflight["boot_id"]
    deployed = _deploy_candidate(profile, boot_id)
    voltage = _probe_voltage_readonly(profile, boot_id)

    summary: dict[str, Any] = {
        "vehicle": "wheeltec-02 / vehicle2 / Domain 1",
        "board_sn": BOARD_SN,
        "boot_id": boot_id,
        "route": [1, 123, 271, 250],
        "preflight": preflight,
        "deployed_hashes": deployed,
        "prestart_voltage_probe": voltage,
        "physical_wheel_observation": "PENDING_USER_CONFIRMATION",
    }

    if args.preflight_only:
        cleanup = _independent_cleanup_check(profile, boot_id)
        summary["mode"] = "preflight-only"
        summary["cleanup"] = cleanup
        ev_dir = _save_evidence("preflight", summary, "")
        summary["evidence_dir"] = str(ev_dir)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 0 if voltage.get("allows_motion") and cleanup.get("all_clear") else 1

    if not voltage.get("allows_motion"):
        cleanup = _independent_cleanup_check(profile, boot_id)
        summary["mode"] = "run" if args.run_authorized else "localize-only"
        summary["aborted_before_stack"] = f"prestart_voltage_{voltage.get('level')}"
        summary["cleanup"] = cleanup
        ev_dir = _save_evidence("blocked", summary, "")
        summary["evidence_dir"] = str(ev_dir)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 2

    mode = "run" if args.run_authorized else "localize-only"
    rc, trial_res, traj = _execute_remote_session(
        profile, boot_id, mode=mode, speed=args.speed, max_run_s=args.max_run_s
    )
    cleanup = _independent_cleanup_check(profile, boot_id)
    summary["mode"] = mode
    summary["trial_rc"] = rc
    summary["trial_result"] = trial_res
    summary["cleanup"] = cleanup
    ev_dir = _save_evidence(mode, summary, traj)
    summary["evidence_dir"] = str(ev_dir)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    ok_outcomes = ("LOCALIZED_OK", "GOAL_REACHED")
    return 0 if trial_res.get("outcome") in ok_outcomes and cleanup.get("all_clear") else 1


if __name__ == "__main__":
    raise SystemExit(main())
