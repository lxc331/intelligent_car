#!/bin/bash
# Run on the Jetson in a fresh shell. Its HTTP server is reached through SSH forwarding.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
case "${1:-}" in
  2)
    vehicle=wheeltec-02
    overlay=LOCAL_OVERLAY2_HERE
    base=LOCAL_BASE2_HERE
    lidar=LOCAL_LIDAR2_HERE
    amcl="$PWD/amcl_params.yaml"
    # Distances are measured from the laser. Allow for the nose and coasting.
    vehicle_args=(--obstacle-stop-m 0.45)
    ;;
  1)
    vehicle=wheeltec-01
    overlay=LOCAL_OVERLAY1_HERE
    base=LOCAL_BASE1_HERE
    lidar=LOCAL_LIDAR1_HERE
    amcl="$HOME/vehicle_overlay_runs/$overlay/LOCAL_TOOLS1_HERE/LOCAL_LOC1_HERE/amcl_params.yaml"
    vehicle_args=(--obstacle-stop-m 0.45)
    ;;
  *) echo "用法：bash start_cruise.sh 车贴号(1 或 2)" >&2; exit 2 ;;
esac
shift
enable_control=true
for option in "$@"; do
  case "$option" in
    --monitor-only) enable_control=false ;;
    --swap-signal-axes) [[ "$vehicle" == wheeltec-02 ]] || exit 2 ;;
    --swap-red-green|--no-swap-red-green|--regular-only|--legacy-obstacle) ;;
    --stop-250-m=0.05|--stop-250-m=0.10|--stop-250-m=0.15|--stop-250-m=0.20|--stop-250-m=0.27) ;;
    --bend-assist) [[ -r wheeltec_bends.json ]] || { echo "缺少旧车弯道配置" >&2; exit 2; } ;;
    --start-node=1|--start-node=278|--traffic-lights|--no-traffic-lights|--start-estopped|--rear-verified) ;;
    --manual-trial=0.18|--manual-trial=0.20|--manual-trial=0.25) ;;
    --cruise-trial=0.12|--cruise-trial=0.15|--cruise-trial=0.20|--cruise-trial=0.25|--cruise-trial=0.28|--cruise-trial=0.30) ;;
    *) echo "未知启动参数" >&2; exit 2 ;;
  esac
done

read -r domain serial port < <(/usr/bin/python3 -B -c \
  'import sys; from cruise_control import CARS; print(*CARS[sys.argv[1]][1:])' "$vehicle")
if [[ $(tr -d '\000\n' < /proc/device-tree/serial-number) != "$serial" ]]; then
  echo "车贴选择与板卡序列号不符，未启动驱动" >&2
  exit 1
fi
command -v fuser >/dev/null
listeners=$(ss -ltnH "sport = :$port")
[[ -z "$listeners" ]] || { echo "车端 $port 已被占用，未启动驱动" >&2; exit 1; }
for device in /dev/wheeltec_controller /dev/wheeltec_IMU /dev/wheeltec_lidar; do
  if [[ ! -c "$device" ]] || fuser -s "$device"; then
    echo "设备缺失或已被占用，未启动驱动 $device" >&2
    exit 1
  fi
done
build="$HOME/vehicle_overlay_runs/$overlay/build_runs"
source /opt/ros/humble/setup.bash
source "$HOME/wheeltec_ros2/install/setup.bash"
source "$build/$base/install/local_setup.bash"
source "$build/$lidar/install/local_setup.bash"
export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/wheeltec_ros2/DISABLE_MULTICAST.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
export PYTHONDONTWRITEBYTECODE=1

map="$PWD/map/map.yaml"
for file in "$map" map/map.pgm map/roads.pgm map/keepout.pgm "$amcl" road_network.yaml road_planner.py test_voltage.json; do
  [[ -r "$file" ]] || { echo "缺少 $file" >&2; exit 1; }
done

# Only signal process groups created by this invocation. Give the controller
# time to send its final zero frames before stopping the driver stack.
stop_group() {
  local pid="$1" sig="$2" i
  [[ -n "$pid" ]] || return 0
  kill -"$sig" -- "-$pid" 2>/dev/null || return 0
  for ((i=0; i<40; i++)); do
    kill -0 -- "-$pid" 2>/dev/null || return 0
    sleep 0.1
  done
  kill -KILL -- "-$pid" 2>/dev/null || true
}
shutdown_cruise() {
  trap '' INT TERM HUP
  # A lost SSH PTY can return EIO even for an echo. Never let a failed
  # diagnostic or lifecycle call abort cleanup of the detached driver group.
  set +e
  exec </dev/null >/dev/null 2>&1
  stop_group "${controller:-}" TERM
  if [[ -n "${stack:-}" ]]; then
    local i manager
    # After the controller's final zero frames, let AMCL and map_server
    # release their ROS resources while their contexts are still valid.
    # Skip this extra wait on a controller crash or ambiguous ownership.
    manager=$(pgrep -f '^([^[:space:]]*/)?lifecycle_manager .*__node:=bench_map_lifecycle([[:space:]]|$)' || true)
    if [[ -n "${controller:-}" && "$manager" =~ ^[0-9]+$ ]] &&
        ! kill -0 "$controller" 2>/dev/null && wait "$controller" 2>/dev/null &&
        [[ $(readlink "/proc/$manager/cwd") == "$PWD" ]] &&
        [[ $(ps -o pgid= -p "$manager" | tr -d ' ') == "$stack" ]]; then
      env --default-signal=TERM timeout -k 1s 4s ros2 service call /bench_map_lifecycle/manage_nodes \
        nav2_msgs/srv/ManageLifecycleNodes '{command: 4}' </dev/null ||
        echo "定位服务关闭未确认，继续退出本次驱动" >&2
    fi
    # ros2 launch forwards INT. Signal the group only if it fails to finish.
    kill -INT "$stack" 2>/dev/null || true
    for ((i=0; i<40; i++)); do
      kill -0 -- "-$stack" 2>/dev/null || return 0
      sleep 0.1
    done
    stop_group "$stack" TERM
  fi
}
trap shutdown_cruise EXIT
trap 'exit 130' INT TERM HUP
setsid env --default-signal=INT ros2 launch "$PWD/sandbox_trial_stack.launch.py" map_yaml:="$map" \
  amcl_params:="$amcl" enable_cmd_vel:="$enable_control" &
stack=$!
setsid /usr/bin/python3 -B car1_trial_node.py --mode cruise --vehicle-id "$vehicle" \
  --host 127.0.0.1 --port "$port" --map-yaml "$map" --road-network road_network.yaml \
  --voltage-config test_voltage.json "${vehicle_args[@]}" "$@" &
controller=$!
wait -n "$stack" "$controller"
