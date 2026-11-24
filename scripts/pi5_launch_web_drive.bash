#!/usr/bin/env bash
# Single-command supervised bringup for Kenny's Mapping Debugger stack:
#   1. LiDAR + Astra Pro + SLAM (pi5_web_mapping.launch.py)
#   2. Nav2 Collision Monitor + lifecycle manager (configs/pi5-web-collision.yaml)
#   3. Guarded drive bridge (pi5_nav2_drive.py; --drive required for powered drive)
#   4. Local-only Web Debugger at http://127.0.0.1:8765/
#
# Usage:
#   bash scripts/pi5_launch_web_drive.bash           # monitor-only (no motor power)
#   bash scripts/pi5_launch_web_drive.bash --drive   # supervised floor test
#
# Override USB paths via KENNY_LIDAR_PATH, KENNY_LEFT_WHEEL_PATH, KENNY_RIGHT_WHEEL_PATH.
# Press Ctrl+C to stop all five containers cleanly.
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
drive_flag=()
open_browser=1
while (( $# )); do
    case "$1" in
        --drive) drive_flag=(--drive --startup-pwm 190); shift ;;
        --no-browser) open_browser=0; shift ;;
        -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
        *) printf 'Unknown argument: %s\n' "$1" >&2; exit 2 ;;
    esac
done

if (( EUID == 0 )); then
    printf 'Run as your normal user (e.g. kenny), not root.\n' >&2
    exit 1
fi

lidar=${KENNY_LIDAR_PATH:-/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2.4:1.0-port0}
left=${KENNY_LEFT_WHEEL_PATH:-/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0}
right=${KENNY_RIGHT_WHEEL_PATH:-/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0}

for label_path in "LiDAR:$lidar" "Left ESP32:$left" "Right ESP32:$right"; do
    label=${label_path%%:*}
    path=${label_path#*:}
    if [[ ! -e $path ]]; then
        printf 'Missing %s device: %s\n' "$label" "$path" >&2
        exit 1
    fi
done

# Authenticate sudo once upfront so all five containers start without extra prompts.
sudo -v

logdir="$repo/artifacts/pi5/web-drive-logs"
mkdir -p "$logdir"
containers=(kenny-wd-mapping kenny-wd-collision_monitor kenny-wd-lifecycle_manager kenny-wd-drive_bridge kenny-wd-web_debugger)
# Remove any leftover web-drive containers from a previous run.
sudo podman rm -f "${containers[@]}" >/dev/null 2>&1 || true

pids=()
cleanup() {
    trap - INT TERM EXIT
    printf '\nStopping Kenny web-drive stack...\n'
    sudo podman rm -f "${containers[@]}" >/dev/null 2>&1 || true
    for pid in "${pids[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    printf 'All processes stopped.\n'
}
trap cleanup INT TERM EXIT

start() {
    local name=$1; shift
    printf 'Starting %s (log: %s/%s.log)\n' "$name" "$logdir" "$name"
    KENNY_CONTAINER_NAME="kenny-wd-$name" "$@" >"$logdir/$name.log" 2>&1 &
    pids+=("$!")
}

start mapping bash "$repo/scripts/pi5_ros2_container.bash" --camera --lidar "$lidar" \
    ros2 launch scripts/pi5_web_mapping.launch.py \
    laser_x:=0 laser_y:=0 laser_z:=0.27 \
    laser_roll:=0 laser_pitch:=0 laser_yaw:=0

sleep 2

start collision_monitor bash "$repo/scripts/pi5_ros2_container.bash" \
    ros2 run nav2_collision_monitor collision_monitor --ros-args \
    --params-file /kenny/configs/pi5-web-collision.yaml

start lifecycle_manager bash "$repo/scripts/pi5_ros2_container.bash" \
    ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
    -r __node:=lifecycle_manager_web_drive \
    --params-file /kenny/configs/pi5-web-collision.yaml

start drive_bridge bash "$repo/scripts/pi5_ros2_container.bash" --wheel-odom "$left" "$right" \
    python3 scripts/pi5_nav2_drive.py "${drive_flag[@]}"

start web_debugger bash "$repo/scripts/pi5_ros2_container.bash" \
    python3 scripts/pi5_web_debugger.py

printf 'Waiting for debugger at http://127.0.0.1:8765/ ...\n'
for _ in $(seq 1 30); do
    if python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8765/', timeout=1)" >/dev/null 2>&1; then
        printf 'Kenny Web Debugger is live: http://127.0.0.1:8765/\n'
        if (( open_browser )) && [[ -n ${DISPLAY:-} ]] && command -v xdg-open >/dev/null 2>&1; then
            xdg-open "http://127.0.0.1:8765/" >/dev/null 2>&1 &
        fi
        break
    fi
    sleep 1
done

printf 'Running (%s). Press Ctrl+C here to stop all containers cleanly.\n' \
    "${drive_flag[*]:-monitor-only}"
wait
