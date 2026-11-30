#!/usr/bin/env bash
# Single-command supervised bringup for Kenny's Mapping Debugger stack:
#   1. LiDAR + Astra Pro + SLAM (pi5_web_mapping.launch.py)
#   2. Nav2 Collision Monitor + lifecycle manager (configs/pi5-web-collision.yaml)
#   3. Guarded drive bridge (pi5_nav2_drive.py; --drive required for powered drive)
#   4. Read-only provisional IMU + wheel/IMU candidate EKF (when /dev/i2c-1 is present)
#   5. Local-only Web Debugger at http://127.0.0.1:8765/
#   6. MediaPipe + YOLO Hand-Gesture Lid Controller (scripts/pi5_gesture_servo.py -> Arduino Uno)
#
# Usage:
#   bash scripts/pi5_launch_web_drive.bash               # monitor-only (no motor power)
#   bash scripts/pi5_launch_web_drive.bash --drive       # supervised floor test
#   bash scripts/pi5_launch_web_drive.bash --no-gesture  # disable MediaPipe + YOLO lid controller
#
# Override USB paths via KENNY_LIDAR_PATH, KENNY_LEFT_WHEEL_PATH, KENNY_RIGHT_WHEEL_PATH, KENNY_ARDUINO_PATH.
# Override KENNY-YOLO repo path via KENNY_YOLO_DIR (default: /home/kenny/Projects/KENNY-YOLO).
# Press Ctrl+C to stop all containers cleanly.
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
drive_flag=()
open_browser=1
enable_gesture=1
while (( $# )); do
    case "$1" in
        --drive) drive_flag=(--drive --startup-pwm 255); shift ;;
        --no-browser) open_browser=0; shift ;;
        --no-gesture) enable_gesture=0; shift ;;
        -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
        *) printf 'Unknown argument: %s\n' "$1" >&2; exit 2 ;;
    esac
done

if (( EUID == 0 )); then
    printf 'Run as your normal user (e.g. kenny), not root.\n' >&2
    exit 1
fi

lidar=${KENNY_LIDAR_PATH:-/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1.4:1.0-port0}
left=${KENNY_LEFT_WHEEL_PATH:-/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0}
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
containers=(kenny-wd-mapping kenny-wd-collision_monitor kenny-wd-lifecycle_manager kenny-wd-drive_bridge kenny-wd-imu kenny-wd-ekf_candidate kenny-wd-web_debugger)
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
    laser_roll:=0 laser_pitch:=0 laser_yaw:=3.14159265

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

imu_cal=${KENNY_IMU_CALIBRATION:-artifacts/pi5/imu-stationary-20261124.json}
if [[ ! -f "$repo/$imu_cal" && -f "$repo/artifacts/pi5/imu-stationary-20261123.json" ]]; then
    imu_cal=artifacts/pi5/imu-stationary-20261123.json
fi
imu_cw=artifacts/pi5/imu-measured-clockwise-90-20261123.json
imu_ccw=artifacts/pi5/imu-measured-counterclockwise-90-20261123.json
if [[ -c /dev/i2c-1 && -r /dev/i2c-1 && -w /dev/i2c-1 && -f "$repo/$imu_cal" ]]; then
    imu_args=(python3 scripts/pi5_imu_ros.py --calibration "$imu_cal" --seconds 3600)
    if [[ -f "$repo/$imu_cw" && -f "$repo/$imu_ccw" ]]; then
        imu_args+=(--yaw-checks "$imu_cw" "$imu_ccw")
    fi
    start imu bash "$repo/scripts/pi5_ros2_container.bash" --imu "${imu_args[@]}"
    if [[ -f "$repo/$imu_cw" && -f "$repo/$imu_ccw" ]]; then
        start ekf_candidate bash "$repo/scripts/pi5_ros2_container.bash" \
            ros2 run robot_localization ekf_node --ros-args \
            -r __node:=ekf_filter_node \
            --params-file /kenny/configs/pi5-wheel-imu-candidate.yaml \
            -r /odometry/filtered:=/kenny/odom/fused_candidate
    fi
else
    printf 'Skipping IMU/EKF candidate (/dev/i2c-1 or %s unavailable).\n' "$imu_cal"
fi

start web_debugger bash "$repo/scripts/pi5_ros2_container.bash" \
    python3 scripts/pi5_web_debugger.py

yolo_dir=${KENNY_YOLO_DIR:-/home/kenny/Projects/KENNY-YOLO}
if (( enable_gesture )); then
    if [[ -x "$yolo_dir/.venv/bin/python" ]]; then
        gesture_args=(
            "$yolo_dir/.venv/bin/python" -u "$repo/scripts/pi5_gesture_servo.py"
            --yolo-dir "$yolo_dir"
            --rgb-url "http://127.0.0.1:8765/api/rgb.jpg"
            --exclude-port "$lidar"
            --exclude-port "$left"
            --exclude-port "$right"
        )
        if [[ -n ${KENNY_ARDUINO_PATH:-} ]]; then
            gesture_args+=(--port "$KENNY_ARDUINO_PATH")
        fi
        printf 'Starting gesture_servo (log: %s/gesture_servo.log)\n' "$logdir"
        "${gesture_args[@]}" >"$logdir/gesture_servo.log" 2>&1 &
        pids+=("$!")
    else
        printf 'Skipping gesture_servo (%s/.venv/bin/python not found).\n' "$yolo_dir"
    fi
fi

render_url=${KENNY_RENDER_URL-https://kenny-new-api.onrender.com}
if [[ -n $render_url ]]; then
    render_args=(
        python3 -u "$repo/scripts/pi5_render_sync.py"
        --render-url "$render_url"
        --debugger-url "http://127.0.0.1:8765"
    )
    if [[ -n ${KENNY_API_TOKEN:-} ]]; then
        render_args+=(--token "$KENNY_API_TOKEN")
    fi
    printf 'Starting render_sync -> %s (log: %s/render_sync.log)\n' "$render_url" "$logdir"
    "${render_args[@]}" >"$logdir/render_sync.log" 2>&1 &
    pids+=("$!")
fi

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
