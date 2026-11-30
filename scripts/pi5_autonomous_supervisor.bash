#!/usr/bin/env bash
# Resilient startup supervisor for Kenny's autonomous navigation backend.
#
# - Automatically discovers LiDAR + Left/Right ESP32 wheel controllers (with
#   USB fallback probing via scripts/pi5_find_components.py).
# - Keeps retrying if any hardware component is missing or unplugged at boot.
# - Launches SLAM mapping, Collision Monitor, Lifecycle Manager, Guarded Drive
#   Bridge (--drive --startup-pwm 255), provisional IMU + EKF (when /dev/i2c-1
#   is available), Local Web Debugger (127.0.0.1:8765), and Gesture Servo.
# - Monitors hardware presence & core processes and automatically restarts on
#   disconnect or crash.
#
# Designed to run under systemd (kenny-autonomous.service with
# KENNY_SERVICE_USER=kenny) or interactively as user kenny.
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
logdir="$repo/artifacts/pi5/web-drive-logs"
mkdir -p "$logdir"

if (( EUID == 0 )); then
    podman_cmd=(podman)
else
    podman_cmd=(sudo podman)
fi

containers=(
    kenny-wd-mapping
    kenny-wd-collision_monitor
    kenny-wd-lifecycle_manager
    kenny-wd-drive_bridge
    kenny-wd-imu
    kenny-wd-ekf_candidate
    kenny-wd-web_debugger
)

pids=()
stop_stack() {
    "${podman_cmd[@]}" rm -f "${containers[@]}" >/dev/null 2>&1 || true
    for pid in "${pids[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    pids=()
}

on_exit() {
    trap - INT TERM EXIT
    printf '[supervisor] Stopping Kenny autonomous backend...\n'
    stop_stack
    printf '[supervisor] Stopped.\n'
}
trap on_exit INT TERM EXIT

start_worker() {
    local name=$1; shift
    printf '[supervisor] Starting %s (log: %s/%s.log)\n' "$name" "$logdir" "$name"
    KENNY_CONTAINER_NAME="kenny-wd-$name" "$@" >"$logdir/$name.log" 2>&1 &
    pids+=("$!")
}

while true; do
    # 1. Wait & fallback-discover hardware components
    discovered=""
    while ! discovered=$(python3 "$repo/scripts/pi5_find_components.py" 2>&1); do
        printf '[supervisor] Waiting for hardware components: %s (retrying in 5s)\n' "$discovered"
        sleep 5
    done

    eval "$discovered"
    lidar="$KENNY_LIDAR_PATH"
    left="$KENNY_LEFT_WHEEL_PATH"
    right="$KENNY_RIGHT_WHEEL_PATH"
    printf '[supervisor] Components ready: lidar=%s left=%s right=%s\n' "$lidar" "$left" "$right"

    # 2. Clean any leftover containers before launch
    stop_stack

    # 3. Launch autonomous navigation backend stack
    start_worker mapping bash "$repo/scripts/pi5_ros2_container.bash" --camera --lidar "$lidar" \
        ros2 launch scripts/pi5_web_mapping.launch.py \
        laser_x:=0 laser_y:=0 laser_z:=0.27 \
        laser_roll:=0 laser_pitch:=0 laser_yaw:=3.14159265
    mapping_pid=${pids[-1]}

    sleep 2

    start_worker collision_monitor bash "$repo/scripts/pi5_ros2_container.bash" \
        ros2 run nav2_collision_monitor collision_monitor --ros-args \
        --params-file /kenny/configs/pi5-web-collision.yaml

    start_worker lifecycle_manager bash "$repo/scripts/pi5_ros2_container.bash" \
        ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
        -r __node:=lifecycle_manager_web_drive \
        --params-file /kenny/configs/pi5-web-collision.yaml

    start_worker drive_bridge bash "$repo/scripts/pi5_ros2_container.bash" --wheel-odom "$left" "$right" \
        python3 scripts/pi5_nav2_drive.py --drive --startup-pwm 255
    bridge_pid=${pids[-1]}

    imu_cal=${KENNY_IMU_CALIBRATION:-artifacts/pi5/imu-stationary-20261124.json}
    if [[ ! -f "$repo/$imu_cal" && -f "$repo/artifacts/pi5/imu-stationary-20261123.json" ]]; then
        imu_cal=artifacts/pi5/imu-stationary-20261123.json
    fi
    imu_cw=artifacts/pi5/imu-measured-clockwise-90-20261123.json
    imu_ccw=artifacts/pi5/imu-measured-counterclockwise-90-20261123.json
    if [[ -c /dev/i2c-1 && -r /dev/i2c-1 && -w /dev/i2c-1 && -f "$repo/$imu_cal" ]]; then
        imu_args=(python3 scripts/pi5_imu_ros.py --calibration "$imu_cal" --seconds 86400)
        if [[ -f "$repo/$imu_cw" && -f "$repo/$imu_ccw" ]]; then
            imu_args+=(--yaw-checks "$imu_cw" "$imu_ccw")
        fi
        start_worker imu bash "$repo/scripts/pi5_ros2_container.bash" --imu "${imu_args[@]}"
        if [[ -f "$repo/$imu_cw" && -f "$repo/$imu_ccw" ]]; then
            start_worker ekf_candidate bash "$repo/scripts/pi5_ros2_container.bash" \
                ros2 run robot_localization ekf_node --ros-args \
                -r __node:=ekf_filter_node \
                --params-file /kenny/configs/pi5-wheel-imu-candidate.yaml \
                -r /odometry/filtered:=/kenny/odom/fused_candidate
        fi
    else
        printf '[supervisor] IMU/EKF skipped (/dev/i2c-1 or %s unavailable)\n' "$imu_cal"
    fi

    start_worker web_debugger bash "$repo/scripts/pi5_ros2_container.bash" \
        python3 scripts/pi5_web_debugger.py
    debugger_pid=${pids[-1]}

    yolo_dir=${KENNY_YOLO_DIR:-/home/kenny/Projects/KENNY-YOLO}
    if [[ ${KENNY_ENABLE_GESTURE:-1} == "1" && -x "$yolo_dir/.venv/bin/python" ]]; then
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
        printf '[supervisor] Starting gesture_servo (log: %s/gesture_servo.log)\n' "$logdir"
        if (( EUID == 0 )) && [[ -n ${KENNY_SERVICE_USER:-} ]]; then
            su -s /bin/bash "$KENNY_SERVICE_USER" -c "$(printf '%q ' "${gesture_args[@]}")" >"$logdir/gesture_servo.log" 2>&1 &
        else
            "${gesture_args[@]}" >"$logdir/gesture_servo.log" 2>&1 &
        fi
        pids+=("$!")
    fi

    printf '[supervisor] Autonomous navigation backend launched; monitoring health...\n'

    # 4. Monitor critical workers & USB presence; restart & re-discover if anything drops
    while true; do
        sleep 5
        if [[ ! -e "$lidar" || ! -e "$left" || ! -e "$right" ]]; then
            printf '[supervisor] USB component disappeared; restarting & re-discovering...\n'
            break
        fi
        if ! kill -0 "$mapping_pid" 2>/dev/null; then
            printf '[supervisor] mapping exited; restarting stack...\n'
            break
        fi
        if ! kill -0 "$bridge_pid" 2>/dev/null; then
            printf '[supervisor] drive_bridge exited; restarting stack...\n'
            break
        fi
        if ! kill -0 "$debugger_pid" 2>/dev/null; then
            printf '[supervisor] web_debugger exited; restarting stack...\n'
            break
        fi
    done

    stop_stack
    sleep 5
done
