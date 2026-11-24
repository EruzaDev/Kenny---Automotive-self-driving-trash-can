#!/usr/bin/env bash
# Run Kenny's Ubuntu/Jazzy environment on a Debian Pi.
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: bash scripts/pi5_ros2_container.bash [--camera] [--lidar PATH] [--wheel-odom LEFT RIGHT] [--imu] [--gui] [--] [COMMAND ...]
With no command, open a Bash shell with ROS 2 Jazzy and the drivers sourced.
--camera     Pass the USB bus through for the Astra Pro's OpenNI and UVC interfaces.
--lidar      Pass only the selected USB serial device through for the X3 Pro.
--wheel-odom Pass two verified wheel controllers by /dev/serial/by-path links.
--imu        Pass only the Pi's /dev/i2c-1 bus for read-only IMU checks.
--gui        Allow RViz to open on the local X11/XWayland desktop.
EOF
}

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
if (( EUID == 0 )); then
    # Only systemd services (configs/systemd/) run this as root, naming the
    # unprivileged account the container must run as. Interactive use must
    # stay as the normal user; the wrapper calls sudo for Podman itself.
    if [[ -z ${KENNY_SERVICE_USER:-} || $KENNY_SERVICE_USER == root ]] ||
       ! id -u -- "$KENNY_SERVICE_USER" >/dev/null 2>&1; then
        printf 'Run this wrapper as your normal user; it calls sudo for Podman.\n' >&2
        exit 1
    fi
    user_uid=$(id -u -- "$KENNY_SERVICE_USER")
    user_gid=$(id -g -- "$KENNY_SERVICE_USER")
    user_groups=$(id -G -- "$KENNY_SERVICE_USER")
    podman=(podman)
else
    user_uid=$(id -u)
    user_gid=$(id -g)
    user_groups=$(id -G)
    podman=(sudo podman)
fi
args=(--rm --interactive --init --pull=never --network=host
      --user "${user_uid}:${user_gid}" --env HOME=/tmp
      --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
      --volume "$repo:/kenny:rw" --workdir /kenny)
if [[ -n ${KENNY_CONTAINER_NAME:-} ]]; then
    args+=(--name "$KENNY_CONTAINER_NAME")
fi
if [[ -t 0 && -t 1 ]]; then
    args+=(--tty)
fi
lidar_device=
wheel_devices=()

while (( $# )); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --imu)
            if [[ ! -c /dev/i2c-1 || ! -r /dev/i2c-1 || ! -w /dev/i2c-1 ]]; then
                printf 'Pi header I2C bus /dev/i2c-1 is unavailable or inaccessible.\n' >&2
                exit 2
            fi
            group=$(stat -c '%g' -- /dev/i2c-1)
            if [[ " ${user_groups} " == *" $group "* && "$group" != "${user_gid}" ]]; then
                args+=(--group-add "$group")
            fi
            args+=(--device /dev/i2c-1:/dev/kenny-imu:rw)
            shift ;;
        --gui)
            xauth=${XAUTHORITY:-"$HOME/.Xauthority"}
            if [[ ! ${DISPLAY:-} =~ ^:[0-9]+(\.[0-9]+)?$ || ! -f "$xauth" || ! -r "$xauth" ]]; then
                printf 'RViz requires a local X11/XWayland display and a readable Xauthority file.\n' >&2
                exit 2
            fi
            args+=(--hostname "$(hostname)" --env "DISPLAY=$DISPLAY"
                   --env XAUTHORITY=/tmp/kenny.Xauthority --env QT_X11_NO_MITSHM=1
                   --volume /tmp/.X11-unix:/tmp/.X11-unix:ro
                   --volume "$(realpath -- "$xauth"):/tmp/kenny.Xauthority:ro")
            for device in /dev/dri/renderD*; do
                if [[ -c "$device" && -r "$device" && -w "$device" ]]; then
                    group=$(stat -c '%g' -- "$device")
                    args+=(--device "$device:$device:rw")
                    if [[ " ${user_groups} " == *" $group "* && "$group" != "${user_gid}" ]]; then
                        args+=(--group-add "$group")
                    fi
                fi
            done
            shift ;;
        --camera)
            args+=(--volume /dev/bus/usb:/dev/bus/usb:rw --device-cgroup-rule 'c 189:* rw')
            group=$(getent group video | cut -d: -f3)
            if [[ " ${user_groups} " == *" $group "* && -n "$group" ]]; then
                args+=(--group-add "$group")
            fi
            shift ;;
        --lidar)
            if [[ -n $lidar_device ]]; then
                printf 'Specify only one LiDAR device.\n' >&2
                exit 2
            fi
            if [[ $# -lt 2 || $2 != /dev/* ]] || ! device=$(realpath -e -- "$2") ||
               [[ ! -c "$device" || ! -r "$device" || ! -w "$device" ]]; then
                printf 'Specify a plugged-in, readable and writable LiDAR serial device under /dev.\n' >&2
                exit 2
            fi
            case "$device" in
                /dev/ttyUSB*|/dev/ttyACM*) ;;
                *) printf 'Not a USB serial tty: %s\n' "$device" >&2; exit 2 ;;
            esac
            if [[ $2 == /dev/serial/by-id/* ]]; then
                # CP2102 adapters can advertise the same serial number.
                for other in /dev/ttyUSB* /dev/ttyACM*; do
                    [[ -c "$other" && "$other" != "$device" ]] || continue
                    links=$(udevadm info --query=symlink --name="$other")
                    if [[ " $links " == *" serial/by-id/${2##*/} "* ]]; then
                        printf 'Ambiguous LiDAR by-id link. Use the verified /dev/serial/by-path/ link instead.\n' >&2
                        exit 2
                    fi
                done
            fi
            group=$(stat -c '%g' -- "$device")
            if [[ " ${user_groups} " == *" $group "* && "$group" != "${user_gid}" ]]; then
                args+=(--group-add "$group")
            fi
            args+=(--device "$device:/dev/kenny-lidar:rw" --env KENNY_LIDAR_PORT=/dev/kenny-lidar)
            lidar_device=$device
            shift 2 ;;
        --wheel-odom)
            if [[ $# -lt 3 || ${#wheel_devices[@]} -ne 0 ]]; then
                printf 'Specify one left/right wheel-controller pair.\n' >&2
                exit 2
            fi
            for side in left right; do
                port=$2
                if [[ $side == right ]]; then port=$3; fi
                if [[ $port != /dev/serial/by-path/* ]] ||
                   ! device=$(realpath -e -- "$port") ||
                   [[ ! $device =~ ^/dev/tty(USB|ACM)[0-9]+$ || ! -c $device || ! -r $device || ! -w $device ]]; then
                    printf 'Specify a verified, accessible /dev/serial/by-path link for the %s wheel board.\n' "$side" >&2
                    exit 2
                fi
                wheel_devices+=("$device")
                group=$(stat -c '%g' -- "$device")
                if [[ " ${user_groups} " == *" $group "* && "$group" != "${user_gid}" ]]; then
                    args+=(--group-add "$group")
                fi
                args+=(--device "$device:/dev/kenny-wheel-$side:rw")
            done
            if [[ ${wheel_devices[0]} == "${wheel_devices[1]}" ]]; then
                printf 'Wheel controllers must be different devices.\n' >&2
                exit 2
            fi
            shift 3 ;;
        --) shift; break ;;
        -*) usage >&2; exit 2 ;;
        *) break ;;
    esac
done

for device in "${wheel_devices[@]}"; do
    if [[ $device == "$lidar_device" ]]; then
        printf 'A wheel controller cannot also be the LiDAR device.\n' >&2
        exit 2
    fi
done

exec "${podman[@]}" run "${args[@]}" localhost/kenny-ros2:jazzy "$@"
