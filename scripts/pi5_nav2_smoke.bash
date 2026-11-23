#!/usr/bin/env bash
# Exercise Jazzy's planner on test maps, not Kenny's hardware.
set -euo pipefail

usage() {
    printf 'Usage: bash scripts/pi5_nav2_smoke.bash [--coverage | --map MAP START_X START_Y GOAL_X GOAL_Y [CLEARANCE_M]]\n' >&2
    exit 2
}

repo_mount=()
case ${1:-} in
    ''|--coverage) (( $# <= 1 )) || usage ;;
    --map)
        (( $# == 6 || $# == 7 )) || usage
        repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
        map=$(realpath -e -- "$2") || usage
        if [[ $map != "$repo/"* || ! -f $map ]]; then
            printf 'The saved map must be a file inside the repository.\n' >&2
            exit 2
        fi
        repo_mount=(--volume "$repo:/kenny:ro")
        set -- --map "/kenny/${map#"$repo/"}" "${@:3}"
        ;;
    *) usage ;;
esac

sudo podman run --rm --interactive --init --pull=never --network=none \
    --user "$(id -u):$(id -g)" --env HOME=/tmp \
    "${repo_mount[@]}" localhost/kenny-ros2:jazzy bash -s -- "${1:-}" "${@:2}" <<'CONTAINER'
set -euo pipefail
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR=/tmp/nav2-smoke/ros
export RCUTILS_COLORIZED_OUTPUT=0

mkdir -p "$ROS_LOG_DIR"
log=/tmp/nav2-smoke/bringup.log
bringup=$(ros2 pkg prefix --share nav2_bringup)
params="$bringup/params/nav2_params.yaml"
map="$bringup/maps/tb3_sandbox.yaml"
start_x=-0.925
start_y=1.725
action=compute_path_to_pose
action_type=ComputePathToPose
goal='{goal: {header: {frame_id: map}, pose: {position: {x: 1.025, y: 1.725}, orientation: {w: 1.0}}}, planner_id: GridBased}'
if [[ $1 == --coverage ]]; then
    map=/tmp/nav2-smoke/test-room.yaml
    start_x=0.75
    start_y=0.75
    action=compute_path_through_poses
    action_type=ComputePathThroughPoses
    goal=$(python3 - "$map" <<'PYTHON'
import json
from pathlib import Path
import sys

map_file = Path(sys.argv[1])
# A 5 m x 4 m room at 5 cm/pixel, with walls and one interior obstacle.
width, height = 100, 80
pixels = bytes(
    0 if x in (0, width - 1) or y in (0, height - 1)
    or (45 <= x <= 54 and 35 <= y <= 45) else 254
    for y in range(height - 1, -1, -1) for x in range(width)
)
map_file.with_suffix(".pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode() + pixels)
map_file.write_text(
    "image: test-room.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n"
    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
)
# Alternate row direction. The third pass crosses the obstacle's row,
# so its connecting leg must be routed by Nav2 rather than driven straight.
goals = []
for i, y in enumerate((0.75, 1.35, 1.95, 2.55, 3.15)):
    xs = (0.75, 4.25) if i % 2 == 0 else (4.25, 0.75)
    for x in (xs if i else xs[1:]):  # The first point is the test robot's pose.
        goals.append({
            "header": {"frame_id": "map"},
            "pose": {"position": {"x": x, "y": y}, "orientation": {"w": 1.0}},
        })
print(json.dumps({"goals": goals, "planner_id": "GridBased"}))
PYTHON
)
elif [[ $1 == --map ]]; then
    map=$2
    start_x=$3
    start_y=$4
    saved_map_args=("$map" --start "$start_x" "$start_y" --goal "$5" "$6" --clearance "${7:-0.30}")
    checked_params=/tmp/nav2-smoke/known-free.yaml
    python3 /kenny/scripts/pi5_map_plan_check.py "${saved_map_args[@]}" --configure "$params" "$checked_params"
    params=$checked_params
fi

# Supply an isolated, stationary robot pose. No scans or wheel I/O are used.
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom \
    > /tmp/nav2-smoke/map-tf.log 2>&1 &
ros2 run tf2_ros static_transform_publisher --x "$start_x" --y "$start_y" \
    --frame-id odom --child-frame-id base_link > /tmp/nav2-smoke/base-tf.log 2>&1 &
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id base_footprint \
    > /tmp/nav2-smoke/footprint-tf.log 2>&1 &
ros2 launch nav2_bringup bringup_launch.py \
    map:="$map" params_file:="$params" use_composition:=False > "$log" 2>&1 &
launch_pid=$!

# Wait for the navigation lifecycle manager; Nav2 wraps this message in ANSI codes.
deadline=$((SECONDS + 60))
until grep -q '\[lifecycle_manager_navigation\]: .*Managed nodes are active' "$log"; do
    if ! kill -0 "$launch_pid" 2>/dev/null || (( SECONDS >= deadline )); then
        cat /tmp/nav2-smoke/*-tf.log >&2
        tail -n 60 "$log" >&2
        exit 1
    fi
    sleep 1
done

# Request a path only; do not send a NavigateToPose goal or drive the path.
if [[ $1 == --map ]]; then
    python3 /kenny/scripts/pi5_map_plan_check.py "${saved_map_args[@]}" --nav2
    exit
fi
result=/tmp/nav2-smoke/plan.log
if ! timeout 30s ros2 action send_goal "/$action" \
    "nav2_msgs/action/$action_type" "$goal" > "$result" 2>&1 ||
    ! grep -Fq 'Goal finished with status: SUCCEEDED' "$result"; then
    cat "$result" >&2
    tail -n 60 "$log" >&2
    exit 1
fi
if [[ $1 == --coverage ]]; then
    echo 'Coverage rehearsal passed: Nav2 planned five alternating passes in the test room.'
else
    echo 'Nav2 smoke test passed: lifecycle active and GridBased returned a path on the bundled map.'
fi
CONTAINER
