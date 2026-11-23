# RL shadow mode on Raspberry Pi 5

`scripts/pi5_rl_shadow.py` and `kenny_rl/shadow.py` connect a trained
`kenny-geometric-v3` policy (`best.zip`) to live ROS 2 sensor streams in
**shadow mode only**.

## Safety boundary

- The node **never publishes to `/cmd_vel`, `/cmd_vel_nav`, or `/cmd_vel/safe`**
  and **never opens any motor serial port**.
- Output topics are hardcoded to:
  - `/kenny/shadow/policy_cmd` (`geometry_msgs/TwistStamped`): the `(v, omega)`
    the policy would request.
  - `/kenny/shadow/status` (`std_msgs/String`, JSON): raw action, suggested vs.
    actual velocity, sensor validity counts, minimum ranges, localization health,
    and active degradation flags.
- Policy weights are loaded directly from SB3's `best.zip` and evaluated in
  NumPy (`NumpyPolicy`), so the node runs inside the existing ROS 2 Jazzy
  container without installing PyTorch or Stable-Baselines3.

## How to run

With sensors (and optionally `/odom`, `/plan`, `/goal_pose`, `/amcl_pose`)
running in the ROS container:

```bash
bash scripts/pi5_ros2_container.bash python3 scripts/pi5_rl_shadow.py \
  --model releases/dynamic-v3-seed2/model/best.zip \
  --laser-yaw 0.0 \
  --log artifacts/pi5/shadow.jsonl
```

Replace `--laser-yaw` with the measured LiDAR yaw offset (radians relative to
`base_link`) once measured.

Inspect live suggestions in another terminal:

```bash
bash scripts/pi5_ros2_container.bash ros2 topic echo /kenny/shadow/status
```

## Observation mapping and known gaps

| Simulator feature | Real-robot source in shadow mode | Known gap |
| --- | --- | --- |
| `lidar_range` / `lidar_valid` (72) | `/scan` binned into 5° slots centred at `-π + k·5°` | Uses `--laser-yaw` only; `x/y` LiDAR mount offset is not yet compensated |
| `depth_range` / `depth_valid` (36) | `/camera/depth/image_raw` + `camera_info` projected with `camera_height` and `camera_pitch_deg` | Uses provisional mount height/pitch; unregistered depth |
| `floor_drop_range` / `floor_valid` (12) | Pixels projected >6 cm below the nominal floor plane | Sensitive to floor tilt, dark/reflective surfaces, and unmeasured pitch |
| `downward_hazard` / `downward_valid` (3) | Always `0` / `0` (`no_cliff_sensors` flag set) | No downward cliff sensors exist on hardware |
| `route_points_xy` / `route_valid` (6 + 3) | `/plan` (`nav_msgs/Path`) sampled at 0.5, 1.0, 2.0 m arc length in `base_link` | Reports invalid when TF or `/plan` is absent |
| `goal_relative_xy` (2) | `/goal_pose` transformed into `base_link` | Zero when TF or `/goal_pose` is absent |
| `measured_velocity` (2) | `/odom` twist | Zero + `odom_stale` when `/odom` is absent |
| `localization_health` (3) | Covariance from `--pose-topic` (`/amcl_pose`) | No Pi ArUco detector; reports lost (`uncertainty=0.5`, `age=30 s`) without a localizer |

Stale or missing sensor streams are encoded with the simulator's outage
convention (maximum-range placeholder with `valid=0`), never as observed free
space.

## Before ever connecting policy outputs to motors

Shadow mode is for offline comparison and debugging only. Do **not** wire
`/kenny/shadow/policy_cmd` into Collision Monitor or the drive bridge until:

1. Motor power, encoder reliability, `/odom` + TF, and measured sensor mounts
   are verified on hardware.
2. Logged shadow runs during supervised manual/Nav2 driving show sensible,
   stable suggestions with no unexpected full-speed commands near obstacles.
3. Hardware cliff sensing, calibrated stopping distance, and the runtime safety
   shield are implemented and tested on the robot.
