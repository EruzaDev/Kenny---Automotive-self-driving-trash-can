# Kenny local mapping debugger

`scripts/pi5_web_debugger.py` serves a **local-only** page at
`http://127.0.0.1:8765/`: dead-man joystick, live LiDAR plot, RGB and depth
frames, wheel RPM, odometry, controller PWM and encoder error counts. The
**Saved map** selector defaults to the earlier `manual-mapping-20261123/partial-map`
and also offers the latest stationary baseline. These are previous-session
snapshots, not a live map, current robot pose, or a safe navigation target. It starts
disarmed. The server never opens motor serial ports; its joystick publishes
forward/turn requests to Collision Monitor, which alone feeds the guarded
drive bridge. Reverse is disabled. STOP disarms the bridge, and a lost browser
heartbeat disarms within 250 ms (the ESP32 firmware has its own 200 ms
watchdog). Neither is a substitute for a physical power cutoff.

**Do not enable floor driving yet**: the latest mapping attempt ended with
encoder errors on both channels of the `2.1` board and lost odometry. Check
encoder wiring, verify no new errors during a stationary and controlled
movement soak, confirm physical left/right sides, test the watchdog and
cutoff, and measure the real collision-stop clearance. An obstacle in the
LiDAR blind zone is not detected. Keep a person at the physical cutoff.

From the repository root, with the other LiDAR and motor serial owners
closed, identify the current `/dev/serial/by-path/` devices and verify
left/right. These paths were verified after moving the right ESP32 directly
to the Pi and the LiDAR onto hub `2.1` (they may change after another replug):

```bash
lidar=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.1:1.0-port0
left=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0
right=/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0
```

Use separate terminals. First start mapping and camera (the mapping launch
includes the LiDAR; do not launch `pi5_sensors.launch.py` too):

```bash
bash scripts/pi5_ros2_container.bash --camera --lidar "$lidar" \
  ros2 launch scripts/pi5_web_mapping.launch.py \
  laser_x:=0 laser_y:=0 laser_z:=0.22 \
  laser_roll:=0 laser_pitch:=0 laser_yaw:=0
```

The LiDAR pose above is the prior stationary test pose; **verify the measured
mount position and angle** before trusting the map. In another terminal,
start the guarded bridge, which publishes `/odom`, wheel state and board
status. It will refuse driving without a live scan and Collision Monitor.
Never run `pi5_wheel_odom.py` or the wheel dashboard concurrently (one serial
owner per controller). `--drive` now defaults to a **140-PWM startup cap**,
not a holding duty; keep the motor-power cutoff accessible and do not drive
on the floor until the right-controller telemetry gaps and physical wheel
directions have been checked. In the dashboard, select **USB `2.2` as left**:
selecting USB `2.1` as left still drives both boards when all wheels are
selected and sends the wrong `SIDE` assignment:

```bash
bash scripts/pi5_ros2_container.bash --wheel-odom "$left" "$right" \
  python3 scripts/pi5_nav2_drive.py --drive
```

In a third terminal start the manual Collision Monitor; **do not also run
Nav2's collision monitor or velocity smoother**:

```bash
bash scripts/pi5_ros2_container.bash \
  ros2 run nav2_collision_monitor collision_monitor --ros-args \
  --params-file /kenny/configs/pi5-web-collision.yaml
```

Configure and activate that lifecycle node from another terminal, or use a
lifecycle manager with the same YAML:

```bash
bash scripts/pi5_ros2_container.bash \
  ros2 run nav2_lifecycle_manager lifecycle_manager \
  --ros-args -r __node:=lifecycle_manager_web_drive \
  --params-file /kenny/configs/pi5-web-collision.yaml
```

Finally launch the web server in a fifth terminal:

```bash
bash scripts/pi5_ros2_container.bash python3 scripts/pi5_web_debugger.py
```

Open the URL **on the Pi itself**, or tunnel the port with
`ssh -L 8765:127.0.0.1:8765 kenny@<pi-address>` and open
`http://127.0.0.1:8765/` on your computer. Do not expose the port on a LAN or
the internet. The page allows arming only with fresh LiDAR, odometry and a
responding drive bridge. Set a wheel target limit of 1–19 RPM (default 12)
before pressing **Arm**. This caps the requested RPM of either side when
steering, not the actual measured RPM. The **PWM ceiling** slider sets an
output limit of 75–140 (default 140, never above the bridge's configured
ceiling). It is applied on Arm and does not change stall protection or
directly command motor output. Hold the joystick to move; release, hide the tab,
or press **Disarm** or **STOP** to disarm. On loss of contact, both server and firmware timeouts
stop motion. The page does **not** save the SLAM map; when complete, run:

```bash
bash scripts/pi5_ros2_container.bash ros2 run nav2_map_server map_saver_cli \
  -f /kenny/artifacts/pi5/manual-map
```

If a view is blank, check the browser's stream age and the launch logs. RGB
and depth are separate unregistered streams: the depth colors represent
distance, **not** RGB-textured geometry. Stop mapping immediately on stale
odometry, encoder errors, mismatched wheel direction, or missing LiDAR scans.

For the newly connected IMU, run `python3 scripts/pi5_imu_check.py
--seconds 6 --output artifacts/pi5/imu-stationary.json` on the Pi with Kenny
still. This read-only diagnostic measures provisional gyro bias but does not
publish fused odometry. The current device's `WHO_AM_I=0x74` must be identified
and its axes verified before sensor fusion.

For a provisional read-only ROS feed (not fused into navigation), after
collecting a stationary calibration, run:

```bash
bash scripts/pi5_ros2_container.bash --imu \
  python3 scripts/pi5_imu_ros.py \
    --calibration artifacts/pi5/imu-stationary-20261123.json \
    --seconds 45
```

The reader accepts WHO_AM_I `0x68` or the observed `0x74` **only when it
matches the saved stationary calibration**. Other IDs or changed range
registers are refused; accepting `0x74` does not identify the actual chip
or prove the MPU-6050 scale. The topic `/kenny/imu/unverified` uses a
deliberately unverified frame and
does not report orientation. Stop this process before any separate direct
I²C inspection or physical-axis check.

The web page shows live gyro X/Y/Z rates when this ROS publisher is running.
The display is for **manual axis verification only**: with motors off, rotate
the whole chassis clockwise and counterclockwise viewed from above, keeping
it level, and verify opposite Z signs. Use `--seconds 3600` for an hour-long
read-only session instead of a short timed test. This raw feed alone is not
fused into odometry; the separately gated candidate path is below.

### Read-only wheel + IMU candidate odometry

After measured, motor-off clockwise and counterclockwise 90° turn reports
have passed, close Wheel Control (it owns both USB ports). The **candidate**
path uses wheel forward speed and IMU yaw rate. It does not replace `/odom`,
publish `odom -> base_link`, or allow autonomous driving:

```bash
# Terminal 1 — only owner of both wheel serial ports, never commands motors:
bash scripts/pi5_ros2_container.bash --wheel-odom "$left" "$right" \
  python3 scripts/pi5_wheel_odom.py /dev/kenny-wheel-left /dev/kenny-wheel-right \
  --wheel-radius 0.04 --track-width 0.235 --counts-per-rev 1320 \
  --left-signs -1 -1 --right-signs 1 1

# Terminal 2 — read-only I²C; separate measured yaw-rate candidate:
bash scripts/pi5_ros2_container.bash --imu \
  python3 scripts/pi5_imu_ros.py \
  --calibration artifacts/pi5/imu-stationary-20261123.json \
  --yaw-checks artifacts/pi5/imu-measured-clockwise-90-20261123.json \
               artifacts/pi5/imu-measured-counterclockwise-90-20261123.json \
  --seconds 3600

# Terminal 3 — wheel velocity + gyro yaw, output only to candidate topic:
bash scripts/pi5_ros2_container.bash \
  ros2 run robot_localization ekf_node --ros-args \
  -r __node:=ekf_filter_node \
  --params-file /kenny/configs/pi5-wheel-imu-candidate.yaml \
  -r /odometry/filtered:=/kenny/odom/fused_candidate
```

The dashboard displays the candidate and wheel poses side by side when all
three topics are live. In a motor-off manual push the operator reported about
0.40 m floor travel; wheel odometry measured +0.399 m, candidate +0.401 m.
The **right board still intermittently misses STATUS replies**. Do not use
the candidate for navigation or permit powered driving until serial
reliability, measured turns and loaded stopping/obstacle checks pass.
