# ROS 2 Jazzy on a Debian ARM64 Pi 5

This setup keeps Debian on the host and runs Ubuntu 24.04, ROS 2 Jazzy,
Nav2, SLAM Toolbox, the YDLIDAR SDK/ROS driver, and the original Astra Pro
OpenNI/UVC ROS driver in Podman. The original Astra Pro uses the legacy
OpenNI runtime bundled with `ros2_astra_camera`, not Orbbec SDK v2. The image
includes the same pinned sensor driver revisions as the [native guide](PI5_SETUP.md).
The [Kenny Astra fork's Jazzy commit](https://github.com/EruzaDev/ros2_astra_camera/commit/2f47cb9d965b1f8b428ff66a9d305871ad5dd30c)
contains the same compatibility edits applied during the build. It is an
Astra camera driver, not a replacement for the YDLIDAR driver.

## Install and verify

From the repository root:

```bash
sudo apt-get update
sudo apt-get install -y podman
sudo install -m 0644 configs/pi5-udev.rules /etc/udev/rules.d/70-kenny-sensors.rules
sudo udevadm control --reload-rules
sudo podman build --network host --ignorefile containers/ros2/ignore \
  -f containers/ros2/Containerfile -t localhost/kenny-ros2:jazzy .
```

If Ubuntu downloads time out, pass `--build-arg UBUNTU_PORTS_MIRROR=URL`
to use a reachable HTTPS mirror of the Ubuntu ARM ports archive.

Your host login needs membership in `dialout` and `video` for the sensors.
Check with `id -nG`; if needed, run `sudo usermod -aG dialout,video "$USER"`
and log out and back in. Replug the camera after loading the udev rules.

Run the following as your regular user. The wrapper calls `sudo` for
Podman, but commands in the container run as your user. It uses the host
network for ROS discovery and does not expose devices unless requested.
Set `ROS_DOMAIN_ID` on the host before invoking the wrapper if you need to
isolate this Pi's graph from other ROS systems on the network.

```bash
bash scripts/pi5_ros2_container.bash ros2 launch nav2_bringup bringup_launch.py --show-args
bash scripts/pi5_ros2_container.bash ros2 pkg executables ydlidar_ros2_driver
bash scripts/pi5_ros2_container.bash ros2 pkg executables astra_camera
```

## Verify live sensors

Plug both sensors into the Pi with USB data cables. `lsusb` should show
Orbbec interfaces `2bc5:0403` (depth) and `2bc5:0501` (RGB). Identify the
LiDAR's USB serial adapter with `ls -l /dev/serial/by-path/`; unplug and
replug it if needed to distinguish it from an ESP32. When CP2102 adapters
share a serial number, the `by-id` link can change to an ESP32 after plug-in.

```bash
# Verified after reconnecting on Kenny. Re-identify it if you move the cable.
lidar=/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0
bash scripts/pi5_ros2_container.bash --camera --lidar "$lidar" \
  python3 scripts/pi5_sensor_check.py --seconds 60
```

The report is saved to `artifacts/pi5/sensor-check.json`. Check `/scan`,
`/camera/color/image_raw`, and `/camera/depth/image_raw` individually if
the overall check fails. A LiDAR-only check after the port change received
50 messages at 12.06 Hz in `laser_frame`, with a median of 290 valid ranges
out of 331. Startup still logged checksum and device-identification warnings;
this verifies the stream, not its calibration. The camera-only SDK device
check is:

```bash
bash scripts/pi5_ros2_container.bash --camera ros2 run astra_camera list_devices_node
```

For continuous sensor-only bringup:

```bash
bash scripts/pi5_ros2_container.bash --camera --lidar "$lidar" \
  ros2 launch scripts/pi5_sensors.launch.py
```

The LiDAR mapping does not persist across USB reconnects; restart the
container after reconnecting it.

## See the live feeds in RViz

From a terminal on the Pi desktop, stop other sensor runs first, then use:

```bash
bash scripts/pi5_ros2_container.bash --gui --camera --lidar "$lidar" \
  ros2 launch scripts/pi5_gui.launch.py lidar_window:=true
```

RViz opens with RGB, depth, and distance-colored 3D depth points and rays.
The second RViz window shows the LiDAR scan from above in `laser_frame`.
Closing the camera window also stops the drivers and closes the LiDAR view.
The sensor frames aren't calibrated to each other yet, so the viewer does
not combine them.

## Check Nav2 without moving Kenny

From the repository root, using the existing Jazzy image:

```bash
bash scripts/pi5_nav2_smoke.bash
```

This starts Nav2 in a temporary container with no host network or robot
devices. It uses the bundled TurtleBot sandbox map and a fixed test pose,
waits for the navigation nodes to activate, and checks that the planner
returns a path. It does not follow the path, test the LiDAR or localization,
or connect to the wheel controllers.

To rehearse Roomba-style coverage:

```bash
bash scripts/pi5_nav2_smoke.bash --coverage
```

Nav2 plans through five alternating rows in a test room with an obstacle.
This checks path planning only: it doesn't drive the route, measure covered
floor area, or generate rows from a real map.

### Prepare Kenny's real map

Re-identify the LiDAR's current USB path and verify `/scan` first; do not
guess among the CP2102 devices. Stop any other LiDAR reader. Verify a live
`odom -> base_link` transform from [commissioning odometry](#commissioning-odometry);
do not substitute a static transform. With the motor output disconnected, set `lidar` to the
verified `by-path` link and set the six `laser_*` variables to the measured
LiDAR pose relative to `base_link` (meters and radians). Then run:

```bash
bash scripts/pi5_ros2_container.bash --lidar "$lidar" \
  ros2 launch scripts/pi5_mapping.launch.py \
  laser_x:="$laser_x" laser_y:="$laser_y" laser_z:="$laser_z" \
  laser_roll:="$laser_roll" laser_pitch:="$laser_pitch" laser_yaw:="$laser_yaw"
```

This starts the LiDAR driver, its static transform, the scan normalizer,
and SLAM Toolbox. SLAM uses `/scan_slam`, a fixed 360-beam grid with the
original scan timestamp. Missing or invalid beams remain missing; the
independent validator and other viewers can still use the unchanged `/scan`.
In the first live trial after this change, all 1,570 normalized scans had
360 beams despite raw counts from 328 to 332. The map grew from 1,499 to
4,628 known cells. This verifies mapping updates, not map accuracy.
Confirm `/map` and the `map -> odom -> base_link -> laser_frame` chain in RViz
before mapping. Do not run AMCL alongside SLAM; only one node should own
`map -> odom`. When a real map is saved, the next coverage step is to generate
rows within the reachable free space using Kenny's measured footprint and
check both costmaps in RViz. Keep motor output disconnected until the ROS
motor bridge and independent stop chain are verified. Test maps and default
TurtleBot parameters are not Kenny calibration.

### Commissioning odometry

Both USB paths below answered `HELLO` and `STATUS` as disarmed
`KENNY_SIDE_V3` boards. The operator corrected the current connections
after using the wheel dashboard: **left is `2.2` and right is `2.4`**.
This supersedes the earlier assignment inferred from a hand-turn test.
Individual encoder channel and polarity checks remain unverified.

A stationary test in an isolated ROS container received 60 live `/odom`
samples at 19.9 Hz and 60 matching `odom -> base_link` transforms with no
observed drift. Both boards remained disarmed at zero PWM. This checks the
ROS data path, not side assignment, distance, or heading accuracy under
movement. The test ran before the operator corrected the side assignment.

```bash
python3 scripts/pi5_wheel_odom.py --probe \
  /dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0 \
  /dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.4:1.0-port0
```

With motor power disconnected, re-identify the sides if the USB cables
move. To verify the encoder channels and signs, turn each wheel forward
by hand where mechanically safe. Compare counts before and
after without closing the serial connection (the dashboard can show this).
Record signs for C0/C1 on each board and repeat several marked revolutions
to check counts per revolution. Measure loaded wheel radius and calibrate
effective track against a measured turn. Close the dashboard before running
odometry; it and the node cannot share the serial ports.

Set `wheel_radius`, `track_width`, `counts_per_rev`, `left_c0_sign`,
`left_c1_sign`, `right_c0_sign`, and `right_c1_sign` to the verified values.
Use the confirmed left/right USB assignment below unless the cables move:

```bash
left=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0
right=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.4:1.0-port0
bash scripts/pi5_ros2_container.bash --wheel-odom "$left" "$right" \
  python3 scripts/pi5_wheel_odom.py /dev/kenny-wheel-left /dev/kenny-wheel-right \
  --wheel-radius "$wheel_radius" --track-width "$track_width" \
  --counts-per-rev "$counts_per_rev" \
  --left-signs "$left_c0_sign" "$left_c1_sign" \
  --right-signs "$right_c0_sign" "$right_c1_sign"
```

The node publishes `/odom` and `odom -> base_link`, sends only `HELLO` and
`STATUS`, and exits on armed state, nonzero PWM, missing or stale telemetry,
or newly reported encoder errors. Exiting is **not** a motor stop. Do not
use this commissioning node for powered driving: an eventual motor bridge
needs sole serial ownership and must publish the drive odometry itself.

### Observe odometry while using the wheel dashboard

Close the old dashboard when the wheels are stopped and disarmed. Start
the dashboard with its optional local telemetry socket. The dashboard is
still the only serial owner; the ROS listener cannot command either board.

```bash
left=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0
right=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.4:1.0-port0
mkdir -p artifacts/pi5
python3 scripts/pi5_esp32_dashboard.py --ports "$left" "$right" \
  --odom-socket "$PWD/artifacts/pi5/odom.sock"
```

Select Board 1 as left if the app asks. With both board statuses live, open
a second terminal at the repository root. Set the wheel calibration
variables as in [commissioning odometry](#commissioning-odometry), then run:

```bash
left=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0
right=/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.4:1.0-port0
bash scripts/pi5_ros2_container.bash \
  python3 scripts/pi5_wheel_odom.py "$left" "$right" \
  --dashboard-socket /kenny/artifacts/pi5/odom.sock \
  --wheel-radius "$wheel_radius" --track-width "$track_width" \
  --counts-per-rev "$counts_per_rev" \
  --left-signs "$left_c0_sign" "$left_c1_sign" \
  --right-signs "$right_c0_sign" "$right_c1_sign"
```

Do not run direct-serial odometry or another `odom -> base_link` publisher
at the same time. The listener stops publishing on stale telemetry,
encoder errors, resets, or implausible count jumps. That does not stop
the motors. A live stationary check with the corrected USB assignment
received 35 `/odom` messages and 35 matching transforms at 9.4 Hz, with
no observed drift. Raised-wheel checks can establish the sign of each encoder,
but not distance traveled; validate distance and heading against measured
motion in a controlled area before using odometry for mapping. Start with
the documented 1,320 counts/rev as a bench estimate; 40 mm radius,
235 mm track, and the old encoder signs are provisional until checked on
the current hardware.

First measured straight hand-push with that provisional calibration:
for a 1.00 m floor reference, odometry settled at +0.970 m forward,
−0.009 m lateral, and +1.95° yaw. A 1.00 m reverse push settled at
−0.992 m forward, +0.039 m lateral, and −2.97° yaw. No calibration
factors were changed; the distance error did not match in both directions,
and true heading error cannot be inferred without a measured heading reference.
The first attempted 90° turn was clockwise, as confirmed by the operator.
Odometry reported −97.69°, so the turn direction was correct, but it also
reported roughly 0.90 m of net translation. Do not use this trial to
calibrate track width: the reported translation was inconsistent with
the operator's observation of only a small shift.
In the second clockwise trial, all four encoder channels were logged.
The signed averages corresponded to +1.343 m of left-wheel travel and
+0.916 m of right-wheel travel. Both sides counted forward in 210 of
232 samples with any count change, while only one sample showed opposite
signs. The estimate ended at −104.12° and (+0.312, −0.890) m. The encoder
data describes a rolling right arc, not a clean pivot; it does not
establish whether the chassis followed that arc or the wheels slipped.
Keep the turn calibration unchanged.

### LiDAR-only motion reference

The scan matcher compares successive scans against nearby stable surfaces.
It subscribes only to `/scan`, not wheel odometry, and publishes
`/kenny/lidar_reference` relative to the first scan (`lidar_start`, not a TF
frame). It does not replace `odom -> base_link` or control the robot.

With the LiDAR driver running, and both terminals on the same ROS domain:

```bash
bash scripts/pi5_ros2_container.bash \
  python3 scripts/pi5_lidar_reference.py --seconds 120
```

Start with Kenny stationary and wait for `READY`. Use an area with static,
nonparallel surfaces in view. Move slowly, stop at the measured mark, and
compare the **turn angle and total shift** with wheel odometry. The X/Y axes
are those of the starting scan, so do not interpret them as robot
forward/left until the sensor yaw is calibrated. The measured translation
is at the LiDAR, not exactly at the base center if the sensor is off-center.
Feature-poor rooms, people moving through the scan, and dropped scans can
invalidate the trial. This is an independent check, not ground truth.

### From mapping to floor coverage

`scripts/pi5_room_coverage.py` generates an ordered sweep **preview** for the
4-connected, known-free area containing a measured map-frame starting pose.
Unknown cells, obstacles, disconnected islands and the requested body
clearance are excluded. Each endpoint is a separate Nav2 waypoint: straight
line commands between endpoints are unsafe; Nav2 must plan every connector
with `allow_unknown: false` and live costmaps. Example using the **offline
test coordinate**, not a claim that Kenny currently occupies that pose:

```bash
bash scripts/pi5_ros2_container.bash python3 scripts/pi5_room_coverage.py \
  artifacts/pi5/mapping-fixed-scan-xkfqx1ew/room-test.yaml \
  --start .75 .50 --clearance .30 --lane-spacing .35
```

That saved map exposes only 172 reachable clearance-safe cells from this
test pose (about 0.43 m² at 5 cm/cell); it is **not** a mapped entire room.
The script generates JSON only. It does not open motor ports or execute a
mission, and its requested clearance is not a measured Kenny footprint.

`scripts/pi5_room_nav_params.py` also generates a **configuration only**
Nav2 Jazzy profile from the installed `nav2_bringup` parameters. It uses
known-space planning, slow forward-only path following, no reversing/Spin
or BackUp recovery plugins, stamped commands, a LiDAR collision stop
circle and `/kenny/drive/cmd_vel` as the post-collision-monitor output.
`configs/pi5-room-navigate.xml` replaces Nav2's default recovery tree, which
otherwise requires Spin and BackUp action servers even if those plugins are
disabled. The custom tree replans while following a goal, then fails rather
than driving an unvalidated recovery.
Its robot radius and stop radius are required measurements, not defaults.
Generating the profile does not prove that a live Nav2 process loaded it,
that Kenny is localized in the map, or that all four wheels can drive
under load. Do not enable the real drive bridge merely because the
coverage preview or profile generation passed.

With Kenny's wheels raised, one **real but non-moving** integration run
received 54 live `/scan` and 80 `/odom` samples plus a SLAM map. Nav2's
navigation lifecycle reached active, Collision Monitor was the sole
TwistStamped publisher for `/kenny/drive/cmd_vel`, and the real ESP32
bridge accepted enable while idle then disabled. No NavigateToPose goal
or nonzero wheel command was sent. The earlier default Nav2 behavior
tree had prevented lifecycle activation after Spin and BackUp were
disabled; the custom tree fixed that failure.

1. Record and save a real map with the LiDAR and verified wheel odometry.
   Measure the body footprint, including protrusions, and validate
   localization and both costmaps in RViz.
2. Generate back-and-forth rows only in reachable free space, with clearance
   and permanent keepouts for stairs or drop-offs. Review the resulting
   routes before sending any driving goals.
3. Before powered tests, verify the physical cutoff, cliff sensing, loss-of-
   command stopping, and a motor bridge that stops on stale inputs. Validate
   obstacle stopping in a controlled area before attempting floor coverage.

### Rehearse the first autonomous goal without movement

Close **Kenny Wheel Control** and any sensor launcher already using the
same ports. Keep motor power off. Set `lidar`, `left`, and `right` to the
verified physical USB paths from this session before running:

```bash
ROS_DOMAIN_ID=77 bash scripts/pi5_ros2_container.bash \
  --lidar "$lidar" --wheel-odom "$left" "$right" \
  python3 -u scripts/pi5_first_floor_goal.py --preflight \
  --log-dir /kenny/artifacts/pi5/first-goal-preflight
```

Preflight starts the drive bridge in monitor mode, checks live scan, wheel
odometry, SLAM and the Collision Monitor publisher, then asks Nav2 for a
clear path to a goal 0.23 m ahead. It does not enable drive or send a
`NavigateToPose` goal. If it stops, inspect the `bridge.log`, `mapping.log`,
and `nav2.log` in the log directory. The physical mode requires an explicit
`--confirm-floor` plus measured `--footprint-radius` and `--stop-radius`;
it uses the normal 75 PWM ceiling, not the bench-only 140 PWM option.
A preflight pass does not validate wheel startup, physical stopping
distance, or unattended operation.

### Check a short plan on a saved map

The smoke script can request a path between two explicit poses in the saved
map. It runs without devices, disallows unknown cells, and checks the
returned path against a configurable circular clearance. The positions
below are offline test coordinates, not where to place or command Kenny.

```bash
bash scripts/pi5_nav2_smoke.bash --map \
  artifacts/pi5/mapping-fixed-scan-xkfqx1ew/room-test.yaml .75 .50 1.20 .40 .30
```

The trial map yielded a 0.54 m path inside one cleared patch. The trial's
starting pose `(0, 0)` was rejected: it had only 0.15 m conservative
clearance with the provisional 0.30 m requirement. Review and expand the
map before using it on the floor; don't lower clearance just to pass.

The same saved map also passed an isolated `NavigateToPose` trial with a
virtual base: 0.42 m traveled, 4.6 cm from the goal, followed by an explicit
zero command. The virtual base uses the saved grid to synthesize odometry
and scans; this is a path-following test, not a hardware or live-obstacle
test. The simulation refuses to start on a non-isolated network.

### Nav2 drive dry-run

`scripts/pi5_nav2_drive.py` is the separate dual-board commissioning bridge.
Close the dashboard before starting it: the bridge owns both serial ports
and publishes `/odom` and `odom -> base_link`. Do not start another odometry
publisher. Its default monitor mode cannot arm either board:

```bash
ROS_DOMAIN_ID=77 bash scripts/pi5_ros2_container.bash --wheel-odom "$left" "$right" \
  python3 -u scripts/pi5_nav2_drive.py
```

Drive mode is separate (`--drive`): it runs the zero-PWM watchdog check
before advertising its enable service. Its input is **stamped** velocity on
`/kenny/drive/cmd_vel`, intended exclusively for the post-Collision Monitor
output. Fresh scan/encoder data and a zero command are required to enable;
no board is armed merely by enabling. A serial/encoder fault stops both
boards and exits. With `--drive`, the startup servo now defaults to a
140-PWM cap; monitor mode remains capped at 75. It has not been calibrated
under load. Do not treat a monitor connection or unit tests
as a successful powered or localization test.

Keep the 200 ms firmware watchdog enabled. The bridge runs at 20 Hz and
requires an acknowledged zero-PWM command on both controllers after arming
before sending motion. If it stops, check the bridge log: `serial command
cadence` or a side-specific acknowledgement failure is a serial/host timing
fault; `Drive safety gate stopped: command stale` is upstream of the serial
bridge. For the latter, confirm fresh `TwistStamped` output from Collision
Monitor on `/kenny/drive/cmd_vel` while a goal is active. Do not substitute
an unconditional keepalive or bypass Collision Monitor.
The `--drive` default selects the operator's measured 140-PWM raised-wheel
breakaway ceiling; pass `--startup-pwm 75` for the lower cap.
Encoder feedback immediately reduces the
duty after detected motion, and speed/stall checks stop both boards on a
fault. This 140-PWM controller has only passed
software and zero-command integration checks; it has **not** driven four
wheels under floor load or verified physical stopping distance.

On the physical zero-PWM bench check, left USB `2.2` and right USB `2.4`
each reported disarmed 218 ms after the last acknowledged zero command.
Both finished disarmed with zero PWM. This verifies the firmware timeout,
not loaded stopping distance.

The operator reports about 140 PWM to start a wheel. In a raised-wheel
left-M1-only trial, a short ramp through 70, 95, 115, 130 and 140 PWM gave
0, 0, 1, 7 and 24 cumulative forward ticks. The wheel coasted to 86 ticks;
the other channels showed zero change during the ramp. Both boards
confirmed disarmed at zero PWM and all counts settled. Treat 140 as a
bench startup reference, not a measured holding duty or a four-wheel
floor-drive setting. The new 140-PWM startup default does not authorize
powered floor driving until all four wheel directions and serial reliability
are verified.

Run the diagnostic gate without passing wheel devices into this container:

```bash
bash scripts/pi5_ros2_container.bash python3 scripts/pi5_drive_dry_run.py --stamped
```

Use `--stamped` when the post-Collision Monitor output is `TwistStamped`; omit
it for `Twist`. The default input is `/cmd_vel`. Check
`/kenny/dry_run/diagnostics` for capped projected speeds and the stop reason.
The ROS service below enables **projection only**; it cannot arm any board.
It requires fresh scan and odometry plus a fresh zero command.

```bash
bash scripts/pi5_ros2_container.bash \
  ros2 service call /kenny/dry_run/enable std_srvs/srv/SetBool '{data: true}'
```

A clean zero remains enabled and idle between goals. Losing the command
while nonzero (over 200 ms), losing scan/odometry freshness (over 350 ms),
or receiving invalid data latches zero until an explicit re-enable. The
node publishes diagnostics only, not wheel commands, and does not verify
obstacle clearance, the ESP32 watchdog, or the physical motor-power switch.

The separate watchdog check is **zero PWM only**. With motor power off,
all four driven wheels clear, and the dashboard closed, it verifies that
each known board acknowledges one zero command and then disarms when no
more commands are sent. It never tests braking or produces motion.

```bash
python3 scripts/pi5_verify_drive_watchdog.py --confirm-raised \
  /dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0 \
  /dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.4:1.0-port0
```

## Two ESP32 wheel controllers

In Kenny's earlier bench setup, the two ESP32 controllers were in hub ports `2.1` and `2.2`, with
links `/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.1:1.0-port0` and
`/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0`. Re-identify
them after changing cables. Both responded to
`HELLO` and `STATUS` at 115200 baud, using `KENNY_SIDE_V3`, disarmed and
reporting zero PWM. Neither board needed a firmware upload.

The protocol replies don't distinguish which board is wired to the left or
right wheels. The native **Kenny Wheel Control** app labels them by USB
port and never arms either board on startup:

```bash
sudo apt-get install python3-tk python3-serial
python3 scripts/pi5_esp32_dashboard.py
```

The **Drive** tab shows live per-wheel RPM and PWM. **Diagnostics &
calibration** shows raw encoder counts and errors, board state, uptime
and the connection log, and can export those details as JSON.
Use `--ports BOARD1 BOARD2` with the verified `by-path` links if you move
the hub to a different Pi USB socket. Check left/right wiring before
using **Save as default** for those new paths. Run only one serial reader
per board.
**Save as default** stores the current setup in
`~/.config/kenny/wheel-control.json` (or under `XDG_CONFIG_HOME` when set).
The launcher uses those saved USB paths unless overridden. An explicit
override does not carry over a saved left/right assignment for different
paths. Bench-safety confirmation never carries over, and opening the app
does not arm or move either board.
The repository documents and implements the host protocol, but does not
contain the exact `KENNY_SIDE_V3` source flashed on these boards.

For a guarded motor bench test:

1. With motor power disconnected, trace the wiring. Select which USB
   board is left; the other becomes right. Turn one wheel by hand at a time
   to check the counts, encoder mapping and counts per wheel revolution
   (the starting value on Kenny is 1,320 counts per wheel revolution).
2. Lift all driven wheels clear of the floor, keep clear of moving parts,
   and confirm an accessible physical motor-power cutoff. Use a low PWM
   limit. Select one motor first and verify that a forward command actually
   spins it in the forward direction before testing more motors.
3. **Manual PWM** sets each wheel's duty directly. **Match wheel RPM**
   uses one shared RPM target by default, up to 180 RPM. Choose **Set different targets
   per wheel** if you need individual RPMs. The app adjusts PWM from
   each encoder's feedback, within the **PWM ceiling**. **Swap left/right
   encoder channels** in **Diagnostics & calibration** sets the
   encoder-to-motor mapping.
   Targets above 22 RPM ramp from 18 RPM within the PWM ceiling and hold time.
   Use one shared target for a straight-drive bench check; unequal per-wheel
   targets intentionally command different speeds. If a board trips, the
   Diagnostics log names the affected motor and gives the measured overspeed
   or the encoder error counter change. Higher targets
   are not a guarantee of measured speed, and 180 RPM has not been
   verified on the bench.
4. Hold **Forward**, **Reverse**, or **Signed targets** to command the
   selected wheels. Release, move out of the button, press **Esc** or
   **STOP**, or switch windows to stop. Each hold expires after four
   seconds; don’t rely on the software stop as a power cutoff.

   In RPM mode the default starts the selected wheels in short succession,
   then runs them together. Select **Start all selected wheels together**
   to start both boards on the same software deadline. USB scheduling and
   each motor's breakaway time can still differ. This option draws more
   startup current; if a wheel stalls or a board resets, stop and use the
   staggered start. The earlier successful 18 RPM–equivalent bench run
   used staggered start.

### Measured low-speed bench profile

`scripts/pi5_auto_map_motors.py` can identify motor-to-encoder channels on
the **current** left `2.2` / right `2.4` USB assignment without relying on the
older profile below. It requires a current operator confirmation that all
four wheels are raised clear of the floor and the physical motor cutoff is
within reach. It checks both watchdogs at zero PWM, tests one motor at a time
with a maximum of 140 PWM and 450 ms, checks encoder speed, channel isolation,
acknowledgements and final disarm, and refuses to write a mapping unless all
four channels are unique. An inconclusive wheel stops the entire attempt.
The output records **encoder sign for positive PWM**, not verified physical
forward direction or a loaded startup setting. It must not be run on the
floor, and the bridge must not automatically adopt the mapping before a
physical-forward check.

With Kenny's verified USB assignment (left `2.1`, right `2.2`), single-
wheel checks mapped left M1/M2 to encoder C0/C1 and right M1/M2 to C1/C0.
Use **Swap right encoder channels** only for that wiring. The app uses
per-wheel startup PWM and staggered starts for the verified mapping in
the low-speed range around the measured setpoint.

One hand turn per wheel gave 1,327, 1,439, 1,322 and 1,299 counts for
Left M1, Left M2, Right M1 and Right M2, with no new encoder errors.
This supports 1,320 counts per revolution rather than the original 660;
repeat the left M2 measurement with a wheel mark to check its outlier.
The old 35 RPM bench test therefore targeted approximately 17.5 physical
RPM. Its corrected final averages were 17.3, 18.1, 17.6 and 18.4 RPM
respectively. Instantaneous speed still varied, and the test did not
validate speed under load. The encoder errors seen on left C1 during
powered runs remain a separate issue. No ROS motor bridge or autonomous
motion is enabled here.

The UI follows Nielsen Norman Group's [usability heuristics](https://www.nngroup.com/articles/ten-usability-heuristics/)
and [progressive disclosure](https://www.nngroup.com/articles/progressive-disclosure/):
show connection status and the next required step on the drive screen,
keep software STOP visible, and put raw telemetry and calibration in a
separate tab.
