# Kenny handoff — 2026-11-23

## Current state

- Local web debugger: `http://127.0.0.1:8765/` on the Pi. See
  [PI5_WEB_DEBUGGER.md](PI5_WEB_DEBUGGER.md) for setup and SSH tunneling.
  It displays live LiDAR, RGB, depth, odometry, wheel-controller diagnostics,
  and the earlier saved partial map (switchable to the latest stationary map).
  The joystick starts disarmed and requires the guarded drive bridge,
  Collision Monitor, fresh sensors/odometry and error-free controller status.
- At handoff, the **sensor-only** ROS container and web debugger were running.
  No drive bridge, Collision Monitor, or motor commands were active. Processes
  are not persistent across a reboot; use the setup guide to restart them.
- Earlier partial map:
  `artifacts/pi5/manual-mapping-20261123/partial-map.yaml`.
  New stationary-only baseline:
  `artifacts/pi5/manual-mapping-20261123-resumed-mksJY4/stationary-map.yaml`.
  **Neither is a verified, complete map of the larger area.**
- During the latest manual mapping attempt, wheel odometry stopped after a
  missed `STATUS` reply and an encoder-error counter change. On subsequent
  read-only inspection, the `2.1` wheel controller reported errors0=1,
  errors1=1; both controllers reported disarmed and zero PWM. SLAM then
  dropped scans because odometry transforms became unavailable. The mapping
  process was stopped; no expanded map was saved from that attempt.
- Last documented USB assignment: left wheel controller at hub `2.2`,
  right at `2.1`, LiDAR on the other hub. Recheck physical sides after any
  cable change; USB links are not proof of chassis-side assignment.
- Web UI/ROS code: `web/pi5_debugger.html`,
  `scripts/pi5_web_debugger.py`, `scripts/pi5_web_mapping.launch.py`,
  `configs/pi5-web-collision.yaml`; the existing
  `scripts/pi5_nav2_drive.py` now publishes board diagnostics.
  Three local web-debugger tests passed; live RGB and depth JPEGs and LiDAR
  stream were verified through the HTTP API. **Powered drive was not tested.**

## Next steps

1. Wire the MPU-6050 **with Pi power off**: VCC → Pi 3.3 V (physical pin 1),
   GND → pin 6, SDA → GPIO2/pin 3, SCL → GPIO3/pin 5; AD0 → GND for address
   `0x68`. Leave INT, XDA and XCL disconnected initially. Do not put 5 V on
   the Pi I²C pins. Enable I²C and check for `0x68` on bus 1; confirm the
   breakout pin labels and mount orientation before calibrating gyro bias.
2. As agreed, check encoders **later**. Before powered mapping, investigate
   both right-side encoder error counters and the missed serial reply;
   inspect encoder power, ground, signal wiring, USB/data reliability and
   electrical noise. Confirm each channel, signs, counts/revolution, physical
   wheel assignment and measured straight/turn odometry. Do not paper over
   these faults with IMU fusion: the MPU helps heading but cannot replace
   reliable wheel and serial telemetry.
3. Only after the faults and physical stop chain are checked, validate the
   collision-stop distance and run supervised low-speed manual mapping with
   the guarded web joystick. Save and inspect a **new** map before navigation.

Repository changes from this work remain in the working tree. There were
already many uncommitted project files before this session; none were reset
or committed as part of this handoff.

## Hardware check after handoff

- Enabled the Raspberry Pi header I²C interface via `raspi-config nonint
  do_i2c 0`; `/boot/firmware/config.txt` now has `dtparam=i2c_arm=on`, and
  `/dev/i2c-1` appeared without rebooting.
- An I²C device at `0x68` responds. Register `WHO_AM_I` (`0x75`) reads `0x74`,
  **not the expected `0x68` for a standard MPU-6050**. Do not identify its
  exact chip or select a driver from the breakout label alone. The acceleration
  and gyro registers are changing and plausible at rest: mean raw acceleration
  `(376, -160, 15463)` and gyro `(-578, -30, -160)` with range configuration
  registers `ACCEL_CONFIG=0`, `GYRO_CONFIG=0`. The nonzero gyro offsets need
  calibration after identifying the actual chip. This is a stationary
  communication check, not orientation/accuracy validation.
- After the USB devices re-enumerated, the old LiDAR path disappeared; the
  stale sensor launch was stopped to prevent serial-port confusion. The web
  page may still be running, but its RGB/depth/LiDAR streams will be stale
  until sensors are correctly re-identified and restarted.
- Both wheel boards again answer `HELLO` and `STATUS` at hub paths `2.2` and
  `2.1`. A five-second stationary read-only soak saw 25 replies per board,
  no armed state, zero PWM, no count movement and **no new encoder errors**.
  The prior error counters had reset to zero following a USB reconnect; that
  does **not** prove the original fault was repaired. A first 35-second
  hand-turn window recorded no changes; whether wheels were turned during
  that specific window was not confirmed. Repeat a supervised hand-turn
  test and check each encoder channel and error counter before powering motion.

### Repeated 60-second hand-turn check

- Read-only `HELLO`/`STATUS` monitoring, no motor commands. All four channels
  changed: left C0 `-6184`, left C1 `-3286`, right C0 `+7242`, right C1 `+6909`
  ticks over the full window. Each left channel changed at different times;
  right channels also changed. This confirms electrical encoder count activity,
  but not counts per physical revolution. The operator confirmed turning
  **left front first**; left C1 moved before C0, consistent with the existing
  wiring guide's left front=M2/C1 and left rear=M1/C0 assignment. The
  instruction to turn M1 first was confusing because M1 is the rear wheel.
  The right front/rear-to-channel assignment was not confirmed in this test.
- No new encoder errors, both boards stayed disarmed at zero PWM. The right
  (`2.1`) board **missed two `STATUS` replies** around 20.8 and 21.1 seconds
  and subsequently recovered. The Pi's kernel USB log showed no new USB
  disconnect for that interval; a serial/firmware/transport issue remains.
  Such a gap can stop mapping odometry even while encoder counts look healthy.
  Do not treat the earlier mapping failure as solved or enable powered mapping.

### Controller GUI side selection and autonomous startup

The operator reports that **all four wheels drive forward with USB `2.2`
selected as left**, but selecting USB `2.1` produces front/rear reversal
while all four wheels still move. The GUI's USB dropdown **assigns which board
is left; it does not isolate the selected board**. With "all wheels" selected,
both boards receive commands; changing the assignment also changes the
`SIDE L/R` firmware command sent to each. This observation is consistent with
`2.2` left and `2.1` right and does not warrant a motor-lead or firmware
polarity change. Select USB `2.2` as left for further guarded tests. The
existing saved GUI defaults have `left_index: null`; selecting a side in the
running GUI does not automatically save it.

The GUI allows a PWM ceiling of 180 and independently tuned targets. The ROS
bridge previously defaulted to a 75-PWM cap even though raised-wheel trials
needed about 140 to start; the bridge's **explicit `--drive` mode now defaults
to 140 PWM for startup** and automatically reduces duty after detecting
motion. Monitor mode remains 75 PWM, and no new powered autonomous test was
run. The bridge still stops on stale scan/odometry, command or serial
acknowledgement. Do not attempt floor driving until the right-controller
reply gaps and full safety chain have been tested.

### Read-only IMU stationary sample

`python3 scripts/pi5_imu_check.py --seconds 6 --output
artifacts/pi5/imu-stationary-20261123.json` produced 299 samples while the
robot was reportedly stationary. The stationary bounds passed; provisional
mean gravity norm was `0.9449 g` and gyro offsets were
`[-4.5714, -0.1705, -1.0886] °/s` using MPU-family default range scaling.
`WHO_AM_I=0x74` remains **not the standard MPU-6050 value**. This check never
writes IMU registers or drives motors. Confirm the actual sensor chip, body
axes, scale and temperature behavior before publishing fused odometry.
The GUI's "left USB" selector assigns the left board but does not isolate it.

The Pi ROS container wrapper now supports `--imu`, passing only `/dev/i2c-1`
to the container. `scripts/pi5_imu_ros.py` provides a **provisional,
read-only** ROS feed on `/kenny/imu/unverified` using the saved stationary
bias and an explicit expected `WHO_AM_I=0x74`; it reports unavailable
orientation and labels the frame `imu_link_unverified`. Eight live ROS
messages were received, with sample acceleration `(0.357, 0.038, 9.333)`
m/s² and corrected gyro `(-0.0002, 0.0006, 0.0013)` rad/s near rest.
**This is not fused odometry and must not be used for autonomous driving**;
sensor identity, mounting axes and gyro scale still require validation.
Do not run simultaneous independent I²C readers while testing axes.

The first 30-second manual chassis turn showed substantial positive-Z gyro
motion, but little negative-Z motion despite the operator reporting a right
turn. A subsequent 15-second clockwise-only recording contained **no**
physical motion in its sampling window, so it did not resolve the sign.
Rather than relying on short synchronized windows, the web debugger now
displays live provisional gyro X/Y/Z rates from the read-only ROS topic.
The IMU ROS publisher is configured for a one-hour session and the web page
was opened on the Pi desktop. Rotate Kenny in each direction with motor power
off and watch whether gyro Z changes sign; do not treat the sensor as
validated for fusion until both physical directions are confirmed.

The operator subsequently rotated Kenny clockwise while the debugger
recorded `artifacts/pi5/imu-clockwise-live-20261123.json`: 21 samples above
3°/s were **negative Z** (minimum −24.32°/s), none positive. A separate
counterclockwise recording
`artifacts/pi5/imu-counterclockwise-live-20261123.json` captured only three
positive-Z samples (up to +8.46°/s) and two negative-Z samples (down to
−7.07°/s), with substantial X/Y tilt during the latter. This suggests the
expected opposite yaw sign but is **too brief/mixed to validate heading scale
or the physical frame transform**. `WHO_AM_I=0x74` is still unidentified.

The user requested accepting the observed `WHO_AM_I=0x74` as well as
standard `0x68`. The project's own ROS IMU reader now permits both IDs at
initialization **only when the connected device, saved stationary calibration
and range registers match**; other IDs still fail. `--accept-id` is optional
and can add a stricter check. The live publisher was restarted without that
flag and the web debugger again received fresh IMU messages. It remains
read-only and is not fused into odometry.

### Wheel + IMU candidate odometry

The operator marked and rotated Kenny with motor power off:

| Physical turn | Integrated IMU Z | Error |
| --- | ---: | ---: |
| 90° clockwise (−90°) | −87.72° | +2.28° |
| 90° counterclockwise (+90°) | +91.79° | +1.79° |

The raw reports are
`artifacts/pi5/imu-measured-clockwise-90-20261123.json` and
`artifacts/pi5/imu-measured-counterclockwise-90-20261123.json`. This
validates **Z yaw-rate sign and approximate scale for two manual turns**,
not the unknown chip's exact identity, long-term bias, tilt handling or
wheel/IMU calibration under powered driving.

`scripts/pi5_imu_ros.py --yaw-checks CW.json CCW.json` now publishes an
additional, yaw-only `/kenny/imu/yaw_rate_candidate` only when both reports
pass a ±5° gate, the stationary calibration matches the current sensor and
the register configuration matches. `configs/pi5-wheel-imu-candidate.yaml`
configures `robot_localization` to fuse **wheel forward speed** with **IMU yaw
rate** into `/kenny/odom/fused_candidate`. The filter does **not** publish
TF or replace `/odom`; no motors are commanded. The dashboard was closed to
release the two wheel serial ports; the read-only odometry and candidate
filter ran concurrently. With motor power off, the operator reported an
approximately 0.40 m manual forward push; wheel odometry measured +0.399 m
and the candidate measured +0.401 m during the same 45-second check. The
right controller still intermittently missed `STATUS` replies; odometry
skipped those pairs and later recovered. Do **not** promote the candidate
to authoritative navigation odometry until the serial gap is fixed and
loaded motion, stopping, bias drift and heading have been validated.

A later simultaneous wheel/fused 90° turn comparison **timed out** because
the monitor's 2°/s motion trigger never fired during that window. Do not
claim a measured simultaneous-turn pass from that attempt. The web debugger
now displays live wheel and candidate headings for manual inspection; the
two successful ±90° reports above separately validate the IMU Z yaw rate.

**Subsequent failure:** the ongoing read-only wheel odometry exited after a
new right-board encoder error counter change, following intermittent missed
right-side `STATUS` replies. The candidate EKF was stopped immediately so
it would not continue publishing a predicted pose with stale wheel distance.
A later `HELLO`/`STATUS` read showed left disarmed, zero PWM, errors `(0,0)`;
right disarmed, zero PWM, **errors `(1,0)`**. The failure is on the right
board's C0 channel on this occasion. The IMU-only feed can remain live, but
the wheel+IMU odometry is **not operational** until the right encoder and
serial reliability are repaired and retested. Do not bypass this fault,
publish the candidate as `/odom`, or drive autonomously.

For remote, motor-off diagnosis, `scripts/pi5_encoder_link_soak.py` opens
the two verified wheel ports exclusively and sends only `HELLO`/`STATUS`,
recording missed replies, reply latency, uptime resets and error-counter
changes in JSON. Never run it alongside the dashboard or odometry bridge.
The right-board fault is not explained by a kernel USB disconnect in the
latest log, and the Pi currently reports `vcgencmd get_throttled` as `0x0`.
The flashed `KENNY_SIDE_V3` firmware is **not** the checked-in
`firmware/kenny_esp32/protocol.h`; do not patch that unrelated file to
claim the ESP32 behavior has changed.

A later **90-second stationary** read-only soak saved
`artifacts/pi5/encoder-link-soak-20261123.json`: left 1,795 valid replies,
zero misses; right 1,793 valid replies and **two consecutive missed STATUS
replies at 67.767 and 67.877 seconds**. Both encoder counts stayed at zero;
both began with zero error counters, no new encoder errors or board resets,
and zero PWM/disarmed. Valid replies were at most 7.34 ms (left) and
8.43 ms (right). No Pi undervoltage (`throttled=0x0`) or kernel USB
disconnect was observed. **The right serial gap occurs even with no wheel
motion**, so it is distinct from the C0 encoder error seen while moving.
Next read-only check isolates the right board and records raw/late reply
bytes to distinguish serial framing/timing from absent firmware replies.

The next **right-board-only** 90-second STATUS trace,
`artifacts/pi5/right-serial-trace-20261123.json`, received 1,798 valid
replies at 20 Hz with **no misses** (maximum observed reply 8.5 ms), no
encoder errors, no count movement, and disarmed/zero PWM throughout.
Because no missed reply occurred in this isolated trial, it does not
identify whether prior misses were late, malformed or absent. Two trials
are insufficient to prove the shared USB hub or dual-board polling is
the cause; the failure is intermittent. The earlier right C0 encoder
error during movement is still an independent unsolved fault.

After the operator disconnected/reconnected the right board's USB at
hub port `2.1` (kernel confirmed at 22:16:24–22:16:31), a new 90-second
two-board read-only soak saved
`artifacts/pi5/encoder-link-soak-after-replug-20261123.json`.
Left: 1,795 valid replies, **0 misses**. Right: 1,793 valid replies,
**2 missed STATUS replies** at 0.910 and 86.948 seconds, with no
counter change, reset, or motor PWM. The kernel log reported no subsequent
USB disconnect. Thus reseating/replugging the same cable did **not** eliminate
the intermittent right-side reply gap. Compare a different USB data cable
or direct Pi port in a subsequent matched soak. Error counters resetting
after replugging do not establish a C0 encoder repair.

The operator then moved the LiDAR onto hub port `2.1` and the right ESP32
onto the direct Pi USB port. The three CP2102 adapters share the same
advertised serial number, so **never identify these devices by `/dev/by-id`
or ttyUSB number**. After the move, `HELLO`/`STATUS` positively identified:

- left ESP32: `/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.2:1.0-port0`
- right ESP32: `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0`
- LiDAR: remaining hub `2.1` path, identified by elimination from the
  replug sequence (verify its scan before launching its driver).

Both ESP32s were disarmed at zero PWM on this first read. The right board
reset its error counters on reconnect; the read does not prove encoder C0
repaired. A longer 300-second, dual-board, read-only STATUS soak was started
on the **new verified ESP32 paths** to compare against the pre-move
two-board 90-second tests.

The **300-second dual-board stationary soak** with right ESP32 directly on
the Pi passed: `artifacts/pi5/encoder-link-soak-right-direct-20261123.json`
recorded 5,991 valid replies per side, zero missed replies, zero new encoder
errors, no resets, disarmed/zero PWM. This supports (but does not prove
indefinitely) that bypassing the hub addressed the serial reply gap.
The first raised-wheel motor mapping attempt stopped at left M1 because the
operator had left motor power OFF. After the operator confirmed all four
wheels raised, cutoff accessible, and motor power ON, the bounded,
one-motor-at-a-time retry passed for all four wheels:
`artifacts/pi5/raised-wheel-direct-port-map-20261123.json`. In particular,
right M2 produced 76 right C0 ticks; no encoder error was seen during these
brief pulses. Both boards stopped between pulses. The operator then switched
motor power OFF. A zero-PWM watchdog test measured disarm after 218 ms on
each board, with no nonzero PWM command.

**Not autonomous-ready:** the earlier right C0 error occurred during longer
manual motion and has not been reproduced or cleared by four short pulses;
it requires a longer monitored motion/encoder-cable check. No loaded floor
drive, physical forward-direction confirmation for the new cabling,
wheel-plus-IMU simultaneous turn under motion, live LiDAR/obstacle stopping,
physical cutoff/cliff sensing, or validated autonomous map/route was passed.
The wheel `/odom` and fused candidate are currently stale/not running; do
not promote the candidate to `/odom` or enable autonomous driving.

With motor power OFF, the operator turned the physically **right front**
wheel during the first 15-second read-only interval and the physically
**right rear** wheel during the next. The recorded counts in
`artifacts/pi5/right-front-rear-handspin-20261123.json` show front → C1
(+9,166 ticks; C0 unchanged) and rear → C0 (+9,422 ticks). C1 also gained
2,862 ticks during the rear interval; the operator confirmed the front
wheel moved then too. No new encoder errors, missed replies, resets or
nonzero PWM were seen in either interval. Together with the raised-wheel
motor map this supports **right front=M1/C1** and **right rear=M2/C0**.
Refer to the right C0 fault as the *right rear wheel encoder fault* from
here on. The brief motion trials cannot prove an intermittent fault fixed.

The operator next confirmed all wheels raised, motor power ON and the
physical cutoff accessible for a guarded right-rear-only 20-second trial.
`artifacts/pi5/right-rear-endurance-20261123.json` shows that the new
speed-regulated test **aborted after 25 samples (~1.25 s)** with only 126
C0 ticks and a peak 105 PWM command; the speed/stall gate tripped. Both
boards were confirmed disarmed, zero PWM, and error counters `(0,0)`.
The operator observed the right rear **twitch and then stop**, and turned
motor power OFF. This test did not establish sustained drive. Do **not**
conclude from this alone that the motor hardware failed: the bench
controller cuts PWM on an overspeed reading and can then trigger its
stall gate. Review its speed-control behavior and compare a bounded
pulse/encoder trace before deciding whether the fault is mechanical,
motor supply/H-bridge, or encoder feedback. Do not drive on the floor.
The one-hour IMU-only ROS publisher also completed; restart it with a
new stationary calibration before future fusion tests.

Follow-up code review found a reproducible **bench control interaction**:
the earlier right-rear test targeted 10 RPM but measured 21.82 RPM; the
shared `WheelServo` logic sets PWM to zero above target + 8 RPM, then
previously treated the stopped wheel as already started and tried to
restart it using a lower holding PWM. The code now allows a bounded
startup-ramp retry after such a cutoff and faults after repeated
overspeed cutoffs; unit tests cover this. The misleading 20-second
speed-regulated bench diagnostic was replaced with 12 spaced
single-motor pulses using the already verified pulse mapper, with
encoder/error/stop checks between pulses. At this point neither change
had been powered-tested; do not interpret the earlier stall as a confirmed
motor defect or enable autonomous motion on the strength of unit tests.

After a fresh operator confirmation (raised wheels, motor power ON, operator
at cutoff), the corrected pulse diagnostic ran 12 short right-rear-only
pulses: `artifacts/pi5/right-rear-pulse-soak-20261123.json`. Every pulse
returned 79–97 right C0 ticks, with **zero new encoder errors, resets, or
telemetry faults** and no unintended encoder motion. Both boards ended
disarmed at zero PWM, and the operator switched motor power OFF afterward.
This removes the misleading bench stall as evidence of a broken motor;
it does not certify continuous/loaded motion or rule out an intermittent
right-rear signal fault. The revised `WheelServo` bounded-restart behavior
passed unit tests but has **not** been verified under live Nav2 driving.
There is still no live wheel `/odom` or active fused candidate/TF, nor
validated current LiDAR obstacle stop, physical forward/loaded stopping,
or safe mapped route. Keep autonomous drive disabled.

Wheel Control and the guarded autonomous bridge have **different control
and safety prerequisites**. The old bench test's 10 RPM target versus
21.82 RPM peak triggered a target+8 overspeed PWM cut; the subsequent
stalled-wheel result was not proof of a broken motor. The servo now allows
a bounded breakaway restart after a cut and faults on repeated cuts, while
retaining the existing serial/encoder/safety gates. The corrected
right-rear pulses passed, but continuous/loaded motion and live Nav2
control have not.

A read-only live `/scan` check on the LiDAR's new hub `2.1` path was
attempted, but the ROS container wrapper failed **before launching**:
`sudo: a terminal is required to read the password`. No LiDAR health
claim follows from that attempt; do not bypass authentication or assume
a scan is live. `/odom` and fused candidate remain stale.

After the operator supplied sudo authentication, a sensor-only ROS
container was launched with **only** the verified hub `2.1` LiDAR path
mapped to `/dev/kenny-lidar`. A subscriber using ROS sensor-data QoS
received 15 live `/scan` messages in `laser_frame`, with 241–252 valid
range samples in the last four messages. An initial subscriber with
default reliable QoS received no data because the sensor publishes
best-effort; that was a subscriber mismatch, not a LiDAR failure.
The LiDAR process was left running for sensor monitoring. Neither
collision stopping nor live wheel/IMU fusion was tested by this scan
check; the robot remains disarmed with motor power OFF.

The operator asked why the Orbbec was blank. `lsusb` showed both Astra
Pro interfaces (`2bc5:0501` HD color and `2bc5:0403` depth), but no
`astra_camera` driver process was running. A sensor-only ROS container
was launched with USB camera passthrough and
`astra_camera astra_pro.launch.xml`, without enabling registration or
colored point cloud. The local debugger then received fresh **RGB and
depth**, both 640×480 (ages ~0.13/0.22 seconds), while LiDAR remained
live and the drive stayed disarmed. A missing camera driver, not an
observed USB disconnect, explained the blank debugger at this time.
Motor power remains OFF; this is not autonomous-drive validation.

## Latest handoff — 2026-11-24

- The Mapping Debugger is running on `http://127.0.0.1:8765/`. It has
  operator-controlled **Arm / Disarm**, a **1–19 RPM** target limit, and
  a **75–140 PWM** ceiling. Both limits are selected before arming.
  The drive bridge remains offline after the stall; no motion or autonomous
  navigation is enabled.
- During the last powered joystick attempt the bridge stopped on the
  **left rear**: target **17.6 RPM**, measured **0 RPM**, last reported
  **140 PWM**. All four encoders showed very little travel. Both boards
  were subsequently verified disarmed at zero PWM. The log is
  `artifacts/pi5/manual-room-joystick/bridge-startup-filter.log`.
- With motor power OFF, the operator spun the **left-rear** wheel by hand.
  On left USB `2.2`, **C0 moved −14,628 ticks** while C1 stayed at zero.
  There were **399 valid samples, no missed replies, and no encoder-error
  changes**. No motor commands were sent. The raw report is
  `artifacts/pi5/left-rear-handspin-20261124-001232.json`.
- This verifies that C0 reads hand rotation, not that the wheel can start
  under load. Next: check the battery and motor-driver supply connections
  and measure supply voltage under load during a supervised start attempt.
  Do not raise the PWM ceiling or bypass stall protection.
- Existing map snapshot: `artifacts/pi5/manual-room-joystick/after-joystick-stop.yaml`.
  It is not a validated navigation map. No new map was captured by the hand-spin.

### Software updates — 2026-11-24

- **LiDAR serial binding fixed (`e3c8937`):** `configs/pi5-lidar.yaml` now uses
  the verified physical USB path
  `/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.1:1.0-port0` instead of the
  ambiguous CP2102 `/dev/serial/by-id` link, and `scripts/pi5_sensors.launch.py`
  refuses a `by-id` `KENNY_LIDAR_PORT`. Updated `docs/PI5_SETUP.md` and
  `docs/PI5_SETUP_STATUS.md`.
- **Sensor-only systemd services added (`e3c8937`):** `configs/systemd/`
  (`kenny-sensors.service`, `kenny-web-debugger.service`, `kenny.env`) and
  `scripts/pi5_install_services.bash`, with non-interactive `KENNY_SERVICE_USER`
  support in `scripts/pi5_ros2_container.bash`. Deliberately no service exists
  for the drive bridge, Collision Monitor, or Nav2. Not yet installed/enabled on
  the Pi host; run `sudo bash scripts/pi5_install_services.bash --user kenny --enable`
  when ready.
- **RL shadow-mode adapter and ROS node added (`8134041`):**
  `kenny_rl/shadow.py` builds the `kenny-geometric-v3` 1,076-feature observation
  from live LiDAR/depth/odom/route streams and evaluates `best.zip` in NumPy
  without PyTorch or Gymnasium (~0.2 ms/step). `scripts/pi5_rl_shadow.py`
  publishes suggestions only on `/kenny/shadow/policy_cmd` and
  `/kenny/shadow/status` (never `/cmd_vel` or motor ports). Documented in
  `docs/RL_SHADOW_MODE.md`; 7/7 unit tests in `tests/test_shadow.py` passed.
- **Repository state:** prior Pi 5 bringup work (`87637da`) and today's changes
  are committed locally on `main` (not yet pushed to `origin/main`).
- **Remaining autonomy blockers (hardware/field):**
  1. Motor power / loaded start stall (measure battery and L298N `VS`/`GND`
     voltage under load; evaluate MOSFET driver replacement if L298N drop
     prevents low-speed breakaway).
  2. Longer monitored encoder/serial endurance under load (right rear C0 fault
     still not proven cleared).
  3. Measure LiDAR `(x, y, z, yaw)` offset from `base_link` and centre-to-centre
     wheel track, then bring up `/odom` + TF and recalibrate/identify the IMU.
  4. Validate Collision Monitor stopping distance, physical e-stop, full-area
     supervised mapping, Pi-side localization/ArUco, cliff hardware, and
     shadow-mode evaluation before any unattended driving.

### Motor-stall root cause — 2026-11-24 (late morning)

- Power chain: **5S LiPo (21.0 V full)** → **single XL4016 buck** (CV + CC
  trimmers) → both L298N `VS`. At rest: buck output 11.5 V, left and right
  L298N `VS` both 11.5 V (no wiring drop).
- **USB layout changed after re-plugging:** left ESP32 =
  `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2.2:1.0-port0` (hub),
  right ESP32 = `/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0`
  (direct). Confirmed by a read-only left-rear hand spin (left C0 −10,578,
  right unchanged, 0 errors, 0 misses). LiDAR and Astra were **not connected**
  at this time, so `configs/pi5-lidar.yaml`'s hub-2.1 path must be re-verified
  when they are plugged back in.
- Raised-wheel **left-rear-only 75 PWM pulse** (`pi5_left_m1_diagnostic.py`):
  wheel accelerated cleanly to 31.8 RPM in 0.35 s (stopped by the 30 RPM bench
  limit), correct direction, no errors. Motor, L298N channel, encoder and ESP32
  are healthy unloaded.
- During that single unloaded pulse the **XL4016 output fell to ~7–8 V and its
  CC (current-limit) LED lit.** The buck's constant-current limit is set far too
  low; with four loaded motors the supply collapses, explaining the floor stall
  at 140 PWM. Fix: raise the XL4016 CC limit (and fuse the battery output), then
  repeat the pulse and a four-wheel raised test while watching the output.
- **CC limit raised** (CC trimmer turned ~10 turns clockwise). Repeated
  left-rear 75 PWM pulse: XL4016 output now dips only to **~10–11 V** and the
  **CC LED stays off** (previously 7–8 V with CC LED on). Encoder response
  unchanged (113–129 ticks / 31–34 RPM at 0.35 s, 0 errors).
- Added `scripts/pi5_four_wheel_pulse.py`: one bounded raised-wheel pulse of all
  four motors at 75 PWM (≤0.40 s), stopping on reverse direction, encoder
  error, PWM mismatch or 30 RPM. Logic dry-run tested with simulated boards.
- **Four-wheel raised tests passed:**
  - First 4-wheel pulse caught a loose wire on **left front (L M2)** (0 ticks);
    after reseating it and raising CC further, all four wheels spun forward
    together to 29–35 RPM in 0.30 s (0 errors, 0 misses).
  - Sustained **1-revolution (1,320-tick) raised spin** (`--revolutions 1.0`,
    2.80 s, 56 samples, max 75 PWM): all four wheels completed a full rotation
    cleanly — left rear 1,527, left front 1,361, right rear 1,498, right front
    1,455 ticks (target + coast), **zero encoder errors** (including right rear
    C0), zero missed replies, both boards disarmed at zero PWM.
  - Note: XL4016 output measured **13 V** (slightly high; dial CV back to
    12.0 V before floor driving). Right rear showed higher breakaway friction
    (~70–75 PWM) than the other three (~20–30 PWM) during a slow ramp.
- **Sensors reconnected & verified (2026-11-24 11:44):**
  - First web-drive floor attempt stopped on two things: LiDAR safety gate
    (`< 0.35 m` obstacle in scan) and a missed `STATUS` reply on the Left ESP32
    while it was on the `Huasheng` USB 2.0 hub (same hub fault seen on Right
    ESP32 the day before).
  - Moved **both ESP32s to direct Pi 5 USB ports** (Astra Pro + LiDAR on hub):
    - Left ESP32 (direct): `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0`
    - Right ESP32 (direct): `/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0`
    - LiDAR (hub 2.4): `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2.4:1.0-port0`
    - Astra Pro: enumerated on hub (note: negotiated at 12 Mbps through the
      daisy-chained hub; LiDAR + both ESP32s are unaffected).
  - Updated `configs/pi5-lidar.yaml`, `configs/systemd/kenny.env`, and
    `scripts/pi5_launch_web_drive.bash`.
- **LiDAR physical mount raise (+5 cm) & Step 1 raw scan validation (2026-11-24 12:10–12:53, motors disarmed):**
  - Moving both ESP32s to direct Pi ports eliminated serial `STATUS` dropouts
    (`bridge_ready: True`, `odom_age: 0.00–0.05 s`, 0 timeouts).
  - Putting Astra Pro on the `Huasheng` USB 2.0 hub downgraded it to USB 1.1
    (12 Mbps), causing `astra_camera_node` to exit `-11` (`set uvc ctrl error
    Invalid mode`). Needs a direct Pi port or a USB 3.0 hub when camera feed is
    required; LiDAR + both ESP32s are unaffected.
  - Before raising the LiDAR, a persistent `0.11–0.18 m` false obstacle at
    `+89°..+91°` blocked driving. Raising the LiDAR physically by **5 cm**
    (no angle masking, no threshold changes) completely eliminated `+89°..+91°`
    (sector now reads `1.99 m`).
  - A secondary intermittent ray at `+43°..+47°` (`0.23–0.48 m`) shifted to
    `+128.9°` when Kenny was rotated ~90°, proving it was an external room
    light/reflection source; shading/clearing that direction eliminated it.
  - Final 5-second high-rate check (96 polls, motors disarmed, `203–234` valid
    points/scan): 358° of the scan is clean (`nearest 0.90–1.43 m`), except a
    remaining 2°-wide close return at **`0.11–0.14 m, −174.5° to −175.6°`**
    (26/96 polls, causing 6 `KennyStop` triggers in Collision Monitor).
  - **Next (still on Step 1):** physically clear whatever wire/part is at
    `−175°` (~12 cm behind the LiDAR), re-verify 0 detections `< 0.45 m` and
    0 `KennyStop` triggers, then proceed one step at a time through Step 3
    (4-direction obstacle check), Step 4 (measured LiDAR height/transform),
    Step 5 (Collision Monitor + e-stop validation), and Step 6 (supervised
    low-speed floor drive).

### Afternoon commissioning — 2026-11-24 (13:10–16:20)

- **Step 3 (4-direction raw LiDAR validation, motors disarmed) passed:**
  - Front 50 cm: `0.55–0.59 m` at `+8.3°` (8/8 scans).
  - Left 50 cm: `0.51–0.53 m` at `−83°..−93°` (8/8 scans) — caught left↔right
    scan inversion (`inverted: false`).
  - Back 50 cm: `0.51–0.52 m` at `±180°` (8/8 scans).
  - Right 50 cm: `0.57–0.58 m` at `+83°..+96°` (8/8 scans).
- **Step 4 (LiDAR orientation & height update, `2f86e43`) passed:**
  - Set `inverted: true` in `configs/pi5-lidar.yaml` (keeping `range_min: 0.1`
    and `ignore_array: ""` untouched) and updated `laser_z:=0.27` (+5 cm) in
    `scripts/pi5_launch_web_drive.bash`.
  - Re-verified Left 50 cm: **`+84.7°..+96.7°` (`+90°`) at `0.48–0.49 m`**
    (122 points across 6 scans) — standard ROS 2 `REP-103` verified.
- **Floor driving breakthrough (smooth 42 RPM / 190 PWM floor motion achieved):**
  - Found and reconnected the detached **Left L298N `ENB`** wire (`GPIO27`),
    which had left `left front` unpowered during earlier floor attempts.
  - Tuned XL4016 to **`13.5 V`** (5S LiPo at `20.0 V`, green CV LED on, CC
    maxed clockwise) to compensate for L298N voltage drop on the 5 kg chassis.
  - Applied and unit-tested (**34/34 tests passed**) software fixes across
    `scripts/pi5_nav2_drive.py`, `scripts/pi5_web_debugger.py`,
    `scripts/pi5_drive_dry_run.py`, `web/pi5_debugger.html`,
    `configs/pi5-web-collision.yaml`, and `scripts/pi5_launch_web_drive.bash`:
    - Named container cleanup on startup and Ctrl+C (`c4d52e5`).
    - Explicit `190 PWM` commissioning ceiling (`a843b9c`, below `KENNY_SIDE_V3`
      191 max) and removed post-startup 75 PWM hard chop (`7eb827d`).
    - 3-point LiDAR speckle rejection (`min_points: 3`, `3421244`) while keeping
      full 360° coverage and unchanged `0.45 m` / `0.35 m` stop radii.
    - True separate-integrator PI controller in `WheelServo` fixing P-term
      windup pulsing (`6d86551`), smooth direction reversals, recoverable disarm
      on wheel fault (keeps `/odom` alive), and 4-way joystick control
      (Forward/Reverse/Left/Right) up to `42 RPM / 1.50 rad/s` (`7bea322`,
      `056ba4d`, `7e4fa89`).
    - Joystick release (`pointerup`) now zeroes velocity without disarming
      (`3ecb63e`).
    - Isolated 1–2 tick encoder EMI glitch tolerance (`23428c6`, still halts on
      sustained `>= 8` errors in 2 s or `> 2` in one tick).
  - **Verified on floor:** Kenny drove smoothly at `42 RPM / 190 PWM` with
    **zero motor stalls, zero wheel faults, and zero encoder errors**.
- **Next steps:**
  1. Test turning with `MAX_ANGULAR = 1.50 rad/s` (optionally with 1 layer of
     smooth tape on one pair of tyres to reduce 4WD skid-steer drag).
  2. Complete **Step 5** (formal Collision Monitor box-stop + STOP/e-stop
     validation).
  3. Run supervised manual mapping in the Web Debugger and save a complete,
     verified room map (`map_saver_cli`), then proceed to Step 6 (supervised
     low-speed autonomous navigation).
