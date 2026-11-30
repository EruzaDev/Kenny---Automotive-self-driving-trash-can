import unittest
from unittest.mock import patch

from scripts.pi5_drive_dry_run import DryRunGate
from scripts.pi5_nav2_drive import Pair, WheelServo, prepare_nav2_enable, startup_cap, sync_wheel_targets, valid_manual_pwm


class Board:
    def __init__(self):
        self.port = "test USB controller"
        self.commands = []
        self.seq = self.armed = 0
        self.reply = b""
        self.bad_ack = False

    def write(self, data):
        self.commands.append(data)
        fields = data.split()
        if fields[0] == b"STOP":
            self.armed = 0
        elif fields[0] == b"SIDE":
            self.reply = b"OK SIDE " + fields[1]
        elif fields[0] == b"ARM":
            self.armed = 1
        elif fields[0] == b"P":
            self.seq = int(fields[1]) - int(self.bad_ack)
        elif fields[0] == b"STATUS":
            self.reply = f"S 100 {self.armed} {self.seq} 0 0 0 0 0 0".encode()

    def read_until(self, size):
        return self.reply + b"\n"


class TestDrive(unittest.TestCase):
    def test_startup_cap_defaults_only_in_explicit_drive_mode(self):
        self.assertEqual(startup_cap(True), 140)
        self.assertEqual(startup_cap(False), 75)
        self.assertEqual(startup_cap(True, 75), 75)
        self.assertEqual(startup_cap(True, 190), 190)
        with self.assertRaises(ValueError):
            startup_cap(False, 140)
        with self.assertRaises(ValueError):
            startup_cap(False, 190)

    def test_idle_nav2_enable_requires_unique_collision_monitor(self):
        from types import SimpleNamespace
        publisher = SimpleNamespace(node_name="collision_monitor",
                                    topic_type="geometry_msgs/msg/TwistStamped")
        gate = DryRunGate()
        gate.mark("scan", 1.)
        gate.mark("odometry", 1.)
        prepare_nav2_enable(gate, [publisher], 1.)
        self.assertEqual(gate.set_enabled(True, 1.), (True, "dry-run enabled; no motor connection"))
        self.assertEqual(gate.tick(1.).mode, "IDLE")
        gate.set_enabled(False, 1.)
        gate.command((.08, 0, 0, 0, 0, 0), 1.1)
        prepare_nav2_enable(gate, [publisher], 1.1)
        self.assertFalse(gate.set_enabled(True, 1.1)[0])
        with self.assertRaises(RuntimeError):
            prepare_nav2_enable(gate, [publisher, publisher], 1.1)

    def test_pair_rejects_split_ack_and_stops_both(self):
        links = [Board(), Board()]
        pair = Pair(links)
        pair.arm()
        self.assertTrue(all(b"P 1 0 0\n" in link.commands for link in links))
        pair.write((3, 4, 5, 6))
        self.assertIn(b"P 2 3 4\n", links[0].commands)
        self.assertIn(b"P 2 5 6\n", links[1].commands)
        links[1].bad_ack = True
        with self.assertRaisesRegex(RuntimeError, "right controller"):
            pair.write((6, 6, 6, 6))
        self.assertTrue(all(link.commands[-1] == b"STOP\n" for link in links))
        self.assertFalse(pair.armed)

    def test_stale_serial_cadence_stops_without_sending_nonzero(self):
        links = [Board(), Board()]
        pair = Pair(links)
        pair.arm()
        with patch("scripts.pi5_nav2_drive.time.monotonic", return_value=pair.last_send + .16):
            with self.assertRaisesRegex(RuntimeError, "cadence"):
                pair.write((6, 6, 6, 6))
        self.assertTrue(all(b"P 2 6 6\n" not in link.commands and link.commands[-1] == b"STOP\n"
                            for link in links))
        self.assertFalse(pair.armed)

    def test_missing_zero_ack_never_leaves_pair_armed(self):
        links = [Board(), Board()]
        links[1].bad_ack = True
        pair = Pair(links)
        with self.assertRaisesRegex(RuntimeError, "right controller"):
            pair.arm()
        self.assertFalse(pair.armed)
        self.assertTrue(all(link.commands[-1] == b"STOP\n" for link in links))

    def test_servo_faults_at_stall_or_wrong_sign(self):
        servo = WheelServo()
        for i in range(40):
            self.assertLessEqual(servo.update(18, 0, .05, i*.05), 75)
        with self.assertRaises(RuntimeError):
            servo.update(18, 0, .05, 3.1)
        wrong = WheelServo()
        for i in range(15):
            wrong.update(18, 0, .05, i*.05)
        with self.assertRaises(RuntimeError):
            wrong.update(18, -18, .05, .80)
        # Reversing target while still coasting forward must cut to 0, not crash.
        rev = WheelServo(pwm_cap=140)
        rev.update(15, 0, .05, 0)
        self.assertEqual(rev.update(-10, 19, .05, .05), 0)
        self.assertEqual(rev.update(-10, 10, .05, .10), 0)

    def test_bench_cap_only_applies_to_one_forward_wheel(self):
        for request, allowed in [((140,0,0,0), True), ((140,1,0,0), False),
                                 ((141,0,0,0), False), ((-140,0,0,0), False)]:
            pair = Pair([Board(), Board()], bench_wheel=0)
            pair.arm()
            if allowed:
                pair.write(request)
            else:
                with self.assertRaises(RuntimeError):
                    pair.write(request)
                self.assertFalse(pair.armed)

    def test_140_commissioning_cap_is_explicit_and_not_open_loop_after_motion(self):
        pair = Pair([Board(), Board()], drive_cap=140)
        pair.arm()
        pair.write((140, 0, 0, 0))
        default_pair = Pair([Board(), Board()])
        default_pair.arm()
        with self.assertRaises(RuntimeError):
            default_pair.write((140, 0, 0, 0))
        servo = WheelServo(pwm_cap=140)
        duties = [servo.update(12, 0, .05, i * .05) for i in range(5)]
        self.assertGreater(duties[-1], 75)
        self.assertLessEqual(duties[-1], 140)
        # Once started, closed-loop control regulates speed within pwm_cap
        # and cuts PWM cleanly on large overshoot; hard runaway still faults.
        for i in range(3):
            peak = servo.update(12, 4, .05, .25 + i * .05)
        running = servo.update(12, 16, .05, .40)
        self.assertLess(running, peak)
        backed_off = servo.update(12, 40, .05, .45)
        self.assertLess(backed_off, running)
        with self.assertRaises(RuntimeError):
            servo.update(12, 230, .05, .50)

    def test_single_startup_twitch_does_not_extend_stall_deadline(self):
        servo = WheelServo(pwm_cap=140)
        for i in range(40):
            duty = servo.update(12, 4 if i in (2, 12) else 0, .05, i * .05)
            self.assertLessEqual(duty, 140)
            self.assertFalse(servo.started)
        with self.assertRaisesRegex(RuntimeError, "stalled"):
            servo.update(12, 0, .05, 3.1)

    def test_manual_pwm_ceiling_applies_to_startup_and_serial_output(self):
        self.assertEqual(valid_manual_pwm(100), 100)
        self.assertEqual(valid_manual_pwm(190), 190)
        self.assertEqual(valid_manual_pwm(255), 255)
        for value in (74, 256, True, 100.5):
            with self.assertRaises(ValueError):
                valid_manual_pwm(value)
        with self.assertRaises(ValueError):
            valid_manual_pwm(100, ceiling=75)
        servo = WheelServo(pwm_cap=100)
        self.assertEqual([servo.update(12, 0, .05, i * .05) for i in range(3)], [90, 100, 100])
        # In-place turn gets 210 PWM breakaway floor; default running caps at 150 PWM.
        turn_servo = WheelServo(pwm_cap=255)
        self.assertEqual(turn_servo.update(40, 0, .05, 0.0, pwm_cap=255, breakaway_pwm=210), 210)
        run_servo = WheelServo(pwm_cap=255)
        self.assertEqual(run_servo.update(40, 0, .05, 0.0, pwm_cap=150), 90)
        for i in range(1, 5):
            duty = run_servo.update(40, 0, .05, i * .05, pwm_cap=150)
        self.assertEqual(duty, 150)
        pair = Pair([Board(), Board()], drive_cap=140)
        pair.drive_cap = valid_manual_pwm(100, pair.drive_cap)
        pair.arm()
        pair.write((100, 0, 0, 0))
        with self.assertRaises(RuntimeError):
            pair.write((101, 0, 0, 0))
        self.assertFalse(pair.armed)

    def test_large_overshoot_backs_off_pwm_smoothly_and_runaway_stops(self):
        servo = WheelServo(pwm_cap=140)
        duty = servo.update(10, 0, .05, 0)
        reduced = servo.update(10, 40, .05, .05)
        self.assertLess(reduced, duty)
        with self.assertRaisesRegex(RuntimeError, "envelope"):
            servo.update(10, 230, .05, .10)

    def test_sync_wheel_targets_matches_faster_side_to_slower_side_on_turns(self):
        # During breakaway (< 5 RPM on any wheel), never throttle either side.
        breakaway = sync_wheel_targets((-70.0, -70.0, 70.0, 70.0), (-28.0, -28.0, 0.0, 20.0))
        self.assertEqual(breakaway, (-70.0, -70.0, 70.0, 70.0))
        # Once all 4 wheels are moving: left side at 49 RPM (70%), right side at 65 RPM (93%).
        synced = sync_wheel_targets((-70.0, -70.0, 70.0, 70.0), (-49.0, -49.0, 65.0, 65.0))
        self.assertEqual(synced[0], -70.0)
        self.assertEqual(synced[1], -70.0)
        self.assertAlmostEqual(synced[2], 52.5, places=1)
        self.assertAlmostEqual(synced[3], 52.5, places=1)

    def test_mpu_yaw_rate_prevents_wheel_skid_heading_hallucination(self):
        from scripts.test_wheel_odometer import DifferentialDriveOdometry
        odom = DifferentialDriveOdometry(wheel_radius_m=0.04, track_width_m=0.235, counts_per_rev=1320)
        odom.update_from_ticks(0, 0, timestamp_s=1.0, yaw_rate_rps=0.0)
        # Wheels counter-rotate aggressively (skidding in place), but MPU gyro reports 0 rad/s.
        pose = odom.update_from_ticks(-660, 660, timestamp_s=1.5, yaw_rate_rps=0.0)
        self.assertAlmostEqual(pose.theta_rad, 0.0, places=5)
        self.assertAlmostEqual(pose.angular_rps, 0.0, places=5)
        # When MPU confirms real rotation (1.0 rad/s for 0.5 s), heading advances by 0.5 rad.
        pose = odom.update_from_ticks(-900, 900, timestamp_s=2.0, yaw_rate_rps=1.0)
        self.assertAlmostEqual(pose.theta_rad, 0.5, places=4)
        self.assertAlmostEqual(pose.angular_rps, 1.0, places=4)
        # Stationary gyro deadband (< 1 deg/s when wheels are completely stopped).
        pose = odom.update_from_ticks(-900, 900, timestamp_s=2.5, yaw_rate_rps=0.005)
        self.assertAlmostEqual(pose.theta_rad, 0.5, places=4)
        # Stale/missing MPU (yaw_rate_rps=None) falls back to wheel-encoder differential.
        pose = odom.update_from_ticks(-1100, 1100, timestamp_s=3.0, yaw_rate_rps=None)
        self.assertGreater(pose.theta_rad, 0.5)
