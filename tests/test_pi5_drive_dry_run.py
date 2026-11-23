import math
import unittest

from scripts.pi5_drive_dry_run import DryRunGate


def twist(x=0, z=0):
    return (x, 0, 0, 0, 0, z)


class DryRunGateTest(unittest.TestCase):
    def setUp(self):
        self.gate = DryRunGate()

    def sample(self, at, command=twist()):
        self.gate.command(command, at)
        self.gate.mark("scan", at)
        self.gate.mark("odometry", at)

    def enable(self):
        self.sample(10)
        self.assertTrue(self.gate.set_enabled(True, 10)[0])

    def assert_stopped(self, at, expected):
        out = self.gate.tick(at)
        self.assertEqual(out.mode, expected)
        self.assertEqual((out.linear, out.angular, out.left_rpm, out.right_rpm), (0, 0, 0, 0))

    def test_requires_fresh_zero_and_explicit_enable(self):
        self.assert_stopped(10, "DISABLED")
        self.assertFalse(self.gate.set_enabled(True, 10)[0])
        self.sample(10, twist(0.01))
        self.assertFalse(self.gate.set_enabled(True, 10)[0])
        self.enable()

    def test_clamps_both_channels_without_changing_curvature(self):
        self.enable()
        self.gate.command(twist(0.4, 0.7), 10.01)
        out = self.gate.tick(10.02)
        self.assertAlmostEqual(out.linear, 0.10)
        self.assertAlmostEqual(out.angular, 0.175)
        self.assertGreater(out.right_rpm, out.left_rpm)

    def test_missing_command_latches_and_fresh_spam_does_not_reenable(self):
        self.enable()
        self.gate.command(twist(0.05), 10.005)
        self.sample(10.21, twist(0.05))  # Late arrival before the next watchdog tick.
        self.assert_stopped(10.21, "FAULT")
        self.sample(10.22)
        self.assert_stopped(10.22, "FAULT")
        self.assertTrue(self.gate.set_enabled(True, 10.22)[0])
        self.assert_stopped(10.22, "IDLE")

    def test_clean_stop_can_idle_and_accept_next_goal_without_reenable(self):
        self.enable()
        self.gate.command(twist(0.05), 10.01)
        self.gate.command(twist(), 10.10)
        for at in (10.30, 10.55, 10.80):
            self.gate.mark("scan", at)
            self.gate.mark("odometry", at)
            self.assert_stopped(at, "IDLE")
        self.gate.command(twist(0.04), 10.81)
        self.assertEqual(self.gate.tick(10.81).mode, "ACTIVE")

    def test_sensor_expiration_and_explicit_disable_zero_both_wheels(self):
        for source in ("scan", "odometry"):
            with self.subTest(source=source):
                self.gate = DryRunGate()
                self.enable()
                other = "odometry" if source == "scan" else "scan"
                for at in (10.15, 10.30):
                    self.gate.command(twist(0.05), at)
                    self.gate.mark(other, at)
                self.assert_stopped(10.36, "FAULT")
                self.assertIn(source, self.gate.tick(10.36).reason)
                self.gate.set_enabled(False, 10.36)
                self.assert_stopped(10.36, "DISABLED")

    def test_invalid_inputs_latch(self):
        for command in (twist(math.nan), twist(-0.01), (0, 1, 0, 0, 0, 0)):
            with self.subTest(command=command):
                self.gate = DryRunGate()
                self.enable()
                self.gate.command(command, 10.01)
                self.assert_stopped(10.01, "FAULT")
