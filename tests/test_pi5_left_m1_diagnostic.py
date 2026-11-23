import unittest

from scripts.pi5_left_m1_diagnostic import PWM, encoder_sample, observe
from scripts.pi5_wheel_odom import Status


def status(ms, count=0, pwm=0, errors=0):
    return (Status(ms, 1, 1, count, 0, errors, 0, pwm, 0),
            Status(ms, 1, 1, 0, 0, 0, 0, 0, 0))


class SimulatedPair:
    def __init__(self, *, ticks=1, mismatch=False):
        self.t = 0.
        self.count, self.commands = 0, []
        self.ticks, self.mismatch = ticks, mismatch

    def sleep(self, delay):
        self.t += delay

    def write(self, duty):
        self.commands.append(duty)
        if duty == PWM:
            self.count -= self.ticks
        return status(round(self.t * 1000), self.count, 0 if self.mismatch else duty[0])


class LeftM1DiagnosticTests(unittest.TestCase):
    def test_rpm_uses_firmware_interval_and_1320_counts(self):
        delta, rpm = encoder_sample(status(1600, -66), status(1500))
        self.assertEqual(delta, (-66, 0, 0, 0))
        self.assertEqual(rpm, (30, 0, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "encoder error"):
            encoder_sample(status(1600, -66, errors=1), status(1500))

    def test_only_left_m1_and_no_more_than_75_pwm(self):
        zero = (0, 0, 0, 0)
        for ticks, expected in ((0, False), (1, False), (2, True)):
            pair, trace = SimulatedPair(ticks=ticks), []
            self.assertEqual(observe(pair, trace, lambda: pair.t, pair.sleep), expected)
            self.assertEqual(pair.commands, [zero] + [PWM] * 7 + [zero])
            self.assertEqual(trace[-1]["commanded_pwm"], zero)

    def test_pwm_mismatch_is_captured_and_aborts(self):
        pair, trace = SimulatedPair(mismatch=True), []
        with self.assertRaisesRegex(RuntimeError, "PWM mismatch"):
            observe(pair, trace, lambda: pair.t, pair.sleep)
        self.assertEqual(trace[-1]["commanded_pwm"], PWM)
        self.assertEqual(trace[-1]["reported_pwm"], (0,) * 4)
