import unittest

from scripts.pi5_equal_turn_bench import CPR, TOLERANCE, motor_counts, speed_targets, validate_final
from scripts.pi5_wheel_odom import Status


class EqualTurnBenchTests(unittest.TestCase):
    def test_motor_order_uses_verified_encoder_signs_and_swap(self):
        left = Status(100, 0, 0, -10, -20, 0, 0, 0, 0)
        right = Status(100, 0, 0, 40, 30, 0, 0, 0, 0)
        self.assertEqual(motor_counts((left, right)), (10, 20, 30, 40))

    def test_stagger_leading_wheel_reduction_and_no_restart_after_release(self):
        released = [False] * 4
        self.assertEqual(speed_targets((0, 0, 0, 0), .1, released), (12, 0, 0, 0))
        targets = speed_targets((300, 180, 180, 180), 1., released)
        self.assertLess(targets[0], targets[1])
        self.assertEqual(speed_targets((CPR, 500, 500, 500), 2., released)[0], 0)
        self.assertEqual(speed_targets((CPR - 100, 500, 500, 500), 3., released)[0], 0)

    def test_requires_one_turn_per_wheel_and_counts_close_to_each_other(self):
        self.assertTrue(validate_final((CPR, CPR - 12, CPR + 12, CPR)))
        self.assertFalse(validate_final((0, 0, 0, 0)))
        self.assertFalse(validate_final((CPR - TOLERANCE, CPR + TOLERANCE, CPR, CPR)))
