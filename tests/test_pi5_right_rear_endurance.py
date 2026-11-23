import unittest
from dataclasses import replace

from scripts.pi5_right_rear_endurance import check_between
from scripts.pi5_wheel_odom import Status


class RightRearPulseTests(unittest.TestCase):
    def setUp(self):
        self.left = Status(100, 0, 0, 0, 0, 0, 0, 0, 0)
        self.right = Status(100, 0, 0, 0, 0, 0, 0, 0, 0)
        self.result = {"motor": "right_m2", "encoder": "right_c0",
                       "encoder_sign_for_positive_pwm": 1}

    def test_accepts_only_right_rear_ticks(self):
        after = replace(self.right, uptime=300, c0=80)
        check_between((self.left, self.right),
                      (replace(self.left, uptime=300), after), self.result)

    def test_rejects_new_encoder_errors(self):
        with self.assertRaisesRegex(RuntimeError, "encoder error"):
            check_between((self.left, self.right),
                          (replace(self.left, uptime=300),
                           replace(self.right, uptime=300, c0=80, errors0=1)), self.result)

    def test_rejects_unselected_motion(self):
        with self.assertRaisesRegex(RuntimeError, "unselected"):
            check_between((self.left, self.right),
                          (replace(self.left, uptime=300),
                           replace(self.right, uptime=300, c0=80, c1=12)), self.result)

    def test_rejects_wrong_motor_mapping(self):
        with self.assertRaisesRegex(RuntimeError, "map"):
            check_between((self.left, self.right),
                          (replace(self.left, uptime=300),
                           replace(self.right, uptime=300, c0=80)),
                          {**self.result, "encoder": "right_c1"})
