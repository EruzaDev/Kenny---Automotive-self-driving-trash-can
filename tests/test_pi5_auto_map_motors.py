import unittest

from scripts.pi5_auto_map_motors import identify_motion, validate_status
from scripts.pi5_wheel_odom import Status


def statuses(counts=(0, 0, 0, 0), *, uptime=100, pwm=(0, 0, 0, 0), armed=1):
    return (
        Status(uptime, armed, 1, counts[0], counts[1], 0, 0, pwm[0], pwm[1]),
        Status(uptime, armed, 1, counts[2], counts[3], 0, 0, pwm[2], pwm[3]),
    )


class TestMotorMapper(unittest.TestCase):
    def test_motor_can_be_mapped_to_swapped_channel_with_sign(self):
        start = statuses()
        result, delta = identify_motion(start, statuses((0, -16, 0, 0)), 0)
        self.assertEqual(result, (1, -1))
        self.assertEqual(delta, (0, -16, 0, 0))

    def test_noisy_or_multiple_channels_fail_closed(self):
        start = statuses()
        for counts in ((0, 12, 0, 5), (10, 12, 0, 0), (0, 0, 16, 0)):
            with self.assertRaises(RuntimeError):
                identify_motion(start, statuses(counts), 0)

    def test_swapped_channel_can_accumulate_ticks_before_mapping(self):
        start = statuses()
        self.assertIsNone(identify_motion(start, statuses((0, 0, 0, 5)), 2)[0])
        self.assertEqual(identify_motion(start, statuses((0, 0, 0, 9)), 2)[0], (3, 1))
        with self.assertRaises(RuntimeError):
            identify_motion(start, statuses((0, 0, 4, 9)), 2)

    def test_status_checks_pwm_speed_and_board_reset(self):
        start = statuses()
        valid = statuses((-40, 0, 0, 0), uptime=150, pwm=(140, 0, 0, 0))
        validate_status(valid, start, 140, 0)
        with self.assertRaises(RuntimeError):
            validate_status(statuses((-120, 0, 0, 0), uptime=150, pwm=(140, 0, 0, 0)),
                            start, 140, 0)
        with self.assertRaises(RuntimeError):
            validate_status(statuses(uptime=99, pwm=(140, 0, 0, 0)), start, 140, 0)
        with self.assertRaises(RuntimeError):
            validate_status(statuses(uptime=150, pwm=(140, 1, 0, 0)), start, 140, 0)


if __name__ == "__main__":
    unittest.main()
