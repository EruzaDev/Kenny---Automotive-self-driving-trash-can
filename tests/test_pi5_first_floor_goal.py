import math
from contextlib import redirect_stderr
from io import StringIO
from types import SimpleNamespace
import unittest

from scripts.pi5_first_floor_goal import bridge_command, check_goal, checked_grid, parse_args


def map_message(width, height, data):
    return SimpleNamespace(
        info=SimpleNamespace(
            width=width, height=height, resolution=.05,
            origin=SimpleNamespace(position=SimpleNamespace(x=0., y=0.),
                                   orientation=SimpleNamespace(z=0., w=1.))),
        data=data,
    )


class TestFirstFloorGoal(unittest.TestCase):
    def test_default_is_monitor_and_floor_does_not_raise_pwm_limit(self):
        args = parse_args([])
        self.assertFalse(args.confirm_floor)
        self.assertNotIn("--drive", bridge_command(args.confirm_floor))
        floor = parse_args(["--confirm-floor", "--footprint-radius", ".35", "--stop-radius", ".5"])
        self.assertIn("--drive", bridge_command(floor.confirm_floor))
        self.assertNotIn("--startup-pwm", bridge_command(floor.confirm_floor))

    def test_floor_requires_measured_clearance_arguments(self):
        for args in (["--confirm-floor"], ["--confirm-floor", "--preflight"],
                     ["--confirm-floor", "--footprint-radius", ".35", "--stop-radius", ".44"]):
            with self.subTest(args=args), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                parse_args(args)

    def test_unknown_blocks_goal_and_conservative_path(self):
        grid = checked_grid(map_message(60, 40, [0] * (60 * 40)))
        self.assertAlmostEqual(check_goal(grid, (1., 1.), 0.)[0], 1.23)
        blocked = [0] * (60 * 40)
        blocked[20 * 60 + 29] = -1
        grid = checked_grid(map_message(60, 40, blocked))
        with self.assertRaisesRegex(ValueError, "route|goal"):
            check_goal(grid, (1., 1.), 0.)

    def test_bad_map_rejected(self):
        with self.assertRaises(RuntimeError):
            checked_grid(map_message(60, 40, [0]))


if __name__ == "__main__":
    unittest.main()
