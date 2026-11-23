import math
import unittest

import numpy as np

from scripts.pi5_lidar_reference import MatchError, Tracker, laser_cloud, register


ANGLE_STEP = math.tau / 360
ROOM = [((-3, -2), (4, -2)), ((4, -2), (4, 3)), ((4, 3), (-3, 3)),
        ((-3, 3), (-3, -2)), ((1, 1), (1, 2)), ((1, 2), (2, 2)), ((2, 2), (2, 1))]


def scan(pose, walls=ROOM):
    x, y, yaw = pose
    angles = -math.pi + ANGLE_STEP * np.arange(360) + yaw
    direction = np.column_stack((np.cos(angles), np.sin(angles)))
    ranges = np.full(360, math.inf)
    for a, b in walls:
        dx, dy = np.subtract(b, a)
        ax, ay = np.subtract(a, (x, y))
        cross = direction[:, 0] * dy - direction[:, 1] * dx
        with np.errstate(divide="ignore", invalid="ignore"):
            distance = (ax * dy - ay * dx) / cross
            along = (ax * direction[:, 1] - ay * direction[:, 0]) / cross
        valid = (distance > 0) & (along >= 0) & (along <= 1)
        ranges = np.minimum(ranges, np.where(valid, distance, math.inf))
    return laser_cloud(ranges, -math.pi, ANGLE_STEP, 0.1, 8.0)


class LidarReferenceTest(unittest.TestCase):
    def test_recovers_motion_and_sign(self):
        pose = (0.06, -0.03, math.radians(-4))
        np.testing.assert_allclose(register(scan((0, 0, 0)), scan(pose)), pose, atol=0.008)

    def test_tracks_a_full_clockwise_turn_without_wheel_input(self):
        tracker = Tracker()
        for angle in range(0, -91, -2):
            result = tracker.update(scan((0, 0, math.radians(angle))))
        np.testing.assert_allclose(result, (0, 0, -math.pi / 2), atol=0.025)

    def test_rejects_parallel_walls(self):
        cloud = scan((0, 0, 0), [((-12, -1), (12, -1)), ((12, 1), (-12, 1))])
        with self.assertRaisesRegex(MatchError, "constrain"):
            register(cloud, cloud)
