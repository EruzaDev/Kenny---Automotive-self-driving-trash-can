import unittest

import numpy as np

from scripts.pi5_map_plan_check import MapCheck
from scripts.pi5_room_coverage import plan


class TestRoomCoverage(unittest.TestCase):
    def test_waypoints_stay_in_start_component_and_avoid_unknown(self):
        pixels = np.full((42, 62), 205, dtype=np.uint8)  # unknown, not free
        pixels[3:39, 3:29] = 254
        pixels[3:39, 33:59] = 254  # separated known-free patch
        pixels[16:25, 11:18] = 0   # obstacle inside the reachable room
        grid = MapCheck(pixels, .05, (0., 0.), .196, 0, .12)
        start = (.35, .35)
        points, count = plan(grid, start, clearance=.12, lane_spacing=.20)
        self.assertGreater(len(points), 4)
        self.assertGreater(count, 100)
        for point in points:
            self.assertLess(point[0], 1.45)
            self.assertGreaterEqual(grid.conservative_clearance(point), .12)

    def test_start_in_unknown_or_obstacle_is_rejected(self):
        pixels = np.full((20, 20), 205, dtype=np.uint8)
        grid = MapCheck(pixels, .05, (0., 0.), .196, 0, .12)
        with self.assertRaisesRegex(ValueError, "start"):
            plan(grid, (.5, .5), clearance=.12, lane_spacing=.20)

    def test_bad_lane_spacing_is_rejected(self):
        grid = MapCheck(np.full((20, 20), 254, dtype=np.uint8), .05, (0., 0.), .196, 0, .12)
        with self.assertRaises(ValueError):
            plan(grid, (.5, .5), clearance=.12, lane_spacing=0.)


if __name__ == "__main__":
    unittest.main()
