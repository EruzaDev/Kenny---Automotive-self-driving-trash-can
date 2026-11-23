import unittest

import numpy as np

from scripts.pi5_map_plan_check import MapCheck


class SavedMapCheckTest(unittest.TestCase):
    def test_occupied_and_unknown_are_not_traversable(self):
        for cell in (0, 205):
            with self.subTest(cell=cell):
                pixels = np.full((20, 20), 254, dtype=np.uint8)
                pixels[:, 10] = cell
                check = MapCheck(pixels, 0.1, (0, 0), 0.196, 0, 0.15)
                check.endpoint((0.5, 1.0), "start")
                check.endpoint((1.5, 1.0), "goal")
                with self.assertRaisesRegex(ValueError, "approaches unknown or occupied"):
                    check.path([(0.5, 1.0), (1.5, 1.0)])

    def test_edges_need_clearance_and_free_path_is_measured(self):
        pixels = np.full((20, 20), 254, dtype=np.uint8)
        check = MapCheck(pixels, 0.1, (-1, -1), 0.196, 0, 0.20)
        with self.assertRaisesRegex(ValueError, "clearance"):
            check.endpoint((-0.95, 0.0), "start")
        length, clearance = check.path([(-0.4, 0.1), (0.4, 0.1)])
        self.assertAlmostEqual(length, 0.8)
        self.assertGreater(clearance, 0.2)
