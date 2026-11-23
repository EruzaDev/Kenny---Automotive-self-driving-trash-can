import math
from types import SimpleNamespace
import unittest

from scripts.pi5_slam_scan import ANGLE_INCREMENT, ANGLE_MAX, ANGLE_MIN, BEAM_COUNT, normalize_ranges


def scan(size, *, first=-math.pi, increment=None):
    return SimpleNamespace(
        ranges=[float(i + 1) for i in range(size)], intensities=[],
        angle_min=first, angle_increment=increment if increment is not None else math.tau / size,
        range_min=0.1, range_max=1000.0,
    )


class SlamScanTest(unittest.TestCase):
    def test_variable_input_beam_count_gives_fixed_output(self):
        for count in (329, 330, 331):
            ranges, _ = normalize_ranges(scan(count))
            self.assertEqual(len(ranges), BEAM_COUNT)
            self.assertEqual(ranges[0], 1.0)
            self.assertEqual(ranges[180], math.floor(count / 2 + 0.5) + 1.0)
        self.assertEqual(round((ANGLE_MAX - ANGLE_MIN) / ANGLE_INCREMENT) + 1, BEAM_COUNT)

    def test_reversed_input_and_seam(self):
        source = scan(360, first=math.pi, increment=-ANGLE_INCREMENT)
        ranges, _ = normalize_ranges(source)
        self.assertEqual(ranges[0], 1.0)
        self.assertEqual(ranges[1], 360.0)
        self.assertEqual(ranges[-1], 2.0)

    def test_does_not_fill_missing_or_invalid_ranges(self):
        source = scan(180, first=0, increment=ANGLE_INCREMENT)
        source.ranges[0] = math.nan
        source.intensities = [7.0] * 180
        ranges, intensities = normalize_ranges(source)
        self.assertTrue(math.isinf(ranges[90]))  # Unobserved -90 degrees.
        self.assertTrue(math.isinf(ranges[180]))  # Invalid 0-degree measurement.
        self.assertEqual(intensities[180], 0.0)
        self.assertEqual((ranges[181], intensities[181]), (2.0, 7.0))

    def test_rejects_invalid_angular_metadata(self):
        for increment in (0.0, math.nan, 1.0):
            with self.subTest(increment=increment), self.assertRaises(ValueError):
                normalize_ranges(scan(330, increment=increment))
