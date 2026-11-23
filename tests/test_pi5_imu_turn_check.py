import unittest

from scripts.pi5_imu_turn_check import integrate


class TurnCheckTests(unittest.TestCase):
    def test_trapezoidal_gyro_angle(self):
        self.assertAlmostEqual(integrate([(0, (0, 0, -1)), (1/20, (0, 0, -1))])[2],
                               -180 / (20 * 3.141592653589793))

    def test_rejects_timing_gaps(self):
        with self.assertRaises(ValueError):
            integrate([(0, (0, 0, 1)), (.2, (0, 0, 1))])


if __name__ == "__main__":
    unittest.main()
