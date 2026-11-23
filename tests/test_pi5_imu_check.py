import unittest

from scripts.pi5_imu_check import summarize


class ImuCheckTests(unittest.TestCase):
    def test_stationary_bias_from_mpu_range_registers(self):
        samples = [(100, -50, 16360, 0, -524, 0, -131)] * 20
        result = summarize(samples, 0, 0)
        self.assertTrue(result["stationary_check_passed"])
        self.assertEqual(result["gyro_bias_dps_provisional"], [-4.0, 0.0, -1.0])
        self.assertAlmostEqual(result["gravity_g_provisional"], 1, places=2)

    def test_motion_is_not_stationary_calibration(self):
        samples = [(0, 0, 16384, 0, i * 100, 0, 0) for i in range(20)]
        self.assertFalse(summarize(samples, 0, 0)["stationary_check_passed"])

    def test_rejects_invalid_range_bits_and_empty_samples(self):
        with self.assertRaises(ValueError):
            summarize([], 0, 0)
        with self.assertRaises(ValueError):
            summarize([(0,)*7], 0x80, 0)


if __name__ == "__main__":
    unittest.main()
