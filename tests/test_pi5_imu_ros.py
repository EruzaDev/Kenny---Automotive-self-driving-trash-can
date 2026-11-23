import math
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

from scripts.pi5_imu_ros import convert, load_calibration, validated_yaw_turns


class ImuRosTests(unittest.TestCase):
    def test_yaw_candidate_requires_both_measured_turns(self):
        with TemporaryDirectory() as temp:
            paths = [Path(temp) / f"{side}.json" for side in ("cw", "ccw")]
            for path, physical, actual in zip(paths, (-90, 90), (-87.72, 91.79)):
                path.write_text(json.dumps({
                    "physical_turn_degrees": physical,
                    "imu_integrated_xyz_degrees": [.8, -.5, actual],
                    "samples": 300, "duration_seconds": 6,
                }))
            validated_yaw_turns(paths)
            with self.assertRaises(ValueError):
                validated_yaw_turns(paths[:1])
            data = json.loads(paths[1].read_text())
            data["imu_integrated_xyz_degrees"][2] = 65
            paths[1].write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                validated_yaw_turns(paths)

    def test_converts_and_subtracts_bias(self):
        acc, gyro = convert((0, 0, 16384, 0, -524, 0, 131), 0, 0, [-4, 0, 0])
        self.assertAlmostEqual(acc[2], 9.80665)
        self.assertAlmostEqual(gyro[0], 0)
        self.assertAlmostEqual(gyro[2], math.radians(1))

    def test_refuses_identity_mismatch_before_publish(self):
        with self.assertRaises(FileNotFoundError):
            load_calibration(Path("/nonexistent/imu-calibration.json"), Mock(), 0x74)

    def test_accepts_calibrated_standard_and_observed_ids_only(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / "imu.json"
            reader = Mock()
            for identity in (0x68, 0x74):
                path.write_text(json.dumps({
                    "who_am_i": identity, "stationary_check_passed": True,
                    "address": "0x68", "gyro_config": 0, "accel_config": 0,
                    "gyro_bias_dps_provisional": [0., 0., 0.],
                }))
                reader.read.side_effect = lambda register, count, identity=identity: {
                    0x75: bytes([identity]), 0x1b: b"\0", 0x1c: b"\0"}[register]
                self.assertEqual(load_calibration(path, reader)[0]["who_am_i"], identity)
                with self.assertRaises(ValueError):
                    load_calibration(path, reader, 0x68 if identity == 0x74 else 0x74)
            reader.read.side_effect = lambda register, count: {
                0x75: b"\x73", 0x1b: b"\0", 0x1c: b"\0"}[register]
            with self.assertRaises(ValueError):
                load_calibration(path, reader)


if __name__ == "__main__":
    unittest.main()
