import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from kenny_rl.config import RobotConfig
from kenny_rl.shadow import (
    DEPTH_BINS,
    FEATURES,
    FLOOR_BINS,
    FRAME_SIZE,
    LIDAR_BINS,
    SCHEMA_VERSION,
    SLICES,
    NumpyPolicy,
    ObservationBuilder,
    depth_columns,
    lidar_bins,
    route_lookahead,
)
from scripts.pi5_rl_shadow import (
    OUTPUT_CMD,
    OUTPUT_STATUS,
    depth_metres,
    load_model_settings,
    yaw_of,
)

REPO = Path(__file__).resolve().parents[1]
MODEL = REPO / "releases/dynamic-v3-seed2/model/best.zip"


class TestShadowAdapter(unittest.TestCase):
    def test_schema_matches_env_source_and_release_contract(self):
        # Parse env.py statically so this test runs even without gymnasium.
        tree = ast.parse((REPO / "kenny_rl/env.py").read_text())
        env_values = {}
        for node in tree.body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
                name = node.targets[0].id
                if name in ("FEATURES", "SCHEMA_VERSION"):
                    env_values[name] = ast.literal_eval(node.value)
        self.assertEqual(FEATURES, env_values["FEATURES"])
        self.assertEqual(SCHEMA_VERSION, env_values["SCHEMA_VERSION"])
        self.assertEqual(FRAME_SIZE, 269)

        contract = json.loads(MODEL.with_name("contract.json").read_text())
        self.assertEqual(contract["version"], SCHEMA_VERSION)
        self.assertEqual(contract["frame_size"], FRAME_SIZE)
        self.assertEqual([list(f) for f in FEATURES], [list(f) for f in contract["features"]])

    def test_lidar_bins_validity_placeholder_and_yaw(self):
        r = RobotConfig()
        n = 360
        inc = 2 * math.pi / n
        ranges = np.full(n, math.inf)
        angles = -math.pi + np.arange(n) * inc
        # Obstacle at 0 rad (ahead), distance 1.2 m; invalid reading at -pi/2
        ranges[np.abs(angles) < 0.05] = 1.2
        ranges[np.abs(angles + math.pi / 2) < 0.08] = 0.0  # invalid

        out, valid = lidar_bins(ranges, -math.pi, inc, 0.1, 8.0, r)
        self.assertEqual(out.shape, (LIDAR_BINS,))
        self.assertEqual(valid.shape, (LIDAR_BINS,))
        # Bin 36 is centred at 0 rad
        self.assertAlmostEqual(out[36], 1.2, places=5)
        self.assertTrue(valid[36])
        # Bin 18 is centred at -pi/2 (invalid readings -> max range placeholder, valid=False)
        self.assertAlmostEqual(out[18], r.lidar_range, places=5)
        self.assertFalse(valid[18])
        # Bin 0 is -pi (+inf -> valid free at lidar_range)
        self.assertAlmostEqual(out[0], r.lidar_range, places=5)
        self.assertTrue(valid[0])

        # Rotating by +pi/2 moves the 0 rad obstacle to +pi/2 (bin 54)
        out_rot, valid_rot = lidar_bins(ranges, -math.pi, inc, 0.1, 8.0, r, yaw_offset=math.pi / 2)
        self.assertAlmostEqual(out_rot[54], 1.2, places=5)
        self.assertTrue(valid_rot[54])

    def test_depth_columns_floor_wall_drop_and_bad_intrinsics(self):
        r = RobotConfig()
        fx = fy = 570.0
        cx, cy = 320.0, 240.0
        h, w = 480, 640
        v, u = np.mgrid[0:h, 0:w]
        p = math.radians(r.camera_pitch_deg)
        f, left, up = np.ones((h, w)), -(u - cx) / fx, -(v - cy) / fy
        fwd_ray = f * math.cos(p) - up * math.sin(p)
        up_ray = f * math.sin(p) + up * math.cos(p)

        # Synthetic flat floor: no obstacles, no drops
        t_floor = np.where(up_ray < -1e-6, r.camera_height / -up_ray, np.inf)
        d_floor = np.where(np.isfinite(t_floor) & (t_floor < 8.0), t_floor, 0.0)
        dr, dv, fr, fv = depth_columns(d_floor, fx, fy, cx, cy, r)
        self.assertEqual((len(dr), len(dv), len(fr), len(fv)), (DEPTH_BINS, DEPTH_BINS, FLOOR_BINS, FLOOR_BINS))
        self.assertTrue(np.all(dv))
        self.assertTrue(np.all(dr == r.camera_range))
        self.assertTrue(np.all(fv))
        self.assertTrue(np.all(fr == r.camera_range))

        # Add a vertical wall at 1.8 m ahead
        t_wall = 1.8 / fwd_ray
        d_wall = np.where((t_wall > 0) & (t_wall < t_floor), t_wall, d_floor)
        dr_w, dv_w, _, _ = depth_columns(d_wall, fx, fy, cx, cy, r)
        self.assertTrue(np.all(dv_w))
        self.assertAlmostEqual(float(dr_w[18]), 1.8, delta=0.05)

        # Zero depth image -> all columns invalid with max-range placeholder
        dr_z, dv_z, fr_z, fv_z = depth_columns(np.zeros((h, w)), fx, fy, cx, cy, r)
        self.assertFalse(np.any(dv_z))
        self.assertTrue(np.all(dr_z == r.camera_range))
        self.assertFalse(np.any(fv_z))
        self.assertTrue(np.all(fr_z == r.camera_range))

        # Invalid intrinsics rejected
        with self.assertRaises(ValueError):
            depth_columns(d_floor, 0.0, fy, cx, cy, r)

    def test_route_lookahead_and_frame_builder(self):
        route = [(0.0, 0.0), (0.0, 3.0)]
        # Robot at origin facing +y (yaw = pi/2): route goes straight ahead in base_link
        pts, valid = route_lookahead(route, (0.0, 0.0, math.pi / 2))
        self.assertTrue(np.all(valid == 1.0))
        np.testing.assert_allclose(pts[:, 0], [0.5, 1.0, 2.0], atol=1e-6)
        np.testing.assert_allclose(pts[:, 1], [0.0, 0.0, 0.0], atol=1e-6)

        pts_empty, valid_empty = route_lookahead([], (0.0, 0.0, 0.0))
        self.assertTrue(np.all(valid_empty == 0.0))
        self.assertEqual(pts_empty.shape, (3, 2))

        r = RobotConfig()
        b = ObservationBuilder(r, history=4)
        frame = b.frame(
            lidar=(np.full(72, r.lidar_range), np.zeros(72, bool)),
            depth=(np.full(36, r.camera_range), np.zeros(36, bool)),
            floor=(np.full(12, r.camera_range), np.zeros(12, bool)),
            measured_velocity=(0.0, 0.0),
            route_points=pts,
            route_valid=valid,
            goal_local=(2.0, 0.0),
            executed=(-1.0, 0.0),
            uncertainty=0.5,
            marker_age_s=30.0,
            lidar_age_s=0.1,
        )
        self.assertEqual(frame.shape, (FRAME_SIZE,))
        self.assertEqual(frame.dtype, np.float32)
        # Downward sensors must always be reported invalid until fitted
        self.assertTrue(np.all(frame[SLICES["downward_valid"]] == 0.0))
        obs = b.push(frame)
        self.assertEqual(obs.shape, (FRAME_SIZE * 4,))
        self.assertEqual(b.to_velocity((-1.0, 0.0)), (0.0, 0.0))
        v_max, w_max = b.to_velocity((1.0, 1.0))
        self.assertAlmostEqual(v_max, r.max_speed)
        self.assertAlmostEqual(w_max, r.max_turn_rate)

    def test_numpy_policy_loads_release_model_and_predicts_bounded_actions(self):
        policy = NumpyPolicy.load(MODEL)
        obs = np.zeros(FRAME_SIZE * 4, dtype=np.float32)
        action = policy.predict(obs)
        self.assertEqual(action.shape, (2,))
        self.assertTrue(np.all(np.isfinite(action)))
        self.assertTrue(np.all(action >= -1.0) and np.all(action <= 1.0))

    def test_shadow_node_safety_and_helpers(self):
        self.assertNotIn("cmd_vel", OUTPUT_CMD)
        self.assertNotIn("cmd_vel", OUTPUT_STATUS)
        self.assertTrue(OUTPUT_CMD.startswith("/kenny/shadow/"))
        self.assertTrue(OUTPUT_STATUS.startswith("/kenny/shadow/"))

        robot, world, contract = load_model_settings(MODEL)
        self.assertIsInstance(robot, RobotConfig)
        self.assertEqual(len(world), 2)
        self.assertEqual(contract["version"], SCHEMA_VERSION)

        # Yaw helper: 90 deg around Z
        q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4))
        self.assertAlmostEqual(yaw_of(q), math.pi / 2, places=6)

        # Depth decoding (16UC1 mm -> metres)
        arr = np.array([[1000, 2500], [0, 500]], dtype=np.uint16)
        msg = SimpleNamespace(
            encoding="16UC1", height=2, width=2, step=4, is_bigendian=False, data=arr.tobytes()
        )
        np.testing.assert_allclose(depth_metres(msg), [[1.0, 2.5], [0.0, 0.5]])

    def test_systemd_services_never_touch_motors_and_lidar_config_uses_by_path(self):
        services_dir = REPO / "configs/systemd"
        unit_files = sorted(p.name for p in services_dir.glob("*.service"))
        self.assertEqual(unit_files, ["kenny-sensors.service", "kenny-web-debugger.service"])
        for unit in unit_files:
            text = (services_dir / unit).read_text()
            self.assertNotIn("pi5_nav2_drive", text)
            self.assertNotIn("--wheel-odom", text)
            self.assertNotIn("collision_monitor", text)
        lidar_yaml = (REPO / "configs/pi5-lidar.yaml").read_text()
        self.assertNotIn("/dev/serial/by-id/", lidar_yaml)
        self.assertIn("/dev/serial/by-path/", lidar_yaml)


if __name__ == "__main__":
    unittest.main()
