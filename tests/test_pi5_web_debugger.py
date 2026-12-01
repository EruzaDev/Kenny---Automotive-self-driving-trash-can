"""Pure web joystick and HTTP guard checks; no ROS or motor hardware required."""
import json
import math
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from http.server import ThreadingHTTPServer


from scripts import pi5_web_debugger as module


class JoystickTests(unittest.TestCase):
    def test_forward_only_with_limited_turn(self):
        self.assertAlmostEqual(module.joystick_command(0, -1)[0], 25 * math.tau * module.WHEEL_RADIUS / 60)
        self.assertAlmostEqual(module.joystick_command(0, 1)[0], -25 * math.tau * module.WHEEL_RADIUS / 60)
        for rpm in (1, 25, 180):
            for x, y in ((1, -1), (-1, -1), (1, 0), (-1, 0), (0, -1), (0, 1)):
                v, w = module.joystick_command(x, y, rpm)
                wheel_peak = (abs(v) + abs(w) * module.TRACK_WIDTH / 2) * 60 / (math.tau * module.WHEEL_RADIUS)
                self.assertLessEqual(wheel_peak, rpm + 1e-9)
                if abs(y) == 1 or (abs(x) == 1 and y == 0):
                    self.assertAlmostEqual(wheel_peak, rpm)
                self.assertLessEqual(abs(v), module.MAX_LINEAR)
                self.assertLessEqual(abs(w), module.MAX_ANGULAR)
        # Near-horizontal left/right uses a zero-stall single-side pivot (inner wheel = 0).
        v_left, w_left = module.joystick_command(-0.95, 0.12, 120)
        self.assertGreater(v_left, 0.0)
        self.assertGreater(w_left, 0.0)
        self.assertAlmostEqual(v_left - w_left * module.TRACK_WIDTH / 2, 0.0)
        v_right, w_right = module.joystick_command(0.95, -0.12, 120)
        self.assertAlmostEqual(v_right, v_left)
        self.assertAlmostEqual(w_right, -w_left)
        self.assertAlmostEqual(v_right + w_right * module.TRACK_WIDTH / 2, 0.0)
        # Reverse pivot phase flips vx sign while keeping wz in the same direction (in-place turn).
        v_left_rev, w_left_rev = module.joystick_command(-0.95, 0.0, 120, pivot_sign=-1.0)
        self.assertLess(v_left_rev, 0.0)
        self.assertGreater(w_left_rev, 0.0)
        self.assertAlmostEqual(v_left_rev + w_left_rev * module.TRACK_WIDTH / 2, 0.0)
        # NE (45 deg) and NW (-45 deg) produce smooth forward curves with both sides rolling forward.
        v_ne, w_ne = module.joystick_command(0.707, -0.707, 60)
        self.assertGreater(v_ne, 0.0)
        self.assertLess(w_ne, 0.0)  # curving right (CW)
        self.assertGreater(v_ne + w_ne * module.TRACK_WIDTH / 2, 0.0)  # inner right wheel still forward
        v_nw, w_nw = module.joystick_command(-0.707, -0.707, 60)
        self.assertAlmostEqual(v_nw, v_ne)
        self.assertAlmostEqual(w_nw, -w_ne)  # curving left (CCW)

    def test_rejects_invalid_input(self):
        for coords in ((math.nan, 0), (0, math.inf), (2, 0), (True, 0), ("1", 0)):
            with self.subTest(coords=coords), self.assertRaises(ValueError):
                module.joystick_command(*coords)
        for rpm in (0, 181, True, "12", 12.5, math.inf):
            with self.subTest(rpm=rpm), self.assertRaises(ValueError):
                module.joystick_command(0, -1, rpm)


class HttpTests(unittest.TestCase):
    def test_stop_requires_matching_origin_and_token(self):
        class FakeState:
            token = "test-token"
            stopped = False
            rpm = None
            pwm = None

            def snapshot(self):
                return {"armed": False}

            def disarm(self, _):
                self.stopped = True

            def arm(self, wheel_rpm, pwm_limit):
                self.rpm, self.pwm = module.valid_wheel_rpm(wheel_rpm), module.valid_manual_pwm(pwm_limit)

            def set_goal(self, x, y, yaw=0.0, source="map"):
                self.goal = (x, y, yaw, source)

            def clear_goal(self):
                self.goal = None

        state = FakeState()
        server = ThreadingHTTPServer(("127.0.0.1", 0), module.handler_for(state))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        address = f"http://127.0.0.1:{server.server_port}"
        try:
            with urlopen(address + "/api/state") as reply:
                self.assertEqual(json.load(reply)["token"], state.token)
            for headers in ({}, {"X-Kenny-Token": state.token, "Origin": "http://evil.example"}):
                request = Request(address + "/api/stop", data=b"{}", headers={
                    "Content-Type": "application/json", **headers})
                with self.assertRaises(HTTPError) as error:
                    urlopen(request)
                self.assertEqual(error.exception.code, 403)
            self.assertFalse(state.stopped)
            request = Request(address + "/api/stop", data=b"{}", headers={
                "Content-Type": "application/json", "X-Kenny-Token": state.token,
                "Origin": address})
            with urlopen(request) as reply:
                self.assertEqual(reply.status, 200)
            self.assertTrue(state.stopped)
            for data in (b'{}', b'{"wheel_rpm":181,"pwm_limit":100}',
                         b'{"wheel_rpm":12,"pwm_limit":256}'):
                with self.assertRaises(HTTPError) as error:
                    urlopen(Request(address + "/api/arm", data=data, headers=request.headers))
                self.assertEqual(error.exception.code, 400)
            self.assertIsNone(state.rpm)
            with urlopen(Request(address + "/api/arm", data=b'{"wheel_rpm":12,"pwm_limit":100}',
                                 headers=request.headers)) as reply:
                self.assertEqual(reply.status, 200)
            self.assertEqual(state.rpm, 12)
            self.assertEqual(state.pwm, 100)
            with urlopen(Request(address + "/api/goal", data=b'{"x":1.25,"y":-0.5,"source":"live"}',
                                 headers=request.headers)) as reply:
                self.assertEqual(reply.status, 200)
            self.assertEqual(state.goal, (1.25, -0.5, 0.0, "live"))
            with urlopen(Request(address + "/api/goal/clear", data=b'{}',
                                 headers=request.headers)) as reply:
                self.assertEqual(reply.status, 200)
            self.assertIsNone(state.goal)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)


def _make_nav_state(goal=(1.0, 0.0), pose=(0.0, 0.0, 0.0), *, front=2.0, left=2.0, right=2.0, rear=2.0, now=100.0):
    state = object.__new__(module.State)
    state.node = None
    state.publisher = None
    state.manual_client = None
    state.enable_client = None
    state.lock = threading.RLock()
    state.armed = True
    state.force_armed = True
    state.arm_pending = False
    state.arm_cancelled = False
    state.navigating = True
    state.nav_state = "FORWARD"
    state.nav_info = {}
    state.nav_cmd = (0.0, 0.0)
    state.nav_started_at = now
    state.nav_deadline = now + 35.0
    state.nav_progress_time = now
    state.nav_progress_pose = None
    state.nav_min_dist = math.inf
    state.nav_prev_yaw = None
    state.nav_prev_yaw_time = now
    state.base_pos_reached = False
    state.nav_path = []
    state.nav_path_index = 0
    state.nav_last_replan = 0.0
    state.map_grid = None
    state.bridge_disarmed_since = None
    state.turn180_active = False
    state.turn180_done = False
    state.turn180_accum = 0.0
    state.turn180_prev_yaw = None
    state.turn180_dir = 1.0
    state.final_approach_start = 0.0
    state.final_min_dist = math.inf
    state.turn360_active = False
    state.spin_last_ok = now
    state.spin_nudge_sign = 1.0
    state.request = (0.0, 0.0)
    state.deadline = now + 0.25
    state.error = ""
    state.goal = {"x": goal[0], "y": goal[1], "yaw": 0.0, "source": "live"}
    state.latest = {}
    _set_sensors(state, pose=pose, front=front, left=left, right=right, rear=rear, now=now)
    return state


def _set_sensors(state, *, pose, front=2.0, left=2.0, right=2.0, rear=2.0, gyro_z=0.0, now=None):
    import time
    t = time.monotonic() if now is None else now
    x, y, yaw_deg = pose
    ranges = []
    for deg in range(-180, 180, 5):
        if -40 <= deg <= 40:
            ranges.append(front)
        elif 40 < deg <= 135:
            ranges.append(left)
        elif -135 <= deg < -40:
            ranges.append(right)
        else:
            ranges.append(rear)
    state.latest["odom"] = (t, {"x": x, "y": y, "yaw": yaw_deg})
    state.latest["fused"] = (t, {"x": x, "y": y, "yaw": yaw_deg})
    state.latest["imu"] = (t, {"frame": "imu_link", "gyro_dps": [0.0, 0.0, gyro_z], "accel_mps2": [0.0, 0.0, 9.8]})
    state.latest["lidar"] = (t, {
        "angle_min": -math.pi,
        "angle_increment": math.radians(5.0),
        "ranges": ranges,
        "range_max": 8.0,
        "nearest": min(front, left, right, rear),
    })


class NavigationStopTests(unittest.TestCase):
    def test_exact_goal_stop_within_12cm(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(0.10, 0.0), pose=(0.0, 0.0, 0.0), now=now)
        vx, wz = state._compute_nav_cmd(now + 0.05)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertFalse(state.navigating)
        self.assertIn("Goal reached", state.error)

    def test_prefers_slam_map_pose_over_drifted_odom_and_broken_fused(self):
        import time
        now = time.monotonic()
        # Raw odom says 2.0 m away, fused (without IMU) is stuck at (3.0, 0),
        # but SLAM map_pose is right on the goal (0.08 m away) -> must stop!
        state = _make_nav_state(goal=(1.0, 1.0), pose=(-1.0, 1.0, 0.0), now=now)
        state.latest.pop("imu", None)
        state.latest["fused"] = (now, {"x": 3.0, "y": 0.0, "yaw": 0.0})
        state.latest["map_pose"] = (now, {"x": 0.95, "y": 0.96, "yaw": 45.0})
        vx, wz = state._compute_nav_cmd(now + 0.05)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertEqual(state.nav_info["source"], "SLAM-map")

    def test_final_approach_creeps_straight_and_stops_at_goal(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(0.35, 0.0), pose=(0.0, 0.0, 0.0), now=now)
        vx, wz = state._compute_nav_cmd(now)
        self.assertEqual(state.nav_state, "FINAL_APPROACH")
        self.assertGreater(vx, 0.0)
        self.assertLessEqual(vx, 0.14)
        self.assertAlmostEqual(wz, 0.0, places=3)

        # Reach within 10 cm -> stops immediately without 180-deg spinning.
        _set_sensors(state, pose=(0.26, 0.0, 0.0), now=now + 0.10)
        vx, wz = state._compute_nav_cmd(now + 0.10)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertFalse(state.navigating)

    def test_final_approach_stops_on_overshoot_instead_of_orbiting(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(0.0, 0.0), pose=(-0.20, 0.0, 0.0), now=now)
        state._compute_nav_cmd(now)
        self.assertTrue(state.armed)
        # Drifted past closest approach (0.20 m -> 0.26 m) -> must stop!
        _set_sensors(state, pose=(-0.26, 0.0, 0.0), now=now + 0.1)
        vx, wz = state._compute_nav_cmd(now + 0.1)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertFalse(state.navigating)

    def test_emergency_obstacle_stop_when_boxed_in(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(2.0, 0.0), pose=(0.0, 0.0, 0.0), front=0.25, rear=0.35, now=now)
        vx, wz = state._compute_nav_cmd(now)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertFalse(state.navigating)
        self.assertIn("Emergency obstacle stop", state.error)

    def test_emergency_front_obstacle_reverses_when_rear_clear(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(2.0, 0.0), pose=(0.0, 0.0, 0.0), front=0.25, rear=1.2, now=now)
        vx, wz = state._compute_nav_cmd(now)
        self.assertLess(vx, 0.0)
        self.assertEqual(state.nav_state, "REVERSE")
        self.assertTrue(state.armed)

    def test_stuck_no_progress_disarms(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(2.0, 0.0), pose=(0.0, 0.0, 0.0), now=now)
        state._compute_nav_cmd(now)
        self.assertTrue(state.armed)
        _set_sensors(state, pose=(0.01, 0.0, 1.0), now=now + module.NAV_STUCK_SECONDS + 0.1)
        vx, wz = state._compute_nav_cmd(now + module.NAV_STUCK_SECONDS + 0.1)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertIn("no progress", state.error)

    def test_filter_snaps_stops_and_spin_transitions(self):
        state = _make_nav_state()
        state.nav_cmd = (0.16, 0.0)
        # Transitioning to in-place spin must immediately zero linear velocity.
        vx, wz = state._filter_nav_cmd(0.0, 2.4)
        self.assertEqual(vx, 0.0)
        self.assertGreater(wz, 0.0)
        # Transitioning from in-place spin to forward must snap angular to target (no sideways kick).
        state.nav_cmd = (0.0, 2.4)
        vx, wz = state._filter_nav_cmd(0.16, 0.05)
        self.assertGreater(vx, 0.0)
        self.assertAlmostEqual(wz, 0.05)
        # Zero target snaps immediately to (0, 0).
        self.assertEqual(state._filter_nav_cmd(0.0, 0.0), (0.0, 0.0))

    def test_sync_bridge_disarm_stops_debugger(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(now=now - 2.0)
        state.latest["boards"] = (now, {
            "kenny-wheel-left": {"armed": "0", "pwm0": "0", "pwm1": "0"},
            "kenny-wheel-right": {"armed": "0", "pwm0": "0", "pwm1": "0"},
        })
        self.assertFalse(state._sync_bridge_disarm(now))
        state.latest["boards"] = (now + 0.6, state.latest["boards"][1])
        self.assertTrue(state._sync_bridge_disarm(now + 0.6))
        self.assertFalse(state.armed)
        self.assertFalse(state.navigating)

    def test_open_space_face_goal_then_curve_adjust(self):
        import time
        now = time.monotonic()
        # Goal ~51 deg left (> 35 deg) -> spins in place (-100%/100%) to face goal first.
        state = _make_nav_state(goal=(1.2, 1.5), pose=(0.0, 0.0, 0.0), front=2.0, now=now)
        vx, wz = state._compute_nav_cmd(now)
        self.assertEqual(state.nav_state, "TURN_TO_GOAL")
        self.assertEqual(vx, 0.0)
        self.assertGreater(wz, 1.5)

        # Continues spinning in place until aligned within 12 deg.
        _set_sensors(state, pose=(0.0, 0.0, 30.0), front=2.0, now=now + 0.2)
        vx_mid, wz_mid = state._compute_nav_cmd(now + 0.2)
        self.assertEqual(state.nav_state, "TURN_TO_GOAL")
        self.assertEqual(vx_mid, 0.0)
        self.assertGreater(wz_mid, 1.0)

        # Once aligned within 12 deg -> proceeds straight forward (100%/100%).
        _set_sensors(state, pose=(0.0, 0.0, 46.0), front=2.0, now=now + 0.4)
        vx_fwd, wz_fwd = state._compute_nav_cmd(now + 0.4)
        self.assertEqual(state.nav_state, "FORWARD")
        self.assertGreater(vx_fwd, 0.10)
        self.assertLess(abs(wz_fwd), 0.5)

        # While proceeding, mild drift (~18 deg left) -> Gentle curve (60% / 100%).
        _set_sensors(state, pose=(0.0, 0.0, 33.0), front=2.0, now=now + 0.6)
        vx_g, wz_g = state._compute_nav_cmd(now + 0.6)
        self.assertEqual(state.nav_state, "CURVE_GENTLE")
        v_l = vx_g - wz_g * module.TRACK_WIDTH / 2
        v_r = vx_g + wz_g * module.TRACK_WIDTH / 2
        self.assertAlmostEqual(v_l / v_r, 0.60, places=2)

        # Larger drift (~29 deg left) -> Sharper curve (30% / 100%).
        _set_sensors(state, pose=(0.0, 0.0, 22.0), front=2.0, now=now + 0.8)
        vx_s, wz_s = state._compute_nav_cmd(now + 0.8)
        self.assertEqual(state.nav_state, "CURVE_SHARP")
        v_l = vx_s - wz_s * module.TRACK_WIDTH / 2
        v_r = vx_s + wz_s * module.TRACK_WIDTH / 2
        self.assertAlmostEqual(v_l / v_r, 0.30, places=2)

    def test_goal_behind_spins_in_place_without_drift(self):
        import time
        now = time.monotonic()
        # Goal directly behind (err = 180 deg) -> pure in-place counter-rotation (-100% / 100%).
        state = _make_nav_state(goal=(-2.0, 0.0), pose=(0.0, 0.0, 0.0), front=4.0, now=now)
        vx1, wz1 = state._compute_nav_cmd(now)
        self.assertEqual(state.nav_state, "TURN_TO_GOAL")
        self.assertEqual(vx1, 0.0)
        self.assertGreater(abs(wz1), 1.5)

    def test_dodge_prefers_goal_side_in_place_over_opposite_hallway(self):
        import time
        now = time.monotonic()
        # Obstacle at 0.52 m straight ahead; goal is slightly right (err ~-13 deg) with 1.0 m
        # right clearance while left hallway is 4.0 m -> pure in-place spin RIGHT (vx == 0, wz < 0).
        state = _make_nav_state(goal=(1.5, -0.35), pose=(0.0, 0.0, 0.0), front=0.52, left=4.0, right=1.0, now=now)
        vx, wz = state._compute_nav_cmd(now)
        self.assertEqual(state.nav_state, "TURN_CLEAR")
        self.assertEqual(vx, 0.0)
        self.assertLess(wz, -1.0)

    def test_astar_plans_shortest_path_around_wall(self):
        # 40x40 grid at 0.10 m/cell (4m x 4m) with a vertical wall at x=2.0 m from y=0.0..2.2 m.
        w, h = 40, 40
        grid = [[0] * w for _ in range(h)]
        for y in range(0, 23):
            grid[y][20] = 100
        meta = {"width": w, "height": h, "resolution": 0.10, "origin_x": 0.0, "origin_y": 0.0}
        path = module.plan_shortest_path(grid, meta, (0.8, 1.0), (3.2, 1.0), robot_radius=0.20)
        self.assertGreaterEqual(len(path), 2)
        self.assertEqual(path[-1], (3.2, 1.0))
        # Path must go around the open gap above y=2.2 m, not through the wall!
        self.assertTrue(any(wy >= 2.3 for _, wy in path))

    def test_in_place_spin_near_front_obstacle_keeps_zero_linear_drift(self):
        import time
        now = time.monotonic()
        # Goal 90 deg left near front obstacle at 0.44 m -> pure in-place counter-rotation (vx == 0).
        state = _make_nav_state(goal=(0.0, 0.35), pose=(0.0, 0.0, 0.0), front=0.44, rear=2.0, now=now)
        vx, wz = state._compute_nav_cmd(now)
        self.assertEqual(vx, 0.0)
        self.assertGreater(wz, 1.0)

    def test_return_to_base_aligns_to_0_0_0_before_stopping(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(0.0, 0.0), pose=(0.05, 0.0, 90.0), now=now)
        state.goal["source"] = "return_to_base"
        # At (0.05, 0.0) but facing 90 deg -> must align to 0 deg first via pure in-place spin.
        vx, wz = state._compute_nav_cmd(now)
        self.assertEqual(state.nav_state, "ALIGN_BASE_YAW")
        self.assertEqual(vx, 0.0)
        self.assertLess(wz, -1.0)  # Turn CW toward 0 deg
        self.assertTrue(state.armed)
        # Once within +/-10 deg of 0 deg -> stops cleanly at (0, 0, 0).
        _set_sensors(state, pose=(0.05, 0.0, 4.0), now=now + 0.2)
        vx, wz = state._compute_nav_cmd(now + 0.2)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertIn("Returned to base", state.error)

    def test_mpu_detects_turn_skid_and_triggers_breakaway_nudge(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(0.0, 2.0), pose=(0.0, 0.0, 0.0), front=2.0, rear=2.0, now=now)
        # Fresh MPU reports 0.5 deg/s (wheels skidding, chassis not actually turning).
        state.latest["imu"] = (now, {"frame": "imu_link_unverified", "gyro_dps": [0.0, 0.0, 0.5], "accel_mps2": [0.0, 0.0, 9.8]})
        vx0, wz0 = state._compute_nav_cmd(now)
        self.assertEqual(vx0, 0.0)
        self.assertGreater(wz0, 1.0)
        self.assertFalse(state.turn_skid)
        # After 1.1 s of sustained skid (< 5 deg/s), turn_skid flags True and applies breakaway nudge.
        t1 = now + 1.1
        _set_sensors(state, pose=(0.0, 0.0, 0.0), front=2.0, rear=2.0, now=t1)
        state.latest["imu"] = (t1, {"frame": "imu_link_unverified", "gyro_dps": [0.0, 0.0, 0.5], "accel_mps2": [0.0, 0.0, 9.8]})
        vx1, wz1 = state._compute_nav_cmd(t1)
        self.assertTrue(state.turn_skid)
        self.assertNotEqual(vx1, 0.0)
        self.assertGreater(wz1, 1.0)

    def test_mpu_progress_check_catches_skid_despite_fake_wheel_yaw(self):
        import time
        now = time.monotonic()
        state = _make_nav_state(goal=(0.0, 2.0), pose=(0.0, 0.0, 0.0), front=2.0, rear=2.0, now=now)
        state.mpu_yaw_rad = 0.0
        state.latest["imu"] = (now, {"frame": "imu_link_unverified", "gyro_dps": [0.0, 0.0, 0.0], "accel_mps2": [0.0, 0.0, 9.8]})
        state._compute_nav_cmd(now)
        # Wheel odom hallucinates 45 deg turn, but MPU integrated yaw stays at 0.0 rad.
        t_late = now + module.NAV_STUCK_SECONDS + 0.5
        _set_sensors(state, pose=(0.0, 0.0, 45.0), front=2.0, rear=2.0, now=t_late)
        state.latest["imu"] = (t_late, {"frame": "imu_link_unverified", "gyro_dps": [0.0, 0.0, 0.0], "accel_mps2": [0.0, 0.0, 9.8]})
        state.turn_skid = True
        vx, wz = state._compute_nav_cmd(t_late)
        self.assertEqual((vx, wz), (0.0, 0.0))
        self.assertFalse(state.armed)
        self.assertIn("skidding", state.error.lower())

    def test_lidar_people_tracker_rejects_jitter_and_detects_obvious_walk(self):
        import math

        def make_scan(cx, cy, width=0.35, n_beams=360):
            angle_min = -math.pi
            angle_inc = 2.0 * math.pi / n_beams
            ranges = [None] * n_beams
            half_w = width / 2.0
            for k in range(8):
                frac = -1.0 + 2.0 * k / 7.0
                px = cx
                py = cy + frac * half_w
                r = math.hypot(px, py)
                ang = math.atan2(py, px)
                idx = int(round((ang - angle_min) / angle_inc)) % n_beams
                ranges[idx] = r
            return ranges, angle_min, angle_inc

        # 1. Static jittering obstacle (±0.08m oscillation) must NOT be detected.
        tracker_jitter = module.LidarPeopleTracker()
        for step in range(12):
            t = step * 0.15
            jitter = 0.08 if (step % 2 == 0) else -0.08
            ranges, a_min, a_inc = make_scan(2.0 + jitter, 0.2 - jitter)
            people = tracker_jitter.update(t, ranges, a_min, a_inc)
            self.assertEqual(people, [])

        # 2. Slow drift (0.25 m/s) must NOT be detected.
        tracker_slow = module.LidarPeopleTracker()
        for step in range(12):
            t = step * 0.15
            ranges, a_min, a_inc = make_scan(2.0, -0.5 + 0.25 * t)
            people = tracker_slow.update(t, ranges, a_min, a_inc)
            self.assertEqual(people, [])

        # 3. Obviously walking person (0.9 m/s) IS detected after sustained motion,
        #    and clears immediately once they stop.
        tracker_walk = module.LidarPeopleTracker()
        detected = []
        for step in range(10):
            t = step * 0.15
            ranges, a_min, a_inc = make_scan(2.0, -1.0 + 0.9 * t)
            detected = tracker_walk.update(t, ranges, a_min, a_inc)
        self.assertEqual(len(detected), 1)
        self.assertGreaterEqual(detected[0]["speed"], 0.45)

        # Stops moving -> next scan clears the detection.
        stopped_y = -1.0 + 0.9 * (9 * 0.15)
        ranges, a_min, a_inc = make_scan(2.0, stopped_y)
        after_stop = tracker_walk.update(10 * 0.15, ranges, a_min, a_inc)
        self.assertEqual(after_stop, [])


if __name__ == "__main__":
    unittest.main()
