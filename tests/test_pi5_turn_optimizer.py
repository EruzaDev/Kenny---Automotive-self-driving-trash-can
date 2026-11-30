"""Unit tests for Kenny Turn-in-Place Optimizer."""
import math
import time
import unittest

from scripts.pi5_turn_optimizer import (
    COUNTS_PER_REV,
    MAX_PWM,
    TRACK_WIDTH_M,
    WHEEL_RADIUS_M,
    TurnOptimizerEngine,
    compute_closed_loop_pwm,
    compute_open_loop_pwm,
    default_turn_params,
    encoder_yaw_delta_deg,
    sanitize_params,
    score_run,
)


class TurnOptimizerTests(unittest.TestCase):
    def test_encoder_yaw_delta_signs_and_scrub(self):
        # 1 full rev backward on left, 1 full rev forward on right => CCW (+)
        raw = encoder_yaw_delta_deg(-COUNTS_PER_REV, -COUNTS_PER_REV, COUNTS_PER_REV, COUNTS_PER_REV, scrub_factor=1.0)
        expected = math.degrees((2 * math.tau * WHEEL_RADIUS_M) / TRACK_WIDTH_M)
        self.assertAlmostEqual(raw, expected, places=3)

        # With scrub_factor=2.0, yaw is halved
        scrubbed = encoder_yaw_delta_deg(-COUNTS_PER_REV, -COUNTS_PER_REV, COUNTS_PER_REV, COUNTS_PER_REV, scrub_factor=2.0)
        self.assertAlmostEqual(scrubbed, expected / 2.0, places=3)

        # Opposite spin => CW (-)
        cw = encoder_yaw_delta_deg(COUNTS_PER_REV, COUNTS_PER_REV, -COUNTS_PER_REV, -COUNTS_PER_REV, scrub_factor=1.0)
        self.assertAlmostEqual(cw, -expected, places=3)

    def test_open_loop_pwm_directions_kick_and_clamp(self):
        p = default_turn_params()
        p["left_pwm"] = 160
        p["right_pwm"] = 160
        p["kick_pwm"] = 50
        p["kick_ms"] = 100
        p["max_pwm"] = 190
        # During kick (CCW: left negative, right positive), clamped to 190
        lr, lf, rf, rr = compute_open_loop_pwm(p, direction=1, elapsed_s=0.05, duration_s=1.0)
        self.assertEqual((lr, lf, rf, rr), (-190, -190, 190, 190))

        # After kick (CW: left positive, right negative)
        lr, lf, rf, rr = compute_open_loop_pwm(p, direction=-1, elapsed_s=0.30, duration_s=1.0)
        self.assertEqual((lr, lf, rf, rr), (160, 160, -160, -160))

        # Near end of ramp-down: magnitude tapers smoothly
        lr2, _, rf2, _ = compute_open_loop_pwm(p, direction=1, elapsed_s=0.95, duration_s=1.0)
        self.assertLess(abs(lr2), 160)
        self.assertLess(abs(rf2), 160)

        # Direct per-wheel PWM control (including 0 staying 0 even during kick)
        p_ind = sanitize_params({"pwm_lr": 140, "pwm_lf": 0, "pwm_rf": 90, "pwm_rr": 120, "kick_pwm": 25, "kick_ms": 100, "max_pwm": 190})
        self.assertEqual(compute_open_loop_pwm(p_ind, direction=1, elapsed_s=0.05, duration_s=1.0), (-165, 0, 115, 145))
        self.assertEqual(compute_open_loop_pwm(p_ind, direction=1, elapsed_s=0.30, duration_s=1.0), (-140, 0, 90, 120))

        # Direct signed spin mode (direction=2): each wheel keeps its own sign independently
        p_dir = sanitize_params({"pwm_lr": -80, "pwm_lf": 90, "pwm_rf": 0, "pwm_rr": -60, "kick_pwm": 0, "max_pwm": 190})
        self.assertEqual(compute_open_loop_pwm(p_dir, direction=2, elapsed_s=0.30, duration_s=1.0), (-80, 90, 0, -60))

        # Forward Both mode (direction=3): both left and right sides drive forward (+)
        p_fwd = sanitize_params({"left_pwm": 140, "right_pwm": 130, "kick_pwm": 0, "max_pwm": 190})
        self.assertEqual(compute_open_loop_pwm(p_fwd, direction=3, elapsed_s=0.30, duration_s=1.0), (140, 140, 130, 130))
        p_fwd_ind = sanitize_params({"pwm_lr": -120, "pwm_lf": 125, "pwm_rf": 115, "pwm_rr": -110, "kick_pwm": 0, "max_pwm": 190})
        self.assertEqual(compute_open_loop_pwm(p_fwd_ind, direction=3, elapsed_s=0.30, duration_s=1.0), (120, 125, 115, 110))
        # Reverse Both mode (direction=-3): all four wheels drive reverse (-)
        self.assertEqual(compute_open_loop_pwm(p_fwd, direction=-3, elapsed_s=0.30, duration_s=1.0), (-140, -140, -130, -130))

    def test_closed_loop_pwm_floor_and_settle(self):
        p = default_turn_params()
        # Far from target -> enforces min_turn_pwm + kick
        pwm, settled = compute_closed_loop_pwm(p, error_deg=90.0, yaw_rate_dps=0.0, elapsed_s=0.02)
        self.assertFalse(settled)
        self.assertLess(pwm[0], 0)
        self.assertGreater(pwm[2], 0)
        self.assertLessEqual(max(abs(v) for v in pwm), MAX_PWM)

        # Within tolerance and low rate -> settles at zero PWM
        pwm_s, settled_s = compute_closed_loop_pwm(p, error_deg=1.0, yaw_rate_dps=2.0, elapsed_s=1.0)
        self.assertTrue(settled_s)
        self.assertEqual(pwm_s, (0, 0, 0, 0))

        # When per-wheel PWM Sliders are set, Angle Turn uses them directly
        p_sl = sanitize_params({"pwm_lr": 190, "pwm_lf": 190, "pwm_rf": 132, "pwm_rr": 131, "max_pwm": 185, "kick_pwm": 28, "kick_ms": 120})
        pwm_a, settled_a = compute_closed_loop_pwm(p_sl, error_deg=90.0, yaw_rate_dps=0.0, elapsed_s=0.30)
        self.assertFalse(settled_a)
        self.assertEqual(pwm_a, (-185, -185, 132, 131))
        pwm_cw, _ = compute_closed_loop_pwm(p_sl, error_deg=-90.0, yaw_rate_dps=0.0, elapsed_s=0.30)
        self.assertEqual(pwm_cw, (185, 185, -132, -131))

    def test_sanitize_params_bounds(self):
        p = sanitize_params({"max_pwm": 999, "left_pwm": -50, "scrub_factor": 10.0, "feedback_source": "invalid"})
        self.assertEqual(p["max_pwm"], MAX_PWM)
        self.assertEqual(p["left_pwm"], 0)
        self.assertEqual(p["scrub_factor"], 3.5)
        self.assertEqual(p["feedback_source"], "auto")

    def test_score_run_metrics_and_hints(self):
        samples = [
            {"t": 0.0, "yaw_deg": 0.0, "enc_yaw_deg": 0.0, "yaw_rate_dps": 0.0, "rpm": [0, 0, 0, 0], "imu_live": True},
            {"t": 0.1, "yaw_deg": 15.0, "enc_yaw_deg": 20.0, "yaw_rate_dps": 120.0, "rpm": [-40, -40, 40, 40], "imu_live": True},
            {"t": 0.8, "yaw_deg": 91.0, "enc_yaw_deg": 118.0, "yaw_rate_dps": 5.0, "rpm": [-5, -5, 5, 5], "imu_live": True},
        ]
        res = score_run(samples, mode="angle", target_deg=90.0, scrub_factor_used=1.0)
        self.assertGreaterEqual(res["score"], 85)
        self.assertAlmostEqual(res["error_deg"], 1.0, places=2)
        self.assertAlmostEqual(res["overshoot_deg"], 1.0, places=2)
        self.assertAlmostEqual(res["lr_symmetry_pct"], 100.0, places=1)
        self.assertIsNotNone(res["estimated_scrub_factor"])

    def test_sim_engine_angle_turn_and_breakaway(self):
        engine = TurnOptimizerEngine(sim_default=True)
        try:
            res = engine.start_angle_turn(90.0)
            self.assertTrue(res["ok"])
            deadline = time.monotonic() + 4.5
            while time.monotonic() < deadline:
                snap = engine.snapshot()
                if snap["active_job"] is None and snap["history"]:
                    break
                time.sleep(0.05)
            snap = engine.snapshot()
            self.assertIsNone(snap["active_job"])
            self.assertGreaterEqual(len(snap["history"]), 1)
            run = snap["history"][0]
            self.assertLess(abs(run["error_deg"]), 10.0)

            # Run breakaway finder in simulation
            res_b = engine.start_breakaway_finder(1)
            self.assertTrue(res_b["ok"])
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                snap = engine.snapshot()
                if snap["active_job"] is None and snap["last_breakaway"]:
                    break
                time.sleep(0.05)
            snap = engine.snapshot()
            self.assertIsNotNone(snap["last_breakaway"])
            self.assertGreaterEqual(snap["last_breakaway"]["recommended_min_pwm"], 100)

            # Live PWM spin + real-time slider update + stop
            res_l = engine.start_live_spin(1, {"left_pwm": 135, "right_pwm": 135, "kick_pwm": 0})
            self.assertTrue(res_l["ok"])
            time.sleep(0.15)
            engine.update_live_params({"left_pwm": 165, "right_pwm": 155, "kick_pwm": 0})
            time.sleep(0.15)
            snap = engine.snapshot()
            self.assertEqual(snap["active_kind"], "live_spin")
            self.assertEqual(snap["latest"]["pwm"], [-165, -165, 155, 155])
            engine.estop()
            self.assertIsNone(engine.snapshot()["active_job"])

            # Live Forward Both + real-time PWM adjustment + hold forward
            res_f = engine.start_live_spin(3, {"pwm_lr": 120, "pwm_lf": 120, "pwm_rf": 120, "pwm_rr": 120, "kick_pwm": 0})
            self.assertTrue(res_f["ok"])
            time.sleep(0.15)
            engine.update_live_params({"pwm_lr": 155, "pwm_lf": 155, "pwm_rf": 145, "pwm_rr": 145, "kick_pwm": 0})
            time.sleep(0.15)
            snap = engine.snapshot()
            self.assertEqual(snap["active_kind"], "live_spin")
            self.assertIn("Forward Both", snap["active_job"])
            self.assertEqual(snap["latest"]["pwm"], [155, 155, 145, 145])
            engine.estop()
            self.assertIsNone(engine.snapshot()["active_job"])

            res_hf = engine.set_hold(3, {"pwm_lr": 130, "pwm_lf": 130, "pwm_rf": 130, "pwm_rr": 130, "kick_pwm": 0, "ramp_up_ms": 0})
            self.assertTrue(res_hf["ok"])
            time.sleep(0.12)
            snap = engine.snapshot()
            self.assertEqual(snap["active_kind"], "hold")
            self.assertEqual(snap["latest"]["pwm"], [130, 130, 130, 130])
            engine.set_hold(0)
            self.assertIsNone(engine.snapshot()["active_job"])

            # Differential Curve / L-turn hold (0% left / 100% right at 210 PWM, then 60% / 100%)
            res_hc = engine.set_hold(2, {"pwm_lr": 0, "pwm_lf": 0, "pwm_rf": 210, "pwm_rr": 210, "kick_pwm": 0, "ramp_up_ms": 0})
            self.assertTrue(res_hc["ok"])
            time.sleep(0.12)
            snap = engine.snapshot()
            self.assertEqual(snap["active_kind"], "hold")
            self.assertEqual(snap["latest"]["pwm"], [0, 0, 210, 210])
            engine.update_live_params({"pwm_lr": 126, "pwm_lf": 126, "pwm_rf": 210, "pwm_rr": 210, "kick_pwm": 0, "ramp_up_ms": 0})
            time.sleep(0.12)
            self.assertEqual(engine.snapshot()["latest"]["pwm"], [126, 126, 210, 210])
            engine.set_hold(0)
            self.assertIsNone(engine.snapshot()["active_job"])
        finally:
            engine.shutdown()

    def test_force_arm_persists_across_idle_and_clears_on_estop(self):
        engine = TurnOptimizerEngine(sim_default=True)
        try:
            res = engine.force_arm()
            self.assertTrue(res["ok"])
            self.assertTrue(res["armed"])
            self.assertTrue(res["force_armed"])

            time.sleep(0.15)
            snap = engine.snapshot()
            self.assertTrue(snap["armed"])
            self.assertTrue(snap["force_armed"])
            self.assertIsNotNone(snap["latest"])
            self.assertTrue(snap["latest"]["armed"])
            self.assertEqual(snap["latest"]["pwm"], [0, 0, 0, 0])

            # Short open-loop turn finishes back to zero PWM while staying force-armed
            res_ol = engine.start_open_loop(1, {"left_pwm": 130, "right_pwm": 130, "duration_s": 0.2, "kick_pwm": 0})
            self.assertTrue(res_ol["ok"])
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                snap = engine.snapshot()
                if snap["active_job"] is None and snap["history"]:
                    break
                time.sleep(0.05)
            snap = engine.snapshot()
            self.assertIsNone(snap["active_job"])
            self.assertTrue(snap["force_armed"])
            self.assertTrue(snap["armed"])

            # E-STOP disarms and clears force_armed
            engine.estop()
            time.sleep(0.10)
            snap = engine.snapshot()
            self.assertFalse(snap["force_armed"])
            self.assertFalse(snap["armed"])
        finally:
            engine.shutdown()


if __name__ == "__main__":
    unittest.main()
