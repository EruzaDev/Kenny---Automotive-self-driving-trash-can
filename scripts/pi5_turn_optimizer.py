#!/usr/bin/env python3
"""Kenny Turn-in-Place Optimizer — Interactive web app & 20 Hz motor controller.

Optimizes 4-wheel skid-steer rotating-in-place on Kenny's two KENNY_SIDE_V3
ESP32 boards (with optional direct I2C MPU6050 IMU feedback) or in built-in
skid-steer simulation mode.

Usage:
    python3 scripts/pi5_turn_optimizer.py --port 8765
    python3 scripts/pi5_turn_optimizer.py --sim --port 8765

Note: Stop any other serial owner (e.g. kenny-wd-drive_bridge) before connecting
to live hardware so this app can open both ESP32 serial ports exclusively.
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import asdict, dataclass, field
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import random
import signal
import socket
import struct
import sys
import threading
import time
from typing import Any
from urllib.parse import urlsplit

try:
    import serial
except ImportError:  # pragma: no cover - pyserial is installed on Pi
    serial = None


# --- Robot geometry & hardware constants (matching pi5_nav2_drive.py) ---
LEFT_PORT_DEFAULT = "/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0"
RIGHT_PORT_DEFAULT = "/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0"
I2C_DEVICE_DEFAULT = "/dev/i2c-1"
MPU_ADDR = 0x68
I2C_SLAVE = 0x0703

WHEEL_RADIUS_M = 0.040
TRACK_WIDTH_M = 0.235
COUNTS_PER_REV = 1320
MAX_PWM = 255          # Full 8-bit PWM (note: stock KENNY_SIDE_V3 firmware clamps at 191)
MAX_RPM = 333          # NFP-JGB37-520-EN 12V 333 RPM motor rating
CONTROL_PERIOD = 0.05  # 20 Hz (well inside 200 ms ESP32 watchdog)
HOLD_DEADMAN_S = 0.28  # Dead-man timeout for hold-to-turn buttons
PHYSICAL_WHEELS = ("LR", "LF", "RF", "RR")

REPO_ROOT = Path(__file__).resolve().parents[1]
WEB_ASSET = REPO_ROOT / "web" / "pi5_turn_optimizer.html"
PRESETS_PATH = REPO_ROOT / "artifacts" / "pi5" / "turn_optimizer_presets.json"


# --- Pure math & control helpers (unit-testable) ---

def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def clamp_int_pwm(value: float, ceiling: int = MAX_PWM) -> int:
    cap = int(clamp(ceiling, 0, MAX_PWM))
    return int(round(clamp(value, -cap, cap)))


def encoder_yaw_delta_deg(
    d_lr: float,
    d_lf: float,
    d_rf: float,
    d_rr: float,
    scrub_factor: float = 1.0,
) -> float:
    """Compute chassis yaw delta (deg, CCW positive) from 4 signed forward wheel deltas (counts)."""
    left_counts = 0.5 * (d_lr + d_lf)
    right_counts = 0.5 * (d_rf + d_rr)
    meters_per_count = (math.tau * WHEEL_RADIUS_M) / COUNTS_PER_REV
    d_left = left_counts * meters_per_count
    d_right = right_counts * meters_per_count
    effective_track = TRACK_WIDTH_M * max(0.5, scrub_factor)
    d_theta_rad = (d_right - d_left) / effective_track
    return math.degrees(d_theta_rad)


def default_turn_params() -> dict[str, Any]:
    return {
        "max_pwm": 255,
        # Open-loop / hold parameters (pre-seeded with tuned 210 PWM turn-in-place setup)
        "left_pwm": 210,
        "right_pwm": 210,
        "pwm_lr": None,
        "pwm_lf": None,
        "pwm_rf": None,
        "pwm_rr": None,
        "duration_s": 1.2,
        "ramp_up_ms": 140,
        "ramp_down_ms": 140,
        # Breakaway kick (overcomes 4-wheel skid-steer static friction together)
        "kick_pwm": 28,
        "kick_ms": 120,
        # Per-wheel trims (added to wheel magnitude in active direction)
        "trim_lr": 0,
        "trim_lf": 0,
        "trim_rf": 0,
        "trim_rr": 0,
        # Closed-loop angle parameters
        "target_deg": 90.0,
        "kp_yaw": 1.35,
        "kd_yaw": 0.22,
        "min_turn_pwm": 122,
        "brake_band_deg": 12.0,
        "stop_tolerance_deg": 2.5,
        "left_right_bias": 0.0,   # + boosts right side, - boosts left side
        "front_rear_bias": 0.0,   # + boosts front axle, - boosts rear axle
        "scrub_factor": 1.45,     # effective_track = TRACK_WIDTH_M * scrub_factor
        "feedback_source": "auto",  # "auto" | "imu" | "encoder"
        "timeout_s": 6.0,
    }


def sanitize_params(raw: dict[str, Any] | None) -> dict[str, Any]:
    p = default_turn_params()
    if not isinstance(raw, dict):
        return p
    numeric_bounds = {
        "max_pwm": (60, MAX_PWM),
        "left_pwm": (0, MAX_PWM),
        "right_pwm": (0, MAX_PWM),
        "duration_s": (0.15, 8.0),
        "ramp_up_ms": (0, 1000),
        "ramp_down_ms": (0, 1000),
        "kick_pwm": (0, 70),
        "kick_ms": (0, 500),
        "trim_lr": (-45, 45),
        "trim_lf": (-45, 45),
        "trim_rf": (-45, 45),
        "trim_rr": (-45, 45),
        "target_deg": (-360.0, 360.0),
        "kp_yaw": (0.1, 8.0),
        "kd_yaw": (0.0, 2.5),
        "min_turn_pwm": (50, MAX_PWM),
        "brake_band_deg": (2.0, 60.0),
        "stop_tolerance_deg": (0.5, 15.0),
        "left_right_bias": (-35.0, 35.0),
        "front_rear_bias": (-35.0, 35.0),
        "scrub_factor": (0.8, 3.5),
        "timeout_s": (1.0, 15.0),
    }
    int_keys = {"max_pwm", "left_pwm", "right_pwm", "ramp_up_ms", "ramp_down_ms",
                "kick_pwm", "kick_ms", "trim_lr", "trim_lf", "trim_rf", "trim_rr", "min_turn_pwm"}
    for key, (lo, hi) in numeric_bounds.items():
        if key in raw and isinstance(raw[key], (int, float)) and math.isfinite(raw[key]):
            val = clamp(float(raw[key]), lo, hi)
            p[key] = int(round(val)) if key in int_keys else round(val, 4)
    for key in ("pwm_lr", "pwm_lf", "pwm_rf", "pwm_rr"):
        if key in raw and isinstance(raw[key], (int, float)) and math.isfinite(raw[key]):
            p[key] = int(round(clamp(float(raw[key]), -MAX_PWM, MAX_PWM)))
    if raw.get("feedback_source") in ("auto", "imu", "encoder"):
        p["feedback_source"] = raw["feedback_source"]
    return p


def _direction_signs(direction: int) -> tuple[int, int]:
    """Return (left_sign, right_sign) for rotation or straight-drive directions.

    +1: CCW (left -, right +)
    -1: CW  (left +, right -)
    +3: Forward Both (left +, right +)
    -3: Reverse Both (left -, right -)
    """
    if direction == 3:
        return (1, 1)
    if direction == -3:
        return (-1, -1)
    return (-1, 1) if direction > 0 else (1, -1)


def _apply_wheel_trims(
    left_mag: float,
    right_mag: float,
    direction: int,
    params: dict[str, Any],
) -> tuple[int, int, int, int]:
    """Convert side magnitudes + trims + direction (+1 CCW, -1 CW, +3 Fwd, -3 Rev) to (LR, LF, RF, RR) PWM."""
    if direction == 0 or (left_mag <= 0.5 and right_mag <= 0.5):
        return (0, 0, 0, 0)
    cap = int(params["max_pwm"])
    fb = float(params.get("front_rear_bias", 0.0))
    left_sign, right_sign = _direction_signs(direction)

    lr_mag = max(0.0, left_mag + float(params["trim_lr"]) - 0.5 * fb)
    lf_mag = max(0.0, left_mag + float(params["trim_lf"]) + 0.5 * fb)
    rf_mag = max(0.0, right_mag + float(params["trim_rf"]) + 0.5 * fb)
    rr_mag = max(0.0, right_mag + float(params["trim_rr"]) - 0.5 * fb)

    return (
        clamp_int_pwm(left_sign * lr_mag, cap),
        clamp_int_pwm(left_sign * lf_mag, cap),
        clamp_int_pwm(right_sign * rf_mag, cap),
        clamp_int_pwm(right_sign * rr_mag, cap),
    )


def compute_open_loop_pwm(
    params: dict[str, Any],
    direction: int,
    elapsed_s: float,
    duration_s: float | None = None,
) -> tuple[int, int, int, int]:
    """Compute (LR, LF, RF, RR) PWM for open-loop or hold-to-turn rotation."""
    if direction == 0:
        return (0, 0, 0, 0)
    ramp_up_s = float(params["ramp_up_ms"]) / 1000.0
    ramp_down_s = float(params["ramp_down_ms"]) / 1000.0
    kick_s = float(params["kick_ms"]) / 1000.0
    kick_pwm = float(params["kick_pwm"]) if elapsed_s < kick_s else 0.0

    scale = 1.0
    if ramp_up_s > 0.0 and elapsed_s < ramp_up_s and kick_pwm <= 0.0:
        scale = min(scale, clamp(elapsed_s / ramp_up_s, 0.25, 1.0))
    if duration_s is not None and ramp_down_s > 0.0:
        remaining = max(0.0, duration_s - elapsed_s)
        if remaining < ramp_down_s:
            scale = min(scale, clamp(remaining / ramp_down_s, 0.0, 1.0))

    bias = float(params.get("left_right_bias", 0.0))
    if direction == 2:
        # Direct per-wheel signed PWM mode: each wheel uses its own signed pwm_* (-190..+190).
        cap = int(params["max_pwm"])

        def direct_cmd(key: str, fallback: str) -> int:
            raw_base = params.get(key)
            val = float(raw_base) if raw_base is not None else float(params[fallback])
            if abs(val) <= 0.5:
                return 0
            sign = 1 if val > 0 else -1
            mag = abs(val) * scale + kick_pwm
            return clamp_int_pwm(sign * mag, cap)

        return (
            direct_cmd("pwm_lr", "left_pwm"),
            direct_cmd("pwm_lf", "left_pwm"),
            direct_cmd("pwm_rf", "right_pwm"),
            direct_cmd("pwm_rr", "right_pwm"),
        )

    if any(params.get(k) is not None for k in ("pwm_lr", "pwm_lf", "pwm_rf", "pwm_rr")):
        cap = int(params["max_pwm"])
        fb = float(params.get("front_rear_bias", 0.0))
        left_sign, right_sign = _direction_signs(direction)

        def wheel_cmd(key: str, fallback: str, side_sign: int, side_bias: float, axle_bias: float, trim_key: str) -> int:
            raw_base = params.get(key)
            base = abs(float(raw_base)) if raw_base is not None else abs(float(params[fallback]))
            if base <= 0.5:
                return 0
            mag = max(0.0, base + side_bias) * scale + kick_pwm + float(params[trim_key]) + axle_bias
            return clamp_int_pwm(side_sign * max(0.0, mag), cap)

        return (
            wheel_cmd("pwm_lr", "left_pwm", left_sign, -0.5 * bias, -0.5 * fb, "trim_lr"),
            wheel_cmd("pwm_lf", "left_pwm", left_sign, -0.5 * bias, 0.5 * fb, "trim_lf"),
            wheel_cmd("pwm_rf", "right_pwm", right_sign, 0.5 * bias, 0.5 * fb, "trim_rf"),
            wheel_cmd("pwm_rr", "right_pwm", right_sign, 0.5 * bias, -0.5 * fb, "trim_rr"),
        )

    left_mag = max(0.0, float(params["left_pwm"]) - 0.5 * bias) * scale + kick_pwm
    right_mag = max(0.0, float(params["right_pwm"]) + 0.5 * bias) * scale + kick_pwm
    return _apply_wheel_trims(left_mag, right_mag, direction, params)


def compute_closed_loop_pwm(
    params: dict[str, Any],
    error_deg: float,
    yaw_rate_dps: float,
    elapsed_s: float,
) -> tuple[tuple[int, int, int, int], bool]:
    """PD + static-friction floor + breakaway kick controller for exact in-place angle turns.

    Returns ((LR, LF, RF, RR), is_settled).
    """
    tol = float(params["stop_tolerance_deg"])
    if abs(error_deg) <= tol and abs(yaw_rate_dps) <= 10.0:
        return (0, 0, 0, 0), True

    direction = 1 if error_deg > 0 else -1
    # Rate along desired direction (positive = moving toward target)
    signed_rate = direction * yaw_rate_dps
    p_term = float(params["kp_yaw"]) * abs(error_deg)
    d_term = float(params["kd_yaw"]) * signed_rate
    raw_mag = p_term - d_term

    brake_band = float(params["brake_band_deg"])
    min_pwm = float(params["min_turn_pwm"])
    if abs(error_deg) > brake_band:
        mag = max(min_pwm, raw_mag)
    else:
        # Taper smoothly inside brake band while still overcoming stiction above tolerance
        band_ratio = clamp(abs(error_deg) / max(1.0, brake_band), 0.0, 1.0)
        floor = min_pwm * (0.55 + 0.45 * band_ratio) if abs(error_deg) > tol else 0.0
        mag = max(floor, raw_mag)

    if elapsed_s < float(params["kick_ms"]) / 1000.0 and abs(error_deg) > brake_band:
        mag += float(params["kick_pwm"])

    if mag <= 1.0:
        return (0, 0, 0, 0), abs(error_deg) <= tol

    if any(params.get(k) is not None for k in ("pwm_lr", "pwm_lf", "pwm_rf", "pwm_rr")):
        # Use the exact per-wheel PWM Sliders profile for angle turns,
        # tapering smoothly inside the brake band with Kd damping.
        cap = int(params["max_pwm"])
        bias = float(params.get("left_right_bias", 0.0))
        fb = float(params.get("front_rear_bias", 0.0))
        left_sign = -1 if direction > 0 else 1
        right_sign = 1 if direction > 0 else -1
        kick = float(params["kick_pwm"]) if (elapsed_s < float(params["kick_ms"]) / 1000.0 and abs(error_deg) > brake_band) else 0.0

        if abs(error_deg) > brake_band:
            scale = 1.0
        else:
            band_ratio = clamp(abs(error_deg) / max(1.0, brake_band), 0.0, 1.0)
            damp = clamp((float(params["kd_yaw"]) * max(0.0, signed_rate)) / max(1.0, cap), 0.0, 0.35)
            scale = clamp(0.72 + 0.28 * band_ratio - damp, 0.55, 1.0) if abs(error_deg) > tol else 0.0

        def closed_wheel(key: str, fallback: str, side_sign: int, side_bias: float, axle_bias: float, trim_key: str) -> int:
            raw_base = params.get(key)
            base = abs(float(raw_base)) if raw_base is not None else abs(float(params[fallback]))
            if base <= 0.5 or scale <= 0.0:
                return 0
            w_mag = max(0.0, base + side_bias) * scale + kick + float(params[trim_key]) + axle_bias
            return clamp_int_pwm(side_sign * max(0.0, w_mag), cap)

        return (
            closed_wheel("pwm_lr", "left_pwm", left_sign, -0.5 * bias, -0.5 * fb, "trim_lr"),
            closed_wheel("pwm_lf", "left_pwm", left_sign, -0.5 * bias, 0.5 * fb, "trim_lf"),
            closed_wheel("pwm_rf", "right_pwm", right_sign, 0.5 * bias, 0.5 * fb, "trim_rf"),
            closed_wheel("pwm_rr", "right_pwm", right_sign, 0.5 * bias, -0.5 * fb, "trim_rr"),
        ), False

    bias = float(params.get("left_right_bias", 0.0))
    left_mag = max(0.0, mag - 0.5 * bias)
    right_mag = max(0.0, mag + 0.5 * bias)
    return _apply_wheel_trims(left_mag, right_mag, direction, params), False


def score_run(
    samples: list[dict[str, Any]],
    mode: str,
    target_deg: float | None = None,
    scrub_factor_used: float = 1.45,
) -> dict[str, Any]:
    """Compute quantitative turn-in-place quality metrics and actionable tuning hints."""
    if not samples:
        return {"score": 0, "hints": ["No telemetry samples recorded."]}

    yaws = [s["yaw_deg"] for s in samples]
    enc_yaws = [s["enc_yaw_deg"] for s in samples]
    rates = [s["yaw_rate_dps"] for s in samples]
    final_yaw = yaws[-1]
    final_enc_yaw = enc_yaws[-1]
    duration_s = samples[-1]["t"] - samples[0]["t"]
    peak_rate = max((abs(r) for r in rates), default=0.0)

    # Breakaway sync: time each wheel first exceeded 3.0 RPM
    start_times = []
    for i in range(4):
        t_start = next((s["t"] for s in samples if abs(s["rpm"][i]) >= 3.0), None)
        if t_start is not None:
            start_times.append(t_start)
    breakaway_spread_ms = (
        round((max(start_times) - min(start_times)) * 1000.0, 1)
        if len(start_times) >= 2
        else None
    )
    stalled_wheels = [
        PHYSICAL_WHEELS[i]
        for i in range(4)
        if max((abs(s["rpm"][i]) for s in samples), default=0.0) < 3.0
    ]

    # Left vs right average speed symmetry during active motion
    left_rpms = []
    right_rpms = []
    for s in samples:
        l_avg = 0.5 * (abs(s["rpm"][0]) + abs(s["rpm"][1]))
        r_avg = 0.5 * (abs(s["rpm"][2]) + abs(s["rpm"][3]))
        if max(l_avg, r_avg) >= 4.0:
            left_rpms.append(l_avg)
            right_rpms.append(r_avg)
    if left_rpms and right_rpms:
        mean_l = sum(left_rpms) / len(left_rpms)
        mean_r = sum(right_rpms) / len(right_rpms)
        lr_symmetry_pct = round(100.0 * min(mean_l, mean_r) / max(mean_l, mean_r, 1e-6), 1)
        faster_side = "left" if mean_l > mean_r * 1.04 else ("right" if mean_r > mean_l * 1.04 else "balanced")
    else:
        mean_l = mean_r = 0.0
        lr_symmetry_pct = 0.0
        faster_side = "none"

    # Estimate effective scrub factor if IMU was active and turn was >= 15 deg
    imu_active = any(s.get("imu_live") for s in samples)
    estimated_scrub = None
    effective_track_m = None
    if imu_active and abs(final_yaw) >= 15.0 and abs(final_enc_yaw) >= 5.0:
        # enc_yaw was computed with scrub_factor_used; raw geometric enc_yaw = enc_yaw * scrub_factor_used
        raw_enc_yaw = final_enc_yaw * scrub_factor_used
        if abs(final_yaw) > 1.0:
            est = abs(raw_enc_yaw / final_yaw)
            if 0.6 <= est <= 4.0:
                estimated_scrub = round(est, 3)
                effective_track_m = round(TRACK_WIDTH_M * est, 4)

    # Error & overshoot for angle mode
    error_deg = None
    overshoot_deg = None
    if target_deg is not None and abs(target_deg) > 0.1:
        error_deg = round(final_yaw - target_deg, 2)
        if target_deg > 0:
            peak_yaw = max(yaws)
            overshoot_deg = round(max(0.0, peak_yaw - target_deg), 2)
        else:
            peak_yaw = min(yaws)
            overshoot_deg = round(max(0.0, target_deg - peak_yaw), 2)

    # Composite quality score (0..100)
    score = 100.0
    if stalled_wheels:
        score -= 22.0 * len(stalled_wheels)
    score -= max(0.0, (100.0 - lr_symmetry_pct) * 0.7)
    if breakaway_spread_ms is not None and breakaway_spread_ms > 80.0:
        score -= min(20.0, (breakaway_spread_ms - 80.0) * 0.08)
    if error_deg is not None:
        score -= min(40.0, abs(error_deg) * 2.2)
    if overshoot_deg is not None and overshoot_deg > 1.5:
        score -= min(20.0, (overshoot_deg - 1.5) * 2.5)
    score = int(round(clamp(score, 0.0, 100.0)))

    # Actionable tuning hints
    hints: list[str] = []
    if stalled_wheels:
        hints.append(f"Wheels {', '.join(stalled_wheels)} did not break away — increase Kick PWM (+10..20) or per-wheel trim.")
    elif breakaway_spread_ms is not None and breakaway_spread_ms > 150.0:
        hints.append(f"Breakaway spread was {breakaway_spread_ms:.0f} ms — add a short Kick PWM pulse (100–150 ms) so all 4 wheels release together.")
    if faster_side == "left":
        hints.append(f"Left side spun faster ({mean_l:.1f} vs {mean_r:.1f} RPM) — increase Left/Right Bias (+4 to +12) to boost right side.")
    elif faster_side == "right":
        hints.append(f"Right side spun faster ({mean_r:.1f} vs {mean_l:.1f} RPM) — decrease Left/Right Bias (-4 to -12) to boost left side.")
    if overshoot_deg is not None and overshoot_deg > 4.0:
        hints.append(f"Overshot by {overshoot_deg:.1f}° — increase Kd damping (+0.08) or widen Brake Band (+4°).")
    if error_deg is not None and target_deg is not None and abs(error_deg) > 4.0:
        if (target_deg > 0 and error_deg < -4.0) or (target_deg < 0 and error_deg > 4.0):
            hints.append(f"Undershot by {abs(error_deg):.1f}° — raise Min Turn PWM (+6..10) so Kenny doesn't stall before reaching target.")
    if estimated_scrub is not None and abs(estimated_scrub - scrub_factor_used) > 0.12:
        hints.append(f"Measured scrub factor is {estimated_scrub:.2f} (vs {scrub_factor_used:.2f}) — click 'Apply Scrub' to calibrate encoder yaw.")
    if not hints:
        hints.append("Clean, balanced in-place rotation! Save this profile as a preset.")

    return {
        "mode": mode,
        "score": score,
        "target_deg": target_deg,
        "final_yaw_deg": round(final_yaw, 2),
        "final_enc_yaw_deg": round(final_enc_yaw, 2),
        "error_deg": error_deg,
        "overshoot_deg": overshoot_deg,
        "duration_s": round(duration_s, 2),
        "peak_yaw_rate_dps": round(peak_rate, 1),
        "lr_symmetry_pct": lr_symmetry_pct,
        "mean_left_rpm": round(mean_l, 1),
        "mean_right_rpm": round(mean_r, 1),
        "faster_side": faster_side,
        "breakaway_spread_ms": breakaway_spread_ms,
        "stalled_wheels": stalled_wheels,
        "estimated_scrub_factor": estimated_scrub,
        "effective_track_m": effective_track_m,
        "hints": hints,
    }


# --- Optional Direct I2C MPU6050 IMU Reader ---

class ImuSensor:
    """Read-only / lightweight I2C MPU6050 gyro-Z reader with stationary bias calibration."""

    def __init__(self, device: str = I2C_DEVICE_DEFAULT, address: int = MPU_ADDR):
        self.device = device
        self.address = address
        self.fd: int | None = None
        self.gyro_scale = 131.0  # LSB/(deg/s) for +/-250 dps default
        self.bias_dps = 0.0
        self.available = False
        self.status_text = "Not initialized"
        self._lock = threading.Lock()

    def connect(self) -> bool:
        with self._lock:
            self.close_unlocked()
            try:
                fd = os.open(self.device, os.O_RDWR)
                fcntl.ioctl(fd, I2C_SLAVE, self.address)
                who = self._read_reg(fd, 0x75, 1)[0]
                if who not in (0x68, 0x70, 0x71, 0x73, 0x98):
                    os.close(fd)
                    self.status_text = f"Unexpected IMU WHO_AM_I=0x{who:02x}"
                    return False
                pwr = self._read_reg(fd, 0x6B, 1)[0]
                if pwr & 0x40:
                    # Wake MPU6050 from sleep if asleep
                    os.write(fd, bytes([0x6B, 0x00]))
                    time.sleep(0.05)
                gyro_cfg = self._read_reg(fd, 0x1B, 1)[0]
                scales = (131.0, 65.5, 32.8, 16.4)
                self.gyro_scale = scales[(gyro_cfg >> 3) & 3]
                self.fd = fd
                self.available = True
                self.status_text = f"MPU (0x{who:02x}) ready on {self.device}"
                return True
            except OSError as exc:
                self.available = False
                self.status_text = f"Unavailable ({exc.strerror or exc})"
                return False

    @staticmethod
    def _read_reg(fd: int, reg: int, count: int) -> bytes:
        os.write(fd, bytes([reg]))
        data = os.read(fd, count)
        if len(data) != count:
            raise OSError("short I2C read")
        return data

    def read_yaw_rate_dps(self) -> float | None:
        with self._lock:
            if not self.available or self.fd is None:
                return None
            try:
                raw = self._read_reg(self.fd, 0x47, 2)
                gz = struct.unpack(">h", raw)[0]
                return (gz / self.gyro_scale) - self.bias_dps
            except OSError:
                return None

    def calibrate_bias(self, duration_s: float = 0.45) -> tuple[bool, float]:
        samples: list[float] = []
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            with self._lock:
                if not self.available or self.fd is None:
                    return False, self.bias_dps
                try:
                    raw = self._read_reg(self.fd, 0x47, 2)
                    gz = struct.unpack(">h", raw)[0]
                    samples.append(gz / self.gyro_scale)
                except OSError:
                    return False, self.bias_dps
            time.sleep(0.01)
        if not samples:
            return False, self.bias_dps
        self.bias_dps = sum(samples) / len(samples)
        self.status_text = f"MPU calibrated (bias {self.bias_dps:+.2f} °/s)"
        return True, round(self.bias_dps, 3)

    def close_unlocked(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
        self.available = False

    def close(self) -> None:
        with self._lock:
            self.close_unlocked()


# --- Hardware & Simulated Drive Rigs ---

@dataclass
class WheelFrame:
    t: float
    armed: bool
    pwm: tuple[int, int, int, int]          # (LR, LF, RF, RR)
    rpm: tuple[float, float, float, float]  # (LR, LF, RF, RR) signed forward
    counts: tuple[int, int, int, int]       # (LR, LF, RF, RR) signed forward
    errors: tuple[int, int, int, int]       # (L0, L1, R0, R1)
    yaw_rate_dps: float | None = None       # From IMU if live, else None


class HardwareRig:
    """Exclusive owner of Kenny's two KENNY_SIDE_V3 ESP32 serial controllers."""

    def __init__(self, left_port: str, right_port: str, imu: ImuSensor | None = None):
        self.left_port = left_port
        self.right_port = right_port
        self.imu = imu
        self.links: list[Any] = []
        self.armed = False
        self.seq = 0
        self.prev_raw: tuple[dict[str, int], dict[str, int]] | None = None
        self.connected = False
        self.firmware_info: list[str] = []

    def connect(self) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed")
        self.close()
        opened = []
        try:
            for port in (self.left_port, self.right_port):
                link = serial.Serial(baudrate=115200, timeout=0.02, write_timeout=0.05, exclusive=True)
                link.port = port
                link.dtr = False
                link.rts = False
                link.open()
                link.reset_input_buffer()
                opened.append(link)
            self.links = opened
            self.halt()
            time.sleep(0.05)
            # Configure sides, unlock adjustable PWM ceiling, and verify status reply
            for side, link in zip(("L", "R"), self.links):
                link.write(f"SIDE {side}\n".encode())
                link.write(f"MAXPWM {MAX_PWM}\n".encode())
            time.sleep(0.05)
            for link in self.links:
                link.reset_input_buffer()
            # Initial status poll to seed encoders
            self.prev_raw = (self._poll_status(self.links[0]), self._poll_status(self.links[1]))
            self.connected = True
        except BaseException:
            for link in opened:
                try:
                    self._stop_link(link)
                    link.close()
                except OSError:
                    pass
            self.links = []
            self.connected = False
            raise

    @staticmethod
    def _stop_link(link: Any) -> None:
        for cmd in (b"P 0 0 0\n", b"DISARM\n", b"STOP\n"):
            try:
                link.write(cmd)
            except OSError:
                pass

    @staticmethod
    def _parse_status(line: str) -> dict[str, int] | None:
        parts = line.split()
        if len(parts) != 10 or parts[0] != "S":
            return None
        try:
            vals = [int(x) for x in parts[1:]]
        except ValueError:
            return None
        return {
            "uptime": vals[0], "armed": vals[1], "seq": vals[2],
            "c0": vals[3], "c1": vals[4],
            "err0": vals[5], "err1": vals[6],
            "pwm0": vals[7], "pwm1": vals[8],
        }

    def _poll_status(self, link: Any, timeout_s: float = 0.09) -> dict[str, int]:
        link.write(b"STATUS\n")
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while time.monotonic() < deadline:
            buf.extend(link.read_until(size=128))
            if not buf.endswith(b"\n"):
                continue
            line = buf.decode("ascii", "replace").strip()
            buf.clear()
            parsed = self._parse_status(line)
            if parsed is not None:
                return parsed
        raise RuntimeError(f"No valid STATUS reply from {link.port}")

    def arm(self) -> None:
        if not self.connected:
            raise RuntimeError("Hardware not connected")
        self.halt()
        time.sleep(0.03)
        self.seq = 0
        for link in self.links:
            link.write(b"ARM\n")
        self.armed = True
        self.write_pwm((0, 0, 0, 0))

    def set_max_pwm(self, cap: int) -> None:
        if not self.connected:
            return
        val = int(clamp(cap, 60, MAX_PWM))
        for link in self.links:
            try:
                link.write(f"MAXPWM {val}\n".encode())
            except OSError:
                pass

    def halt(self) -> None:
        for link in self.links:
            self._stop_link(link)
        self.armed = False

    def _frame_from_raw(self, left: dict[str, int], right: dict[str, int]) -> WheelFrame:
        # Exact wheel mapping from pi5_nav2_drive.py:
        # Left board:  pwm0=LR (c0, sign -1), pwm1=LF (c1, sign -1)
        # Right board: pwm0=RF (c1, sign +1), pwm1=RR (c0, sign +1)
        counts = (-left["c0"], -left["c1"], right["c1"], right["c0"])
        pwm = (left["pwm0"], left["pwm1"], right["pwm0"], right["pwm1"])
        errors = (left["err0"], left["err1"], right["err0"], right["err1"])
        rpms = [0.0, 0.0, 0.0, 0.0]
        if self.prev_raw is not None:
            pl, pr = self.prev_raw
            dt_l = max(1, left["uptime"] - pl["uptime"])
            dt_r = max(1, right["uptime"] - pr["uptime"])
            scale_l = 60000.0 / (dt_l * COUNTS_PER_REV)
            scale_r = 60000.0 / (dt_r * COUNTS_PER_REV)
            rpms = [
                -(left["c0"] - pl["c0"]) * scale_l,
                -(left["c1"] - pl["c1"]) * scale_l,
                (right["c1"] - pr["c1"]) * scale_r,
                (right["c0"] - pr["c0"]) * scale_r,
            ]
        self.prev_raw = (left, right)
        yaw_rate = self.imu.read_yaw_rate_dps() if self.imu and self.imu.available else None
        return WheelFrame(
            t=time.monotonic(),
            armed=bool(left["armed"] and right["armed"]),
            pwm=pwm,
            rpm=tuple(round(r, 2) for r in rpms),
            counts=counts,
            errors=errors,
            yaw_rate_dps=yaw_rate,
        )

    def write_pwm(self, pwm: tuple[int, int, int, int]) -> WheelFrame:
        if not self.connected:
            raise RuntimeError("Hardware not connected")
        if not self.armed:
            self.arm()
        lr, lf, rf, rr = (clamp_int_pwm(v) for v in pwm)
        self.seq += 1
        self.links[0].write(f"P {self.seq} {lr} {lf}\n".encode())
        self.links[1].write(f"P {self.seq} {rf} {rr}\n".encode())
        left = self._poll_status(self.links[0])
        right = self._poll_status(self.links[1])
        return self._frame_from_raw(left, right)

    def poll_idle(self) -> WheelFrame:
        left = self._poll_status(self.links[0])
        right = self._poll_status(self.links[1])
        return self._frame_from_raw(left, right)

    def close(self) -> None:
        self.halt()
        for link in self.links:
            try:
                link.close()
            except OSError:
                pass
        self.links = []
        self.connected = False
        self.prev_raw = None


class SimulatedRig:
    """Realistic 4-wheel skid-steer simulator with asymmetric wheel stiction & scrub."""

    def __init__(self):
        self.armed = False
        self.connected = True
        self.rpm = [0.0, 0.0, 0.0, 0.0]
        self.counts = [0.0, 0.0, 0.0, 0.0]
        self.pwm = (0, 0, 0, 0)
        # Slightly asymmetric static friction thresholds (realistic 4-motor JGB37-520 behavior)
        self.stiction_pwm = (108.0, 102.0, 114.0, 106.0)
        self.kinetic_pwm = (76.0, 72.0, 80.0, 74.0)
        self.motor_gain = (1.15, 1.18, 1.10, 1.14)  # RPM per PWM above kinetic
        self.true_scrub_factor = 1.48
        self.last_t = time.monotonic()

    def connect(self) -> None:
        self.connected = True
        self.last_t = time.monotonic()

    def arm(self) -> None:
        self.armed = True

    def set_max_pwm(self, cap: int) -> None:
        return

    def halt(self) -> None:
        self.armed = False
        self.pwm = (0, 0, 0, 0)

    def _step(self, cmd_pwm: tuple[int, int, int, int]) -> WheelFrame:
        now = time.monotonic()
        dt = clamp(now - self.last_t, 0.005, 0.15)
        self.last_t = now
        self.pwm = cmd_pwm if self.armed else (0, 0, 0, 0)

        d_counts = []
        for i in range(4):
            p = float(self.pwm[i])
            mag = abs(p)
            moving = abs(self.rpm[i]) > 2.5
            threshold = self.kinetic_pwm[i] if moving else self.stiction_pwm[i]
            if mag >= threshold:
                target_rpm = math.copysign((mag - self.kinetic_pwm[i] * 0.85) * self.motor_gain[i], p)
            else:
                target_rpm = 0.0
            # First-order motor + chassis inertia lag
            tau = 0.11 if abs(target_rpm) > abs(self.rpm[i]) else 0.07
            alpha = 1.0 - math.exp(-dt / tau)
            self.rpm[i] += alpha * (target_rpm - self.rpm[i])
            if abs(self.rpm[i]) < 0.3 and target_rpm == 0.0:
                self.rpm[i] = 0.0
            dc = self.rpm[i] * COUNTS_PER_REV * dt / 60.0
            self.counts[i] += dc
            d_counts.append(dc)

        # True physical yaw rate with skid-steer scrub + mild gyro noise
        yaw_delta = encoder_yaw_delta_deg(
            d_counts[0], d_counts[1], d_counts[2], d_counts[3],
            scrub_factor=self.true_scrub_factor,
        )
        yaw_rate_dps = (yaw_delta / dt) + random.gauss(0.0, 0.35)
        return WheelFrame(
            t=now,
            armed=self.armed,
            pwm=self.pwm,
            rpm=tuple(round(r, 2) for r in self.rpm),
            counts=tuple(int(round(c)) for c in self.counts),
            errors=(0, 0, 0, 0),
            yaw_rate_dps=round(yaw_rate_dps, 2),
        )

    def write_pwm(self, pwm: tuple[int, int, int, int]) -> WheelFrame:
        if not self.armed:
            self.arm()
        return self._step(tuple(clamp_int_pwm(v) for v in pwm))

    def poll_idle(self) -> WheelFrame:
        return self._step((0, 0, 0, 0))

    def close(self) -> None:
        self.halt()


# --- Main Optimizer Engine (20 Hz Control Thread + State) ---

class TurnOptimizerEngine:
    def __init__(self, *, sim_default: bool = False, left_port: str = LEFT_PORT_DEFAULT, right_port: str = RIGHT_PORT_DEFAULT):
        self.lock = threading.Lock()
        self.left_port = left_port
        self.right_port = right_port
        self.imu = ImuSensor()
        self.imu.connect()

        self.mode_rig = "sim" if sim_default else "hardware"
        self.rig: HardwareRig | SimulatedRig = SimulatedRig()
        self.connection_error: str | None = None

        if not sim_default:
            try:
                hw = HardwareRig(left_port, right_port, imu=self.imu)
                hw.connect()
                self.rig = hw
                self.mode_rig = "hardware"
            except Exception as exc:
                self.connection_error = f"Hardware not opened ({exc}); running in Simulation mode."
                self.rig = SimulatedRig()
                self.mode_rig = "sim"

        self.params = default_turn_params()
        self.force_armed = False
        self.active_job: dict[str, Any] | None = None
        self.hold_cmd: dict[str, Any] | None = None
        self.telemetry_ring: deque[dict[str, Any]] = deque(maxlen=260)
        self.current_samples: list[dict[str, Any]] = []
        self.run_history: list[dict[str, Any]] = []
        self.last_breakaway: dict[str, Any] | None = None
        self.presets: dict[str, dict[str, Any]] = self._load_presets()

        self.yaw_deg = 0.0
        self.enc_yaw_deg = 0.0
        self.last_frame: WheelFrame | None = None
        self.prev_counts: tuple[int, int, int, int] | None = None
        self.last_sample_t = time.monotonic()

        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._control_loop, daemon=True, name="turn-optimizer")
        self._thread.start()

    def _load_presets(self) -> dict[str, dict[str, Any]]:
        defaults = {
            "Smooth 90° (Default)": default_turn_params(),
            "High-Friction Carpet": {
                **default_turn_params(),
                "left_pwm": 170, "right_pwm": 170, "min_turn_pwm": 140,
                "kick_pwm": 35, "kick_ms": 150, "kp_yaw": 1.6, "kd_yaw": 0.28,
            },
            "Tile / Low Friction": {
                **default_turn_params(),
                "left_pwm": 125, "right_pwm": 125, "min_turn_pwm": 105,
                "kick_pwm": 18, "kick_ms": 90, "kp_yaw": 1.1, "kd_yaw": 0.30,
            },
        }
        try:
            if PRESETS_PATH.is_file():
                saved = json.loads(PRESETS_PATH.read_text(encoding="utf-8"))
                if isinstance(saved, dict):
                    defaults.update(saved)
        except Exception:
            pass
        return defaults

    def _save_presets(self) -> None:
        try:
            PRESETS_PATH.parent.mkdir(parents=True, exist_ok=True)
            PRESETS_PATH.write_text(json.dumps(self.presets, indent=2) + "\n", encoding="utf-8")
        except OSError:
            pass

    def switch_rig(self, target_mode: str, left_port: str | None = None, right_port: str | None = None) -> dict[str, Any]:
        with self.lock:
            self._abort_unlocked("Switching connection")
            self.rig.close()
            if left_port:
                self.left_port = left_port
            if right_port:
                self.right_port = right_port
            self.prev_counts = None
            if target_mode == "hardware":
                try:
                    self.imu.connect()
                    hw = HardwareRig(self.left_port, self.right_port, imu=self.imu)
                    hw.connect()
                    self.rig = hw
                    self.mode_rig = "hardware"
                    self.connection_error = None
                except Exception as exc:
                    self.rig = SimulatedRig()
                    self.mode_rig = "sim"
                    self.connection_error = str(exc)
                    return {"ok": False, "mode": self.mode_rig, "error": str(exc)}
            else:
                self.rig = SimulatedRig()
                self.mode_rig = "sim"
                self.connection_error = None
            return {"ok": True, "mode": self.mode_rig, "error": None}

    def calibrate_imu(self) -> dict[str, Any]:
        with self.lock:
            if self.active_job or self.hold_cmd:
                return {"ok": False, "error": "Stop motors before calibrating IMU"}
        if self.mode_rig == "sim":
            return {"ok": True, "bias_dps": 0.0, "message": "Simulated IMU zeroed"}
        if not self.imu.available:
            self.imu.connect()
        ok, bias = self.imu.calibrate_bias(0.45)
        return {"ok": ok, "bias_dps": bias, "message": self.imu.status_text}

    def _reset_turn_integrators_unlocked(self) -> None:
        self.yaw_deg = 0.0
        self.enc_yaw_deg = 0.0
        self.current_samples = []

    def _stop_motion_unlocked(self) -> None:
        self.active_job = None
        self.hold_cmd = None
        if self.force_armed:
            self.rig.write_pwm((0, 0, 0, 0))
        else:
            self.rig.halt()

    def _abort_unlocked(self, reason: str = "Stopped") -> None:
        self.active_job = None
        self.hold_cmd = None
        self.force_armed = False
        self.rig.halt()

    def force_arm(self) -> dict[str, Any]:
        with self.lock:
            try:
                if not self.rig.armed:
                    self.rig.arm()
                else:
                    self.rig.write_pwm((0, 0, 0, 0))
                self.force_armed = True
                self.connection_error = None
                return {"ok": True, "armed": True, "force_armed": True}
            except Exception as exc:
                self.force_armed = False
                return {"ok": False, "armed": False, "force_armed": False, "error": str(exc)}

    def estop(self) -> dict[str, Any]:
        with self.lock:
            self._abort_unlocked("E-STOP")
        return {"ok": True, "status": "E-STOP engaged"}

    def start_open_loop(self, direction: int, raw_params: dict[str, Any] | None = None) -> dict[str, Any]:
        if direction not in (-1, 1, 2, 3, -3):
            return {"ok": False, "error": "direction must be -1 (CW), +1 (CCW), 2 (Direct/Curve), 3 (Forward Both), or -3 (Reverse Both)"}
        with self.lock:
            self.params = sanitize_params(raw_params or self.params)
            self._stop_motion_unlocked()
            self._reset_turn_integrators_unlocked()
            dir_labels = {1: "CCW ↺", -1: "CW ↻", 2: "Curve / Direct", 3: "Forward Both ▲", -3: "Reverse Both ▼"}
            self.active_job = {
                "kind": "open_loop",
                "direction": direction,
                "params": dict(self.params),
                "start_t": time.monotonic(),
                "duration_s": float(self.params["duration_s"]),
                "label": f"Open-Loop {dir_labels[direction]} ({self.params['duration_s']:.2f}s)",
            }
            return {"ok": True, "job": self.active_job["label"]}

    def start_angle_turn(self, target_deg: float, raw_params: dict[str, Any] | None = None) -> dict[str, Any]:
        if not isinstance(target_deg, (int, float)) or not math.isfinite(target_deg) or abs(target_deg) < 5.0 or abs(target_deg) > 360.0:
            return {"ok": False, "error": "target_deg must be between ±5° and ±360°"}
        with self.lock:
            self.params = sanitize_params(raw_params or self.params)
            self.params["target_deg"] = round(float(target_deg), 1)
            self._stop_motion_unlocked()
            self._reset_turn_integrators_unlocked()
            self.active_job = {
                "kind": "angle",
                "target_deg": float(target_deg),
                "params": dict(self.params),
                "start_t": time.monotonic(),
                "settle_ticks": 0,
                "label": f"Angle Turn {target_deg:+.0f}°",
            }
            return {"ok": True, "job": self.active_job["label"]}

    def start_breakaway_finder(self, direction: int = 1, raw_params: dict[str, Any] | None = None) -> dict[str, Any]:
        if direction not in (-1, 1):
            direction = 1
        with self.lock:
            self.params = sanitize_params(raw_params or self.params)
            self._stop_motion_unlocked()
            self._reset_turn_integrators_unlocked()
            self.active_job = {
                "kind": "breakaway",
                "direction": direction,
                "params": dict(self.params),
                "start_t": time.monotonic(),
                "current_pwm": 60,
                "last_step_t": time.monotonic(),
                "wheel_breakaway": [None, None, None, None],
                "chassis_breakaway": None,
                "label": f"Breakaway Sweep ({'CCW ↺' if direction > 0 else 'CW ↻'})",
            }
            return {"ok": True, "job": self.active_job["label"]}

    def set_hold(self, direction: int, raw_params: dict[str, Any] | None = None) -> dict[str, Any]:
        with self.lock:
            if direction == 0:
                self.hold_cmd = None
                if self.active_job is None:
                    if self.force_armed:
                        self.rig.write_pwm((0, 0, 0, 0))
                    else:
                        self.rig.halt()
                return {"ok": True, "holding": False}
            if direction not in (-1, 1, 2, 3, -3):
                return {"ok": False, "error": "direction must be -1, 0, 1, 2, 3, or -3"}
            if self.active_job is not None:
                return {"ok": False, "error": "Another turn test is running"}
            self.params = sanitize_params(raw_params or self.params)
            now = time.monotonic()
            if self.hold_cmd is None or self.hold_cmd["direction"] != direction:
                self._reset_turn_integrators_unlocked()
                self.hold_cmd = {
                    "direction": direction,
                    "params": dict(self.params),
                    "start_t": now,
                    "last_ping": now,
                }
            else:
                self.hold_cmd["params"] = dict(self.params)
                self.hold_cmd["last_ping"] = now
            return {"ok": True, "holding": True}

    def start_live_spin(self, direction: int, raw_params: dict[str, Any] | None = None) -> dict[str, Any]:
        """Start continuous live-tunable drive/spin; sliders update PWM immediately.
        direction: +1 (CCW), -1 (CW), 2 (Direct per-wheel signed PWM), 3 (Forward Both), -3 (Reverse Both), 0 (stop).
        """
        if direction == 0:
            return self.estop()
        if direction not in (-1, 1, 2, 3, -3):
            return {"ok": False, "error": "direction must be -1 (CW), 0 (stop), +1 (CCW), 2 (direct), 3 (forward), or -3 (reverse)"}
        with self.lock:
            self.params = sanitize_params(raw_params or self.params)
            self._stop_motion_unlocked()
            self._reset_turn_integrators_unlocked()
            now = time.monotonic()
            labels = {
                2: "Direct 4-Wheel PWM",
                3: "Live Forward Both ▲",
                -3: "Live Reverse Both ▼",
                1: "Live PWM Spin CCW ↺",
                -1: "Live PWM Spin CW ↻",
            }
            self.active_job = {
                "kind": "live_spin",
                "direction": direction,
                "params": dict(self.params),
                "start_t": now,
                "last_touch_t": now,
                "label": labels[direction],
            }
            return {"ok": True, "job": self.active_job["label"]}

    def update_live_params(self, raw_params: dict[str, Any] | None = None) -> dict[str, Any]:
        """Update PWM sliders on the fly while live_spin or open_loop is running."""
        with self.lock:
            prev_cap = int(self.params.get("max_pwm", MAX_PWM))
            self.params = sanitize_params(raw_params or self.params)
            new_cap = int(self.params.get("max_pwm", MAX_PWM))
            if new_cap != prev_cap:
                self.rig.set_max_pwm(new_cap)
            if self.active_job is not None and self.active_job["kind"] in ("live_spin", "open_loop"):
                self.active_job["params"] = dict(self.params)
                if self.active_job["kind"] == "live_spin":
                    self.active_job["last_touch_t"] = time.monotonic()
            if self.hold_cmd is not None:
                self.hold_cmd["params"] = dict(self.params)
            return {"ok": True, "params": self.params}

    def save_preset(self, name: str, raw_params: dict[str, Any]) -> dict[str, Any]:
        clean = name.strip()[:48]
        if not clean:
            return {"ok": False, "error": "Preset name required"}
        with self.lock:
            self.presets[clean] = sanitize_params(raw_params)
            self._save_presets()
            return {"ok": True, "presets": self.presets}

    def delete_preset(self, name: str) -> dict[str, Any]:
        with self.lock:
            self.presets.pop(name, None)
            self._save_presets()
            return {"ok": True, "presets": self.presets}

    def clear_history(self) -> dict[str, Any]:
        with self.lock:
            self.run_history.clear()
            return {"ok": True}

    def _finish_job_unlocked(self, job: dict[str, Any], status: str) -> None:
        if self.force_armed:
            self.rig.write_pwm((0, 0, 0, 0))
        else:
            self.rig.halt()
        self.active_job = None
        if job["kind"] == "breakaway":
            wb = job["wheel_breakaway"]
            valid = [v for v in wb if v is not None]
            rec_min = int(max(valid) + 6) if valid else 125
            mean_b = sum(valid) / len(valid) if valid else 110.0
            rec_trims = [int(round((v - mean_b))) if v is not None else 0 for v in wb]
            self.last_breakaway = {
                "timestamp": time.strftime("%H:%M:%S"),
                "direction": "CCW" if job["direction"] > 0 else "CW",
                "wheels": {PHYSICAL_WHEELS[i]: wb[i] for i in range(4)},
                "chassis_pwm": job["chassis_breakaway"],
                "recommended_min_pwm": min(MAX_PWM, rec_min),
                "recommended_trims": {PHYSICAL_WHEELS[i]: rec_trims[i] for i in range(4)},
                "status": status,
            }
            return
        if self.current_samples:
            summary = score_run(
                self.current_samples,
                mode=job["kind"],
                target_deg=job.get("target_deg"),
                scrub_factor_used=float(job["params"]["scrub_factor"]),
            )
            summary["id"] = f"run-{int(time.time() * 1000)}"
            summary["timestamp"] = time.strftime("%H:%M:%S")
            summary["label"] = job["label"]
            summary["status"] = status
            summary["params"] = job["params"]
            self.run_history.insert(0, summary)
            del self.run_history[25:]

    def _control_loop(self) -> None:
        while not self._stop_event.is_set():
            tick_start = time.monotonic()
            with self.lock:
                try:
                    self._tick_unlocked(tick_start)
                except Exception as exc:
                    self.connection_error = f"Control fault: {exc}"
                    self._abort_unlocked("Fault")
            elapsed = time.monotonic() - tick_start
            time.sleep(max(0.005, CONTROL_PERIOD - elapsed))

    def _tick_unlocked(self, now: float) -> None:
        dt = clamp(now - self.last_sample_t, 0.005, 0.25)
        self.last_sample_t = now

        # Check dead-man hold timeout
        if self.hold_cmd is not None and (now - self.hold_cmd["last_ping"] > HOLD_DEADMAN_S):
            self.hold_cmd = None
            if not self.force_armed:
                self.rig.halt()

        # Determine PWM command for this tick
        cmd_pwm: tuple[int, int, int, int] | None = None
        job = self.active_job
        if job is not None:
            elapsed = now - job["start_t"]
            p = job["params"]
            if job["kind"] == "live_spin":
                # Safety auto-stop after 20s without slider adjustment
                if now - job["last_touch_t"] >= 20.0:
                    self._finish_job_unlocked(job, "Auto-Stopped (20s safety)")
                    job = None
                else:
                    cmd_pwm = compute_open_loop_pwm(p, job["direction"], elapsed, None)
            elif job["kind"] == "open_loop":
                if elapsed >= job["duration_s"]:
                    self._finish_job_unlocked(job, "Completed")
                    job = None
                else:
                    cmd_pwm = compute_open_loop_pwm(p, job["direction"], elapsed, job["duration_s"])
            elif job["kind"] == "angle":
                if elapsed >= float(p["timeout_s"]):
                    self._finish_job_unlocked(job, "Timeout")
                    job = None
                else:
                    err = job["target_deg"] - self.yaw_deg
                    rate = self.telemetry_ring[-1]["yaw_rate_dps"] if self.telemetry_ring else 0.0
                    pwm_out, settled = compute_closed_loop_pwm(p, err, rate, elapsed)
                    if settled:
                        job["settle_ticks"] += 1
                        cmd_pwm = (0, 0, 0, 0)
                        if job["settle_ticks"] >= 4:  # 200 ms settled
                            self._finish_job_unlocked(job, "Settled")
                            job = None
                    else:
                        job["settle_ticks"] = 0
                        cmd_pwm = pwm_out
            elif job["kind"] == "breakaway":
                if now - job["last_step_t"] >= 0.28:
                    job["current_pwm"] += 5
                    job["last_step_t"] = now
                if job["current_pwm"] > int(p["max_pwm"]):
                    self._finish_job_unlocked(job, "Reached Max PWM")
                    job = None
                else:
                    mag = float(job["current_pwm"])
                    cmd_pwm = _apply_wheel_trims(mag, mag, job["direction"], {**p, "trim_lr": 0, "trim_lf": 0, "trim_rf": 0, "trim_rr": 0, "front_rear_bias": 0.0})
        elif self.hold_cmd is not None:
            elapsed = now - self.hold_cmd["start_t"]
            cmd_pwm = compute_open_loop_pwm(self.hold_cmd["params"], self.hold_cmd["direction"], elapsed, None)

        # Execute I/O on hardware or simulator
        if cmd_pwm is not None:
            frame = self.rig.write_pwm(cmd_pwm)
        elif self.force_armed:
            # Keep 200 ms ESP32 watchdog fed while holding zero PWM
            frame = self.rig.write_pwm((0, 0, 0, 0))
        else:
            frame = self.rig.poll_idle()

        # Integrate encoder yaw and IMU yaw
        scrub = float((job["params"] if job else self.params)["scrub_factor"])
        enc_delta = 0.0
        if self.prev_counts is not None:
            d = [frame.counts[i] - self.prev_counts[i] for i in range(4)]
            enc_delta = encoder_yaw_delta_deg(d[0], d[1], d[2], d[3], scrub_factor=scrub)
        self.prev_counts = frame.counts
        self.enc_yaw_deg += enc_delta
        enc_rate_dps = enc_delta / dt

        fb_pref = (job["params"] if job else self.params).get("feedback_source", "auto")
        use_imu = (frame.yaw_rate_dps is not None) and (fb_pref in ("auto", "imu"))
        yaw_rate_dps = float(frame.yaw_rate_dps) if use_imu else enc_rate_dps
        if use_imu:
            self.yaw_deg += yaw_rate_dps * dt
        else:
            self.yaw_deg = self.enc_yaw_deg

        # Check breakaway detections
        if job is not None and job["kind"] == "breakaway":
            for i in range(4):
                if job["wheel_breakaway"][i] is None and abs(frame.rpm[i]) >= 3.0:
                    job["wheel_breakaway"][i] = job["current_pwm"]
            if job["chassis_breakaway"] is None and abs(yaw_rate_dps) >= 5.0:
                job["chassis_breakaway"] = job["current_pwm"]
            if all(v is not None for v in job["wheel_breakaway"]):
                self._finish_job_unlocked(job, "All 4 Wheels Detected")

        sample = {
            "t": round(now - (job["start_t"] if job else (self.hold_cmd["start_t"] if self.hold_cmd else now)), 3),
            "ts": round(now, 3),
            "armed": frame.armed,
            "pwm": list(frame.pwm),
            "rpm": list(frame.rpm),
            "counts": list(frame.counts),
            "errors": list(frame.errors),
            "yaw_deg": round(self.yaw_deg, 2),
            "enc_yaw_deg": round(self.enc_yaw_deg, 2),
            "yaw_rate_dps": round(yaw_rate_dps, 1),
            "imu_live": frame.yaw_rate_dps is not None,
            "using_imu": use_imu,
        }
        self.last_frame = frame
        self.telemetry_ring.append(sample)
        if job is not None:
            self.current_samples.append(sample)

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            latest = self.telemetry_ring[-1] if self.telemetry_ring else None
            hold_label = None
            if self.hold_cmd:
                hd = self.hold_cmd["direction"]
                hold_label = {
                    3: "Hold Forward Both ▲",
                    -3: "Hold Reverse Both ▼",
                    2: "Hold Curve / Direct",
                }.get(hd, "Hold-to-Turn")
            return {
                "rig_mode": self.mode_rig,
                "max_pwm": MAX_PWM,
                "max_rpm": MAX_RPM,
                "armed": bool(latest["armed"]) if latest is not None else bool(self.rig.armed),
                "force_armed": self.force_armed,
                "left_port": self.left_port,
                "right_port": self.right_port,
                "connection_error": self.connection_error,
                "imu_available": self.imu.available if self.mode_rig == "hardware" else True,
                "imu_status": self.imu.status_text if self.mode_rig == "hardware" else "Simulated MPU6050 active",
                "active_job": self.active_job["label"] if self.active_job else hold_label,
                "active_kind": self.active_job["kind"] if self.active_job else ("hold" if self.hold_cmd else None),
                "target_deg": self.active_job.get("target_deg") if self.active_job else None,
                "params": self.params,
                "latest": latest,
                "recent": list(self.telemetry_ring)[-120:],
                "history": self.run_history,
                "last_breakaway": self.last_breakaway,
                "presets": self.presets,
            }

    def shutdown(self) -> None:
        self._stop_event.set()
        self._thread.join(timeout=1.5)
        with self.lock:
            self.rig.close()
            self.imu.close()


# --- HTTP Server ---

def make_handler(engine: TurnOptimizerEngine):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:
            return  # Keep terminal clean

        def _send_json(self, payload: dict[str, Any], status: int = 200) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0") or 0)
            if length <= 0 or length > 65536:
                return {}
            raw = self.rfile.read(length)
            try:
                data = json.loads(raw.decode("utf-8"))
                return data if isinstance(data, dict) else {}
            except json.JSONDecodeError:
                return {}

        def do_GET(self) -> None:
            path = urlsplit(self.path).path
            if path in ("/", "/index.html"):
                if not WEB_ASSET.is_file():
                    self._send_json({"error": f"Missing UI file: {WEB_ASSET}"}, 500)
                    return
                html = WEB_ASSET.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return
            if path == "/api/state":
                self._send_json(engine.snapshot())
                return
            if path == "/api/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while True:
                        snap = engine.snapshot()
                        # Keep SSE light by omitting full ring buffer on stream ticks
                        slim = {k: v for k, v in snap.items() if k != "recent"}
                        msg = f"data: {json.dumps(slim)}\n\n".encode("utf-8")
                        self.wfile.write(msg)
                        self.wfile.flush()
                        time.sleep(0.06 if snap["active_job"] else 0.16)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            self._send_json({"error": "Not found"}, 404)

        def do_POST(self) -> None:
            path = urlsplit(self.path).path
            body = self._read_json()
            if path == "/api/stop":
                self._send_json(engine.estop())
            elif path == "/api/arm":
                res = engine.force_arm()
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/connect":
                res = engine.switch_rig(
                    str(body.get("mode", "sim")),
                    body.get("left_port"),
                    body.get("right_port"),
                )
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/imu/calibrate":
                self._send_json(engine.calibrate_imu())
            elif path == "/api/run/live_spin":
                res = engine.start_live_spin(int(body.get("direction", 0)), body.get("params"))
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/params":
                self._send_json(engine.update_live_params(body.get("params")))
            elif path == "/api/run/open_loop":
                res = engine.start_open_loop(int(body.get("direction", 1)), body.get("params"))
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/run/angle":
                res = engine.start_angle_turn(float(body.get("target_deg", 90.0)), body.get("params"))
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/run/breakaway":
                res = engine.start_breakaway_finder(int(body.get("direction", 1)), body.get("params"))
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/hold":
                res = engine.set_hold(int(body.get("direction", 0)), body.get("params"))
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/presets":
                res = engine.save_preset(str(body.get("name", "")), body.get("params") or {})
                self._send_json(res, 200 if res["ok"] else 400)
            elif path == "/api/presets/delete":
                self._send_json(engine.delete_preset(str(body.get("name", ""))))
            elif path == "/api/history/clear":
                self._send_json(engine.clear_history())
            else:
                self._send_json({"error": "Not found"}, 404)

    return Handler


def local_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def main() -> None:
    parser = argparse.ArgumentParser(description="Kenny Turn-in-Place Optimizer Web App")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default 0.0.0.0 for LAN/phone access)")
    parser.add_argument("--port", type=int, default=8765, help="HTTP port (default 8765)")
    parser.add_argument("--sim", action="store_true", help="Start in simulation mode without opening serial ports")
    parser.add_argument("--left-port", default=LEFT_PORT_DEFAULT)
    parser.add_argument("--right-port", default=RIGHT_PORT_DEFAULT)
    args = parser.parse_args()

    engine = TurnOptimizerEngine(sim_default=args.sim, left_port=args.left_port, right_port=args.right_port)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(engine))
    server.daemon_threads = True

    def handle_sig(*_: Any) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    ip = local_ip()
    print(f"Kenny Turn-in-Place Optimizer running ({engine.mode_rig.upper()} mode)")
    print(f"  Local:   http://127.0.0.1:{args.port}")
    if args.host == "0.0.0.0":
        print(f"  Phone:   http://{ip}:{args.port}")
    if engine.connection_error:
        print(f"  Notice:  {engine.connection_error}")
    print("Press Ctrl+C to stop and disarm motors.", flush=True)

    try:
        server.serve_forever()
    finally:
        engine.shutdown()
        server.server_close()
        print("\nMotors disarmed. Server stopped.")


if __name__ == "__main__":
    main()
