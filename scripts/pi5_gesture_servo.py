#!/usr/bin/env python3
"""MediaPipe + YOLO hand-gesture lid controller for Kenny's autonomous navigation stack.

Bridges the Astra Pro RGB stream served by `pi5_web_debugger.py`
(`http://127.0.0.1:8765/api/rgb.jpg`, sourced from ROS 2 `/camera/color/image_raw`)
to the Arduino Uno lid servo without conflicting with ROS 2's ownership of
`/dev/video0` or with the LiDAR / ESP32 serial ports.

Can also read directly from a local V4L2 camera (`--camera 0`) when running
standalone outside the ROS 2 navigation stack.
"""

from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time
from typing import Any
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import Request as UrlRequest, urlopen

import numpy as np
from PIL import Image


DEFAULT_YOLO_DIR = Path(os.environ.get("KENNY_YOLO_DIR", "/home/kenny/Projects/KENNY-YOLO"))
DEFAULT_RGB_URL = "http://127.0.0.1:8765/api/rgb.jpg"
DEFAULT_STATUS_PORT = 8766


def _load_yolo_module(yolo_dir: Path):
    yolo_root = Path(yolo_dir).resolve()
    if str(yolo_root) not in sys.path:
        sys.path.insert(0, str(yolo_root))
    from arduino_servo import gesture_servo  # type: ignore[import-not-found]
    return gesture_servo


def resolve_device_path(path: str | Path | None) -> str | None:
    if not path:
        return None
    try:
        return str(Path(path).resolve())
    except OSError:
        return str(path)


def detect_arduino_port_excluding(
    excluded_ports: list[str] | tuple[str, ...] = (),
    ports: list[Any] | None = None,
) -> str | None:
    """Find an Arduino Uno USB serial port while strictly skipping excluded devices."""
    excluded_resolved = {resolve_device_path(p) for p in excluded_ports if p}
    excluded_raw = {str(p) for p in excluded_ports if p}

    if ports is None:
        try:
            from serial.tools import list_ports
        except ImportError:
            return None
        ports = list(list_ports.comports())

    candidates = []
    for port in ports:
        dev = getattr(port, "device", None)
        if not dev:
            continue
        if dev in excluded_raw or resolve_device_path(dev) in excluded_resolved:
            continue
        candidates.append(port)

    if not candidates:
        return None

    # Prefer explicit Arduino / CH340 / Uno USB serial adapters.
    arduino_vids = {0x2341, 0x2A03, 0x1A86}
    arduino_keywords = ("arduino", "uno", "ch340", "ch341", "usbmodem", "ttyacm")
    for port in candidates:
        haystack = f"{port.device} {getattr(port, 'description', '')} {getattr(port, 'manufacturer', '') or ''}".lower()
        if getattr(port, "vid", None) in arduino_vids or any(k in haystack for k in arduino_keywords):
            return port.device

    # Fallback on Raspberry Pi (including Pi 5): prefer the GPIO14/15 header UART
    # (/dev/ttyAMA0) over the 3-pin debug UART (/dev/ttyAMA10).
    for preferred in ("/dev/ttyAMA0", "/dev/serial0"):
        if preferred in excluded_raw or resolve_device_path(preferred) in excluded_resolved:
            continue
        if preferred == "/dev/serial0" and resolve_device_path(preferred) == "/dev/ttyAMA10":
            continue
        for port in candidates:
            if port.device == preferred:
                return port.device

    if ports is None:
        gpio_uart = "/dev/ttyAMA0"
        if (
            gpio_uart not in excluded_raw
            and resolve_device_path(gpio_uart) not in excluded_resolved
            and os.path.exists(gpio_uart)
            and os.access(gpio_uart, os.R_OK | os.W_OK)
        ):
            return gpio_uart

    return None


def fetch_rgb_frame(url: str, timeout: float = 1.0) -> np.ndarray | None:
    """Fetch a JPEG frame from pi5_web_debugger.py and return an RGB numpy array."""
    try:
        with urlopen(url, timeout=timeout) as resp:
            if resp.status != 200:
                return None
            payload = resp.read()
    except (URLError, OSError, TimeoutError):
        return None
    if not payload:
        return None
    try:
        with Image.open(BytesIO(payload)) as im:
            return np.asarray(im.convert("RGB"))
    except Exception:
        return None


def debugger_base_url(rgb_url: str, override: str | None = None) -> str:
    if override:
        return override.rstrip("/")
    parsed = urlsplit(rgb_url)
    if parsed.scheme and parsed.netloc:
        return f"{parsed.scheme}://{parsed.netloc}"
    return "http://127.0.0.1:8765"


def trigger_return_to_base(base_url: str, seconds: float = 45.0, timeout: float = 2.0) -> tuple[bool, str]:
    """Ask pi5_web_debugger.py to navigate back to base (0, 0) using its session token."""
    base = base_url.rstrip("/")
    try:
        with urlopen(f"{base}/api/state", timeout=timeout) as resp:
            state_payload = json.load(resp)
        token = state_payload.get("token")
        if not token:
            return False, "Missing debugger session token"
        req = UrlRequest(
            f"{base}/api/return-to-base",
            data=json.dumps({"seconds": float(seconds)}).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Origin": base,
                "X-Kenny-Token": str(token),
            },
            method="POST",
        )
        with urlopen(req, timeout=timeout) as resp:
            if resp.status == 200:
                return True, "Returning to base"
            return False, f"HTTP {resp.status}"
    except Exception as exc:
        return False, str(exc)


def trigger_gesture_done(
    base_url: str,
    gesture: str = "ok",
    seconds: float = 45.0,
    timeout: float = 2.0,
) -> tuple[bool, str, str]:
    """Notify pi5_web_debugger.py of an OK/Like completion gesture.

    When roaming mode is active, Kenny resumes roaming; otherwise OK returns to base.
    Returns (ok, action, message).
    """
    base = base_url.rstrip("/")
    g = str(gesture or "ok").strip().lower()
    try:
        with urlopen(f"{base}/api/state", timeout=timeout) as resp:
            state_payload = json.load(resp)
        token = state_payload.get("token")
        if not token:
            return False, "error", "Missing debugger session token"
        req = UrlRequest(
            f"{base}/api/gesture/done",
            data=json.dumps({"gesture": g, "seconds": float(seconds)}).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Origin": base,
                "X-Kenny-Token": str(token),
            },
            method="POST",
        )
        with urlopen(req, timeout=timeout) as resp:
            if resp.status == 200:
                reply = json.load(resp)
                return (
                    bool(reply.get("ok", True)),
                    str(reply.get("action", "noop")),
                    str(reply.get("message", "Gesture acknowledged")),
                )
            return False, "error", f"HTTP {resp.status}"
    except Exception as exc:
        if g == "ok":
            ok_ret, ret_msg = trigger_return_to_base(base, seconds=seconds, timeout=timeout)
            return ok_ret, "return_to_base" if ok_ret else "error", ret_msg
        return False, "error", str(exc)


def classify_mediapipe_pose(points: Any, width: int, height: int) -> tuple[str, str]:
    """Strict 21-joint MediaPipe hand-pose classifier with human-readable validation reason."""
    if not points or len(points) != 21 or width <= 0 or height <= 0:
        return "unknown", "no 21-joint landmarks"

    def dist(a: Any, b: Any) -> float:
        return math.hypot((float(a.x) - float(b.x)) * width, (float(a.y) - float(b.y)) * height)

    wrist = points[0]
    finger_ratios = [
        dist(points[tip], wrist) / max(dist(points[pip], wrist), 1.0)
        for tip, pip in ((8, 6), (12, 10), (16, 14), (20, 18))
    ]
    palm_width = max(dist(points[5], points[17]), 1.0)
    thumb_index_gap = dist(points[4], points[8]) / palm_width

    # Explicit thumb-up geometry (distinguishes real thumbs-up from a random closed fist)
    thumb_tip_y = float(points[4].y) * height
    thumb_ip_y = float(points[3].y) * height
    thumb_mcp_y = float(points[2].y) * height
    index_mcp_y = float(points[5].y) * height
    thumb_ext = dist(points[4], points[2]) / palm_width
    thumb_pointing_up = (
        thumb_tip_y < thumb_ip_y - 4.0
        and thumb_tip_y < thumb_mcp_y - 8.0
        and thumb_tip_y < index_mcp_y
        and thumb_ext > 0.45
    )

    if all(r > 1.24 for r in finger_ratios) and thumb_index_gap > 0.45:
        return "open_palm", "4 fingers extended"
    if thumb_index_gap < 0.52 and finger_ratios[0] < 1.32 and all(r > 1.15 for r in finger_ratios[1:]):
        return "ok", "thumb-index pinch + 3 fingers up"
    if all(r < 1.05 for r in finger_ratios):
        if thumb_pointing_up:
            return "like", "thumb up + 4 curled"
        return "unknown", "closed fist (thumb not up)"
    return "unknown", "ambiguous finger pose"


def validate_gesture_with_mediapipe(
    raw_gesture: str | None,
    top_conf: float,
    scores: dict[str, float],
    landmarks: Any,
    width: int,
    height: int,
    classes: list[str],
    *,
    strict: bool = True,
    min_consensus_score: float = 0.25,
) -> tuple[str | None, float, str, bool, str, str]:
    """Cross-validate YOLO classification against MediaPipe 21-joint landmarks.

    Returns (validated_gesture, conf, mp_hint, verified, validation_status, mp_reason).
    """
    mp_hint, mp_reason = classify_mediapipe_pose(landmarks, width, height)
    mapped_mp = mp_hint
    if mapped_mp == "like" and "like" not in classes and "thumbs_up" in classes:
        mapped_mp = "thumbs_up"

    if mapped_mp != "unknown" and mapped_mp in classes:
        mp_score = float(scores.get(mapped_mp, 0.0))
        if raw_gesture == mapped_mp:
            return mapped_mp, max(float(top_conf), mp_score), mapped_mp, True, "verified", mp_reason
        if mp_score >= min_consensus_score:
            return mapped_mp, mp_score, mapped_mp, True, "verified", f"{mp_reason} (MP corrected)"
        if strict:
            return (
                None,
                float(top_conf),
                mapped_mp,
                False,
                "rejected",
                f"mismatch: YOLO={raw_gesture or 'none'} vs MP={mapped_mp}",
            )
        return raw_gesture, float(top_conf), mapped_mp, False, "unverified", mp_reason

    # MediaPipe could not confirm a known gesture pose
    if strict:
        if raw_gesture is not None:
            return None, float(top_conf), "unknown", False, "rejected", f"MP unconfirmed ({mp_reason})"
        return None, float(top_conf), "unknown", False, "idle", mp_reason
    return raw_gesture, float(top_conf), "unknown", False, "unverified", mp_reason


class GestureState:
    """Thread-safe telemetry and manual servo command hub."""

    def __init__(self, servo: Any, open_angle: int = 60, close_angle: int = 0):
        self.lock = threading.Lock()
        self.servo = servo
        self.open_angle = open_angle
        self.close_angle = close_angle
        self.data: dict[str, Any] = {
            "available": True,
            "running": True,
            "connected": False,
            "port": None,
            "angle": None,
            "raw_gesture": None,
            "stable_gesture": None,
            "yolo_gesture": None,
            "yolo_confidence": 0.0,
            "confidence": 0.0,
            "joint_hint": "unknown",
            "joint_verified": False,
            "mediapipe_enabled": True,
            "mediapipe_strict": True,
            "mediapipe_reason": "",
            "validation_status": "idle",
            "hand_box": None,
            "hand_landmarks": None,
            "hand_status": "starting",
            "frame_source": None,
            "frames_processed": 0,
            "last_update": None,
            "error": None,
        }

    def update(self, **fields: Any) -> None:
        with self.lock:
            self.data.update(fields)
            self.data["last_update"] = time.time()

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            snap = dict(self.data)
            if snap["last_update"] is not None:
                snap["age"] = round(max(0.0, time.time() - snap["last_update"]), 2)
            else:
                snap["age"] = None
            return snap

    def set_servo(self, servo: Any, *, port: str | None = None, error: str | None = None) -> None:
        with self.lock:
            self.servo = servo
            self.data["connected"] = servo is not None
            self.data["port"] = port if port is not None else (servo.port if servo is not None else None)
            self.data["angle"] = servo.current_angle if servo is not None else None
            self.data["error"] = error
            self.data["last_update"] = time.time()

    def command_servo(self, angle: int, force: bool = False) -> int:
        clamped = max(0, min(180, int(angle)))
        with self.lock:
            if self.servo is None:
                raise RuntimeError("Arduino servo is not connected.")
            self.servo.set_angle(clamped, force=force)
            self.data["angle"] = self.servo.current_angle
            self.data["last_update"] = time.time()
            return self.servo.current_angle


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


def start_status_server(state: GestureState, port: int) -> tuple[ThreadingHTTPServer, threading.Thread]:
    """Run a local-only HTTP server on 127.0.0.1 for pi5_web_debugger.py integration."""

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path.split("?", 1)[0] == "/status":
                self._send(200, state.snapshot())
            else:
                self._send(404, {"error": "not found"})

        def do_POST(self) -> None:
            if self.path.split("?", 1)[0] != "/servo":
                self._send(404, {"error": "not found"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 <= size <= 512:
                    raise ValueError("invalid payload size")
                body = json.loads(self.rfile.read(size) or b"{}")
                action = str(body.get("action", "")).strip().lower()
                if action == "open":
                    angle = state.open_angle
                elif action == "close":
                    angle = state.close_angle
                elif "angle" in body:
                    angle = int(body["angle"])
                else:
                    raise ValueError("Provide action ('open'|'close') or integer angle.")
                new_angle = state.command_servo(angle, force=True)
                self._send(200, {"ok": True, "angle": new_angle})
            except Exception as exc:
                self._send(400, {"ok": False, "error": str(exc)})

        def log_message(self, format: str, *args: Any) -> None:
            return

    server = _ReusableThreadingHTTPServer(("127.0.0.1", port), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="MediaPipe + YOLO hand-gesture lid servo controller for Kenny's Pi 5 stack."
    )
    parser.add_argument("--yolo-dir", type=Path, default=DEFAULT_YOLO_DIR, help="Path to KENNY-YOLO repo.")
    parser.add_argument("--model", type=Path, default=None, help="YOLO .pt checkpoint (default: KENNY-YOLO default).")
    parser.add_argument("--hand-model", type=Path, default=None, help="MediaPipe hand_landmarker.task path.")
    parser.add_argument("--no-mediapipe", action="store_true", help="Disable MediaPipe hand cropping & pose check.")
    parser.add_argument(
        "--no-strict-mediapipe",
        action="store_true",
        help="Allow YOLO gestures without strict MediaPipe 21-joint agreement (default: strict validation ON).",
    )
    parser.add_argument("--device", default="cpu", help="Inference device (default: cpu).")
    parser.add_argument("--rgb-url", default=DEFAULT_RGB_URL, help="HTTP JPEG stream URL from pi5_web_debugger.py.")
    parser.add_argument("--camera", type=int, default=None, help="Direct OpenCV camera index (overrides --rgb-url).")
    parser.add_argument("--port", default=None, help="Arduino serial port (auto-detected if omitted).")
    parser.add_argument(
        "--exclude-port",
        action="append",
        default=[],
        help="Serial port to exclude from Arduino auto-detection (repeatable, e.g. LiDAR/ESP32).",
    )
    parser.add_argument("--baud", type=int, default=9600, help="Arduino serial baud rate (default: 9600).")
    parser.add_argument("--fps", type=float, default=6.0, help="Target polling rate for --rgb-url (default: 6.0).")
    parser.add_argument("--confidence", type=float, default=0.80, help="Minimum YOLO confidence (default: 0.80).")
    parser.add_argument("--window", type=int, default=4, help="Stabilizer smoothing window (default: 4).")
    parser.add_argument("--open-angle", type=int, default=60, help="Servo open angle (default: 60).")
    parser.add_argument("--close-angle", type=int, default=0, help="Servo close angle (default: 0).")
    parser.add_argument("--debugger-url", default=None, help="Base URL of pi5_web_debugger.py for OK -> Return to Base.")
    parser.add_argument("--return-cooldown", type=float, default=10.0, help="Seconds between OK return-to-base triggers.")
    parser.add_argument("--status-port", type=int, default=DEFAULT_STATUS_PORT, help="Local status HTTP port (0 to disable).")
    parser.add_argument("--dry-run", action="store_true", help="Run without opening an Arduino serial port.")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    gs = _load_yolo_module(args.yolo_dir)

    model_path = args.model or gs.resolve_default_model()
    hand_model_path = args.hand_model or gs.DEFAULT_HAND_LANDMARKER

    classifier = gs.GestureClassifier(model_path, device=args.device)
    print(f"[GestureServo] Loading YOLO model {model_path}...", flush=True)
    classifier.load()
    print(f"[GestureServo] YOLO ready. Classes: {classifier.classes}, imgsz={classifier.image_size}", flush=True)

    hand_gate = None
    if not args.no_mediapipe:
        hand_gate = gs.MediaPipeHandGate(model_path=hand_model_path)
        print(f"[GestureServo] Loading MediaPipe {hand_model_path}...", flush=True)
        hand_gate.load()
        print("[GestureServo] MediaPipe ready (hand crop + 21-joint pose check).", flush=True)

    def _try_connect_servo(*, quiet: bool = False) -> tuple[Any, str | None]:
        if args.dry_run:
            dry = gs.ServoController(dry_run=True)
            dry.connect()
            dry.set_angle(args.close_angle, force=True)
            return dry, None
        detected_port = args.port or detect_arduino_port_excluding(args.exclude_port)
        if not detected_port:
            err = "No Arduino Uno serial port found (excluding LiDAR/ESP32)."
            if not quiet:
                print(f"[GestureServo] Warning: {err} Continuing monitor-only (auto-retrying).", flush=True)
            return None, err
        candidate = gs.ServoController(port=detected_port, baud=args.baud)
        try:
            candidate.connect()
            candidate.set_angle(args.close_angle, force=True)
            print(f"[GestureServo] Connected to Arduino on {detected_port} @ {args.baud} baud.", flush=True)
            return candidate, None
        except Exception as exc:
            try:
                candidate.close()
            except Exception:
                pass
            err = str(exc)
            if not quiet:
                print(
                    f"[GestureServo] Warning: Arduino unavailable on {detected_port} ({exc}); continuing monitor-only (auto-retrying).",
                    flush=True,
                )
            return None, err

    servo, servo_error = _try_connect_servo(quiet=False)

    state = GestureState(servo, open_angle=args.open_angle, close_angle=args.close_angle)
    source_label = f"camera:{args.camera}" if args.camera is not None else args.rgb_url
    state.update(
        connected=servo is not None,
        port="DRY-RUN" if args.dry_run else (servo.port if servo is not None else None),
        angle=servo.current_angle if servo is not None else None,
        frame_source=source_label,
        error=servo_error,
    )

    server = None
    if args.status_port > 0:
        server, _ = start_status_server(state, args.status_port)
        print(f"[GestureServo] Status/control API live on http://127.0.0.1:{args.status_port}/status", flush=True)

    mapper = gs.GestureServoMapper(open_angle=args.open_angle, close_angle=args.close_angle)
    stabilizer = gs.GestureStabilizer(window=args.window)

    stop_event = threading.Event()

    def _handle_stop(_signum: int, _frame: Any) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_stop)
    signal.signal(signal.SIGTERM, _handle_stop)

    cap = None
    if args.camera is not None:
        import cv2

        cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            raise RuntimeError(f"Could not open webcam index {args.camera}.")
        print(f"[GestureServo] Reading directly from camera {args.camera}.", flush=True)
    else:
        print(f"[GestureServo] Subscribing to Astra Pro RGB frames at {args.rgb_url}...", flush=True)

    interval = 1.0 / max(0.5, float(args.fps))
    nav_base_url = debugger_base_url(args.rgb_url, args.debugger_url)
    last_return_ts = -1e9
    last_reconnect_ts = time.monotonic()
    frames = 0

    def _send_servo_angle(angle: int) -> None:
        nonlocal servo
        if servo is None:
            return
        try:
            with state.lock:
                servo.set_angle(angle)
        except Exception as exc:
            print(f"[GestureServo] Warning: Arduino serial write failed ({exc}); will auto-reconnect.", flush=True)
            try:
                servo.close()
            except Exception:
                pass
            servo = None
            state.set_servo(None, error=f"Arduino disconnected: {exc}")

    try:
        while not stop_event.is_set():
            t0 = time.monotonic()
            if servo is None and not args.dry_run and (t0 - last_reconnect_ts >= 5.0):
                last_reconnect_ts = t0
                new_servo, new_err = _try_connect_servo(quiet=True)
                if new_servo is not None:
                    servo = new_servo
                    state.set_servo(servo, port=servo.port, error=None)
                elif new_err:
                    state.update(error=new_err)
            if cap is not None:
                import cv2

                ok, bgr = cap.read()
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB) if ok else None
            else:
                rgb = fetch_rgb_frame(args.rgb_url, timeout=1.0)

            if rgb is None:
                state.update(hand_status="Waiting for Astra RGB stream...")
                stop_event.wait(0.4)
                continue

            frames += 1
            h_img, w_img = rgb.shape[:2]
            joint_hint = "unknown"
            joint_verified = False
            mp_reason = ""
            validation_status = "idle"
            yolo_gesture = None
            yolo_conf = 0.0
            norm_box = None
            norm_landmarks = None
            hand_status = "full frame"
            strict_mp = not args.no_strict_mediapipe

            if hand_gate is not None:
                crop_image, box, landmarks, _legacy_hint, reason = hand_gate.detect_and_crop(rgb)
                if box is not None and w_img > 0 and h_img > 0:
                    norm_box = [
                        round(box[0] / w_img, 4),
                        round(box[1] / h_img, 4),
                        round(box[2] / w_img, 4),
                        round(box[3] / h_img, 4),
                    ]
                if landmarks and len(landmarks) == 21:
                    norm_landmarks = [[round(float(p.x), 4), round(float(p.y), 4)] for p in landmarks]

                if crop_image is None:
                    raw_gesture, conf, scores = None, 0.0, {}
                    hand_status = reason or "No hand detected"
                    validation_status = "no_hand"
                    mp_reason = hand_status
                else:
                    yolo_gesture, yolo_conf, scores = classifier.predict(crop_image, confidence=args.confidence)
                    raw_gesture, conf, joint_hint, joint_verified, validation_status, mp_reason = (
                        validate_gesture_with_mediapipe(
                            yolo_gesture,
                            yolo_conf,
                            scores,
                            landmarks,
                            w_img,
                            h_img,
                            classifier.classes,
                            strict=strict_mp,
                        )
                    )
                    if joint_verified:
                        hand_status = f"MP verified ({joint_hint}: {mp_reason})"
                    elif validation_status == "rejected":
                        hand_status = f"MP rejected ({mp_reason})"
                    else:
                        hand_status = f"hand tracked ({mp_reason})"
            else:
                yolo_gesture, yolo_conf, scores = classifier.predict(Image.fromarray(rgb), confidence=args.confidence)
                raw_gesture, conf = yolo_gesture, yolo_conf
                validation_status = "unverified"
                mp_reason = "MediaPipe disabled"

            stable_gesture = stabilizer.update(raw_gesture)
            if stable_gesture in ("ok", "like", "thumbs_up"):
                _send_servo_angle(args.close_angle)
                now_mono = time.monotonic()
                if now_mono - last_return_ts >= max(1.0, float(args.return_cooldown)):
                    last_return_ts = now_mono
                    ok_ret, action_name, ret_msg = trigger_gesture_done(nav_base_url, gesture=stable_gesture)
                    print(f"[GestureServo] {stable_gesture.upper()} detected -> {action_name}: {ret_msg}", flush=True)
                    state.update(
                        last_action=action_name,
                        return_to_base_status=ret_msg,
                        error=None if ok_ret else ret_msg,
                    )
            else:
                target = mapper.target_angle(stable_gesture)
                if target is not None:
                    _send_servo_angle(target)

            state.update(
                raw_gesture=raw_gesture,
                stable_gesture=stable_gesture,
                yolo_gesture=yolo_gesture,
                yolo_confidence=round(float(yolo_conf), 3),
                confidence=round(float(conf), 3),
                joint_hint=joint_hint,
                joint_verified=joint_verified,
                mediapipe_enabled=hand_gate is not None,
                mediapipe_strict=strict_mp,
                mediapipe_reason=mp_reason,
                validation_status=validation_status,
                hand_box=norm_box,
                hand_landmarks=norm_landmarks,
                hand_status=hand_status,
                angle=servo.current_angle if servo is not None else None,
                frames_processed=frames,
            )

            elapsed = time.monotonic() - t0
            if elapsed < interval:
                stop_event.wait(interval - elapsed)
    finally:
        state.update(running=False)
        if cap is not None:
            cap.release()
        if hand_gate is not None:
            hand_gate.close()
        if servo is not None:
            try:
                servo.set_angle(args.close_angle)
            finally:
                servo.close()
        if server is not None:
            server.shutdown()
            server.server_close()
        print("[GestureServo] Shutdown complete.", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
