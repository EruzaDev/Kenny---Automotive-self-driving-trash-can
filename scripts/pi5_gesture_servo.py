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
            "confidence": 0.0,
            "joint_hint": "unknown",
            "joint_verified": False,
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

    def command_servo(self, angle: int, force: bool = False) -> int:
        clamped = max(0, min(180, int(angle)))
        with self.lock:
            if self.servo is None:
                raise RuntimeError("Arduino servo is not connected.")
            self.servo.set_angle(clamped, force=force)
            self.data["angle"] = self.servo.current_angle
            self.data["last_update"] = time.time()
            return self.servo.current_angle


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

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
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

    port = args.port
    if not port and not args.dry_run:
        port = detect_arduino_port_excluding(args.exclude_port)

    servo = None
    servo_error = None
    if args.dry_run:
        servo = gs.ServoController(dry_run=True)
        servo.connect()
        servo.set_angle(args.close_angle, force=True)
    elif port:
        candidate = gs.ServoController(port=port, baud=args.baud)
        try:
            candidate.connect()
            candidate.set_angle(args.close_angle, force=True)
            servo = candidate
        except Exception as exc:
            servo_error = str(exc)
            print(f"[GestureServo] Warning: Arduino unavailable on {port} ({exc}); continuing monitor-only.", flush=True)
    else:
        servo_error = "No Arduino Uno serial port found (excluding LiDAR/ESP32)."
        print(f"[GestureServo] Warning: {servo_error} Continuing monitor-only.", flush=True)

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
    frames = 0

    try:
        while not stop_event.is_set():
            t0 = time.monotonic()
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
            joint_hint = "unknown"
            joint_verified = False
            hand_status = "full frame"

            if hand_gate is not None:
                crop_image, _box, _landmarks, joint_hint, reason = hand_gate.detect_and_crop(rgb)
                if crop_image is None:
                    raw_gesture, conf, scores = None, 0.0, {}
                    hand_status = reason or "No hand detected"
                else:
                    raw_gesture, conf, scores = classifier.predict(crop_image, confidence=args.confidence)
                    raw_gesture, conf, joint_verified = gs.reconcile_gesture(
                        raw_gesture, conf, scores, joint_hint, classifier.classes
                    )
                    hand_status = f"hand OK (joint: {joint_hint})" if joint_verified else "hand OK"
            else:
                raw_gesture, conf, scores = classifier.predict(Image.fromarray(rgb), confidence=args.confidence)

            stable_gesture = stabilizer.update(raw_gesture)
            if stable_gesture == "ok":
                now_mono = time.monotonic()
                if now_mono - last_return_ts >= max(1.0, float(args.return_cooldown)):
                    last_return_ts = now_mono
                    if servo is not None:
                        with state.lock:
                            servo.set_angle(args.close_angle)
                    ok_ret, ret_msg = trigger_return_to_base(nav_base_url)
                    print(f"[GestureServo] OK detected -> Return to Base: {ret_msg}", flush=True)
                    state.update(last_action="return_to_base", return_to_base_status=ret_msg, error=None if ok_ret else ret_msg)
            else:
                target = mapper.target_angle(stable_gesture)
                if target is not None and servo is not None:
                    with state.lock:
                        servo.set_angle(target)

            state.update(
                raw_gesture=raw_gesture,
                stable_gesture=stable_gesture,
                confidence=round(float(conf), 3),
                joint_hint=joint_hint,
                joint_verified=joint_verified,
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
