"""Unit tests for the MediaPipe + YOLO gesture-servo integration in the Pi 5 stack."""

import json
import threading
from types import SimpleNamespace
import unittest
from urllib.request import Request, urlopen
from http.server import ThreadingHTTPServer

from scripts import pi5_gesture_servo as gesture_mod
from scripts import pi5_web_debugger as debugger_mod


class FakeServo:
    def __init__(self):
        self.port = "/dev/ttyUSB2"
        self.current_angle = 0
        self.commands = []

    def set_angle(self, angle: int, force: bool = False) -> bool:
        clamped = max(0, min(180, int(angle)))
        if not force and self.current_angle == clamped:
            return False
        self.current_angle = clamped
        self.commands.append(clamped)
        return True


class GestureServoStackTests(unittest.TestCase):
    def test_port_detection_excludes_lidar_and_esp32_ports(self):
        ports = [
            SimpleNamespace(device="/dev/ttyUSB0", description="CP2102 LiDAR", manufacturer="Silicon Labs", vid=0x10C4),
            SimpleNamespace(device="/dev/ttyUSB1", description="CP2102 Left ESP32", manufacturer="Silicon Labs", vid=0x10C4),
            SimpleNamespace(device="/dev/ttyUSB2", description="USB Serial", manufacturer="1a86", vid=0x1A86),
        ]
        found = gesture_mod.detect_arduino_port_excluding(
            excluded_ports=["/dev/ttyUSB0", "/dev/ttyUSB1"],
            ports=ports,
        )
        self.assertEqual(found, "/dev/ttyUSB2")

        # If the CH340 itself is excluded, do not touch the remaining CP2102 ports.
        none_found = gesture_mod.detect_arduino_port_excluding(
            excluded_ports=["/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyUSB2"],
            ports=ports,
        )
        self.assertIsNone(none_found)

    def test_status_server_and_web_debugger_proxy(self):
        fake_servo = FakeServo()
        gstate = gesture_mod.GestureState(fake_servo, open_angle=60, close_angle=0)
        gstate.update(connected=True, port=fake_servo.port, angle=0, stable_gesture="like", hand_status="hand OK")
        gserver, gthread = gesture_mod.start_status_server(gstate, 0)
        gesture_url = f"http://127.0.0.1:{gserver.server_port}"

        class FakeDebuggerState:
            token = "tok-123"
            returned_to_base = None
            def snapshot(self):
                return {"armed": False}
            def return_to_base(self, seconds=45.0):
                self.returned_to_base = float(seconds)

        old_url = debugger_mod.GESTURE_SERVICE_URL
        debugger_mod.GESTURE_SERVICE_URL = gesture_url
        # Also patch default argument used by handler via wrapper
        orig_fetch = debugger_mod.fetch_gesture_status
        orig_send = debugger_mod.send_lid_command
        debugger_mod.fetch_gesture_status = lambda: orig_fetch(base_url=gesture_url)
        debugger_mod.send_lid_command = lambda action=None, angle=None: orig_send(
            action=action, angle=angle, base_url=gesture_url
        )

        fake_debugger = FakeDebuggerState()
        dserver = ThreadingHTTPServer(("127.0.0.1", 0), debugger_mod.handler_for(fake_debugger))
        dthread = threading.Thread(target=dserver.serve_forever, daemon=True)
        dthread.start()
        daddr = f"http://127.0.0.1:{dserver.server_port}"
        try:
            with urlopen(f"{daddr}/api/gesture") as reply:
                payload = json.load(reply)
            self.assertTrue(payload["available"])
            self.assertTrue(payload["connected"])
            self.assertEqual(payload["angle"], 0)
            self.assertEqual(payload["stable_gesture"], "like")

            headers = {
                "Content-Type": "application/json",
                "X-Kenny-Token": "tok-123",
                "Origin": daddr,
            }
            with urlopen(Request(f"{daddr}/api/lid", data=b'{"action":"open"}', headers=headers)) as reply:
                res = json.load(reply)
            self.assertTrue(res["ok"])
            self.assertEqual(res["angle"], 60)
            self.assertEqual(fake_servo.commands, [60])

            with urlopen(Request(f"{daddr}/api/lid", data=b'{"action":"close"}', headers=headers)) as reply:
                res = json.load(reply)
            self.assertTrue(res["ok"])
            self.assertEqual(res["angle"], 0)
            self.assertEqual(fake_servo.commands, [60, 0])

            ok_ret, msg = gesture_mod.trigger_return_to_base(daddr, seconds=40.0)
            self.assertTrue(ok_ret, msg)
            self.assertEqual(fake_debugger.returned_to_base, 40.0)
        finally:
            dserver.shutdown()
            dserver.server_close()
            dthread.join(timeout=2)
            gserver.shutdown()
            gserver.server_close()
            gthread.join(timeout=2)
            debugger_mod.GESTURE_SERVICE_URL = old_url
            debugger_mod.fetch_gesture_status = orig_fetch
            debugger_mod.send_lid_command = orig_send


if __name__ == "__main__":
    unittest.main()
