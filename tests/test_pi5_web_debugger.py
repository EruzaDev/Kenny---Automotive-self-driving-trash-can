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
        # Near-horizontal full left/right snaps to a pure in-place turn.
        v_left, w_left = module.joystick_command(-0.95, 0.12, 120)
        self.assertEqual(v_left, 0.0)
        self.assertGreater(w_left, 0.0)
        v_right, w_right = module.joystick_command(0.95, -0.12, 120)
        self.assertEqual(v_right, 0.0)
        self.assertAlmostEqual(w_right, -w_left)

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
                         b'{"wheel_rpm":12,"pwm_limit":191}'):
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


if __name__ == "__main__":
    unittest.main()
