"""Servo client tests against a local fake bridge (HTTP), without ESP or robot."""
import json
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import tb3
from robot import BridgeClient, BridgeError


class FakeServoBridge(BaseHTTPRequestHandler):
    """Mimics the bridge /servo routes; state lives on the server object."""

    def log_message(self, *args):
        pass

    def _reply(self, code, body):
        data = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _state(self):
        server = self.server
        servo = {name: {"c": angle, "p": float(angle), "ok": True}
                 for name, angle in server.angles.items()}
        return dict(servo, init=list(server.init), connecte=True, port="/dev/esp32")

    def do_GET(self):
        if self.path != "/servo":
            return self._reply(404, {"error": "routes"})
        if not self.server.connected:
            return self._reply(503, {"error": "ESP servo not connected", "connecte": False,
                                     "port": None})
        self._reply(200, self._state())

    def do_POST(self):
        length = int(self.headers.get("Content-Length") or 0)
        body = json.loads(self.rfile.read(length) or b"{}")
        self.server.requests.append((self.path, body))
        if not self.server.connected:
            return self._reply(503, {"error": "ESP servo not connected", "connecte": False,
                                     "port": None})
        if self.path == "/servo":
            angles = {k: v for k, v in body.items() if k in ("a", "b")}
            if not angles or any(not 0 <= v <= 180 for v in angles.values()):
                return self._reply(400, {"error": "Servo a must be an integer between 0 and 180"})
            self.server.angles.update(angles)
        elif self.path == "/servo/init":
            self.server.angles.update(a=self.server.init[0], b=self.server.init[1])
        elif self.path == "/servo/init/save":
            self.server.init = [self.server.angles["a"], self.server.angles["b"]]
        else:
            return self._reply(404, {"error": "routes"})
        if body.get("attendre"):
            return self._reply(200, dict(self._state(), ok=True))
        self._reply(200, {"ok": True, "connecte": True, "port": "/dev/esp32"})


class ServoClientTests(unittest.TestCase):
    def setUp(self):
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), FakeServoBridge)
        self.server.angles = {"a": 90, "b": 90}
        self.server.init = [90, 90]
        self.server.connected = True
        self.server.requests = []
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.client = BridgeClient(f"http://127.0.0.1:{self.server.server_address[1]}")

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def test_state(self):
        state = self.client.servo()
        self.assertTrue(state["connecte"])
        self.assertEqual(state["a"]["c"], 90)

    def test_move_sends_only_given_angles(self):
        self.client.servo_bouger(a=120, attendre=False)
        final = self.client.servo_bouger(a=10, b=45)
        self.assertEqual(self.server.requests, [
            ("/servo", {"attendre": False, "a": 120}),
            ("/servo", {"attendre": True, "a": 10, "b": 45}),
        ])
        self.assertTrue(final["a"]["ok"])
        self.assertEqual(final["b"]["c"], 45)

    def test_invalid_angles(self):
        with self.assertRaises(ValueError):
            self.client.servo_bouger()
        for bad in (12.5, "90", True):
            with self.assertRaises(ValueError):
                self.client.servo_bouger(a=bad)
        with self.assertRaises(BridgeError) as caught:
            self.client.servo_bouger(a=181)
        self.assertEqual(caught.exception.code, 400)
        self.assertEqual(self.client.servo_bouger(b=30.0, attendre=False)["ok"], True)

    def test_init_and_save(self):
        self.client.servo_bouger(a=10, b=20)
        self.client.servo_init_save()
        self.assertEqual(self.server.init, [10, 20])
        self.client.servo_bouger(a=100, b=100)
        state = self.client.servo_init()
        self.assertEqual((state["a"]["c"], state["b"]["c"]), (10, 20))

    def test_missing_esp_raises_503(self):
        self.server.connected = False
        for call in (self.client.servo, lambda: self.client.servo_bouger(a=1),
                     self.client.servo_init, self.client.servo_init_save):
            with self.assertRaises(BridgeError) as caught:
                call()
            self.assertEqual(caught.exception.code, 503)


class FakeBridge:
    def __init__(self):
        self.calls = []

    def servo_bouger(self, a=None, b=None, attendre=True):
        self.calls.append(("bouger", a, b, attendre))
        return {"ok": True}

    def servo_init(self, attendre=True):
        self.calls.append(("init", attendre))
        return {"ok": True}


class Sweep(tb3.Robot):
    def loop(self):
        pass


class RobotServoTests(unittest.TestCase):
    def setUp(self):
        self.robot = Sweep()
        self.robot.bridge = FakeBridge()

    def test_setup_waits_and_loop_does_not(self):
        self.robot.servo_bouger(a=10)
        self.robot._in_loop = True
        self.robot.servo_bouger(a=20)
        self.assertEqual(self.robot.bridge.calls,
                         [("bouger", 10, None, True), ("bouger", 20, None, False)])

    def test_loop_sends_only_changed_angles(self):
        self.robot._in_loop = True
        for a, b in [(30, 60), (30, 60), (30, 90), (30, 90), (None, 90)]:
            self.robot.servo_bouger(a=a, b=b)
        self.assertEqual(self.robot.bridge.calls,
                         [("bouger", 30, 60, False), ("bouger", None, 90, False)])

    def test_failed_order_is_retried(self):
        self.robot._in_loop = True
        self.robot.bridge.servo_bouger = lambda *args, **kwargs: (_ for _ in ()).throw(
            BridgeError(503, "ESP servo not connected"))
        with self.assertRaises(BridgeError):
            self.robot.servo_bouger(a=45)
        self.robot.bridge = FakeBridge()
        self.robot.servo_bouger(a=45)
        self.assertEqual(self.robot.bridge.calls, [("bouger", 45, None, False)])

    def test_init_forgets_sent_angles(self):
        self.robot._in_loop = True
        self.robot.servo_bouger(a=45, b=45)
        self.robot.servo_init()
        self.robot.servo_bouger(a=45, b=45)
        self.assertEqual(self.robot.bridge.calls, [
            ("bouger", 45, 45, False), ("init", False), ("bouger", 45, 45, False)])


if __name__ == "__main__":
    unittest.main()
