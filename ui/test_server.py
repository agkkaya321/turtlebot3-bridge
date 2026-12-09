"""Vérifie l'isolation du mode aperçu et la distribution des ressources locales."""
import json
import sys
import unittest
from unittest.mock import Mock, patch

with patch.object(sys, 'argv', ['server.py']):
    import server


class PreviewTests(unittest.TestCase):
    def test_servo_poll_logs_only_channels_with_changed_status(self):
        state = {"connecte": True, "init": [85, 103],
                 "a": {"p": 85, "c": 85, "ok": True}, "b": {"p": 103, "c": 103, "ok": True}}
        with patch.dict(server.LAST_SERVO_STATUS, clear=True), patch("builtins.print") as output:
            server.log_servo_status(json.dumps(state))
            self.assertEqual(output.call_count, 2)
            output.reset_mock()
            state["a"].update(c=86, ok=False)
            server.log_servo_status(json.dumps(state))
            state["a"]["p"] = 85.5
            server.log_servo_status(json.dumps(state))
            state["a"].update(p=86, ok=True)
            server.log_servo_status(json.dumps(state))
            server.log_servo_status(json.dumps(state))
            self.assertEqual([call.args[0] for call in output.call_args_list], [
                "ESP servo A (vertical): moving, reported 85 deg, target 86 deg, saved home 85 deg.",
                "ESP servo A (vertical): at target, reported 86 deg, target 86 deg, saved home 85 deg.",
            ])

    def request(self, method, path):
        handler = object.__new__(server.Handler)
        handler.path = path
        handler.send = Mock()
        handler.proxy = Mock(side_effect=AssertionError('Accès au bridge interdit'))
        handler.camera_frame = Mock(side_effect=AssertionError('Accès caméra interdit'))
        with patch.object(server.ARGS, 'preview', True), patch.object(
                server, 'robot_ctl', side_effect=AssertionError('Accès SSH interdit')):
            getattr(handler, 'do_' + method)()
        return handler.send.call_args.args

    def test_preview_blocks_robot_reads_and_actions(self):
        for path in ['/api/status', '/api/telemetry', '/api/camera/frame', '/api/servo',
                     '/local/log', '/local/check']:
            with self.subTest(path=path):
                self.assertEqual(self.request('GET', path)[0], 503)
        for path in ['/api/velocity', '/api/stop', '/api/servo', '/api/servo/init', '/local/restart',
                     '/local/start', '/local/stop', '/local/posture', '/local/calibration']:
            with self.subTest(path=path):
                self.assertEqual(self.request('POST', path)[0], 403)

    def test_preview_serves_ui_and_reports_mode(self):
        self.assertEqual(self.request('GET', '/')[0], 200)
        self.assertTrue(self.request('GET', '/local/info')[1]['preview'])
        self.assertFalse(self.request('GET', '/local/posture')[1]['active'])

    def test_local_assets_are_confined_to_asset_directory(self):
        for path in ['/assets/hyperluv.css', '/assets/fonts/anton.ttf']:
            with self.subTest(path=path):
                self.assertEqual(self.request('GET', path)[0], 200)
        for path in ['/assets/../server.py', '/assets/../../AGENTS.md',
                     '/assets/missing.css', '/assets/fonts']:
            with self.subTest(path=path):
                self.assertEqual(self.request('GET', path)[0], 404)


class ClosedClientTests(unittest.TestCase):
    def test_client_gone_is_not_an_error(self):
        handler = object.__new__(server.Handler)
        handler.request_version = 'HTTP/1.1'
        handler.requestline = 'GET /api/camera/frame HTTP/1.1'
        handler.command = 'GET'
        handler.client_address = ('127.0.0.1', 0)
        handler.close_connection = False
        handler.wfile = Mock()
        handler.wfile.write.side_effect = BrokenPipeError(32, 'Broken pipe')
        handler.send(200, b'jpeg', 'image/jpeg')
        self.assertTrue(handler.close_connection)


if __name__ == '__main__':
    unittest.main()
