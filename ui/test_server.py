"""Vérifie l'isolation du mode aperçu et la distribution des ressources locales."""
import sys
import unittest
from unittest.mock import Mock, patch

with patch.object(sys, 'argv', ['server.py']):
    import server


class PreviewTests(unittest.TestCase):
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
