"""Unit tests for the read-only NextStep Health UI server."""

from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

UI_DIR = Path(__file__).resolve().parent
CLIENT_DIR = UI_DIR.parent / "client"
for path in (UI_DIR, CLIENT_DIR):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import health_server
from next_step.session.history import SessionHistory
from next_step.session.storage import save_session, write_live_session


class HealthServerTests(unittest.TestCase):
    def _dispatch(self, handler_cls, method, path):
        handler = object.__new__(handler_cls)
        handler.path = path
        handler._send = Mock()
        getattr(handler, f"do_{method}")()
        return handler._send.call_args.args

    def test_serves_html_css_manifest_and_sessions_api_read_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            sessions_path = Path(tmp) / "sessions.json"
            live_path = Path(tmp) / "live_session.json"

            h1 = SessionHistory(clock=lambda: 0.0, session_id="saved-1")
            h1.record_step(foot="left", step_number=1, gather=False, distance_m=0.25,
                           error_m=0.02, duration_s=1.5, normalized_distance=0.1)
            h1.record_posture_score(88.0)
            save_session(h1, path=sessions_path)

            h_live = SessionHistory(clock=lambda: 0.0, session_id="live-1")
            h_live.record_step(foot="right", step_number=1, gather=False, distance_m=0.25,
                               error_m=0.05, duration_s=2.0, normalized_distance=0.72)
            write_live_session(h_live, path=live_path)

            handler_cls = health_server.make_handler(
                sessions_path=sessions_path,
                live_path=live_path,
                preview=False,
            )

            code, body, content_type = self._dispatch(handler_cls, "GET", "/")
            self.assertEqual(code, 200)
            self.assertIn("text/html", content_type)
            html = body.decode("utf-8")
            self.assertIn("NextStep Health", html)
            self.assertIn("Step Precision", html)

            code, body, content_type = self._dispatch(handler_cls, "GET", "/assets/health.css")
            self.assertEqual(code, 200)
            self.assertIn("prefers-color-scheme: dark", body.decode("utf-8"))

            code, manifest, _ = self._dispatch(handler_cls, "GET", "/manifest.webmanifest")
            self.assertEqual(code, 200)
            self.assertEqual(manifest["short_name"], "NextStep")

            code, data = self._dispatch(handler_cls, "GET", "/api/sessions")
            self.assertEqual(code, 200)
            self.assertTrue(data["live_active"])
            self.assertEqual(data["summary"]["total_sessions"], 2)
            self.assertEqual(data["summary"]["total_steps"], 2)
            self.assertAlmostEqual(data["summary"]["total_distance_m"], 0.5)
            self.assertAlmostEqual(data["summary"]["overall_precision_pct"], 87.5)
            self.assertAlmostEqual(data["summary"]["overall_posture_score"], 88.0)

            # Read-only enforcement: write HTTP methods must return 405.
            for method in ("POST", "PUT", "DELETE", "PATCH"):
                with self.subTest(method=method):
                    code, _ = self._dispatch(handler_cls, method, "/api/sessions")
                    self.assertEqual(code, 405)

            # Directory traversal blocked.
            for bad_path in ("/assets/../health_server.py", "/assets/../../AGENTS.md", "/assets/missing.css"):
                with self.subTest(path=bad_path):
                    code, _ = self._dispatch(handler_cls, "GET", bad_path)
                    self.assertEqual(code, 404)

    def test_preview_mode_returns_sample_sessions_and_live_data(self):
        handler_cls = health_server.make_handler(
            sessions_path=Path("/nonexistent/sessions.json"),
            live_path=Path("/nonexistent/live.json"),
            preview=True,
        )
        code, data = self._dispatch(handler_cls, "GET", "/api/sessions")
        self.assertEqual(code, 200)
        self.assertTrue(data["preview"])
        self.assertTrue(data["live_active"])
        self.assertGreaterEqual(data["summary"]["total_sessions"], 5)
        self.assertGreater(data["summary"]["total_distance_m"], 0.0)


if __name__ == "__main__":
    unittest.main()
