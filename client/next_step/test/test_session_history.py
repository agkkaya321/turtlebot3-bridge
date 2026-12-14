"""Unit tests for SessionHistory statistics, serialization, and local storage."""

import io
from pathlib import Path
import tempfile
import unittest
from contextlib import redirect_stdout

from next_step.session.history import SessionHistory, classify_step_precision
from next_step.session.storage import (
    build_dashboard_payload,
    clear_live_session,
    load_live_session,
    load_sessions,
    preview_sessions,
    save_session,
    write_live_session,
)


class SessionHistoryTests(unittest.TestCase):
    def test_empty_session_summary(self):
        now = [10.0]
        history = SessionHistory(clock=lambda: now[0])
        now[0] = 14.5

        self.assertEqual(history.step_count, 0)
        self.assertEqual(history.total_distance_m, 0.0)
        self.assertIsNone(history.average_error_m)
        self.assertIsNone(history.average_step_precision_pct)
        self.assertEqual(history.step_precision_counts, {"Perfect": 0, "Good": 0, "OK": 0})
        self.assertIsNone(history.average_posture_score)
        self.assertEqual(history.posture_sample_count, 0)
        self.assertIsNone(history.average_step_time_s)
        self.assertAlmostEqual(history.elapsed_s, 4.5)

        summary = history.format_summary()
        self.assertIn("Steps completed : 0", summary)
        self.assertIn("Distance walked : 0.00 m", summary)
        self.assertIn("Laser accuracy  : N/A", summary)
        self.assertIn("Step precision  : N/A", summary)
        self.assertIn("Posture score   : N/A", summary)
        self.assertIn("Avg step time   : N/A", summary)
        self.assertIn("Session duration: 4.5 s", summary)

    def test_precision_sub_ellipse_boundaries_and_no_missed_tier(self):
        self.assertEqual(classify_step_precision(0.0), ("Perfect", 100.0))
        self.assertEqual(classify_step_precision(1.0 / 3.0), ("Perfect", 100.0))
        self.assertEqual(classify_step_precision(1.0 / 3.0 + 1e-6), ("Good", 75.0))
        self.assertEqual(classify_step_precision(2.0 / 3.0), ("Good", 75.0))
        self.assertEqual(classify_step_precision(2.0 / 3.0 + 1e-6), ("OK", 50.0))
        self.assertEqual(classify_step_precision(1.0), ("OK", 50.0))
        # Confirmed steps cannot be missed even with floating-point rounding at the outer edge.
        self.assertEqual(classify_step_precision(1.0 + 1e-9), ("OK", 50.0))

        for bad in (-0.01, float("nan"), float("inf"), True):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                classify_step_precision(bad)

    def test_records_steps_precision_and_posture_scores(self):
        now = [100.0]
        history = SessionHistory(clock=lambda: now[0])

        s1 = history.record_step(
            foot="left", step_number=1, gather=False, distance_m=0.25, error_m=0.02,
            duration_s=1.5, normalized_distance=0.15,
        )
        s2 = history.record_step(
            foot="right", step_number=2, gather=False, distance_m=0.25, error_m=0.06,
            duration_s=2.5, normalized_distance=0.50,
        )
        s3 = history.record_step(
            foot="left", step_number=3, gather=False, distance_m=0.25, error_m=0.04,
            duration_s=2.0, normalized_distance=0.30,
        )
        s4 = history.record_step(
            foot="right", step_number=4, gather=True, distance_m=0.0, error_m=0.08,
            duration_s=2.0, normalized_distance=0.85,
        )
        history.record_posture_score(90)
        history.record_posture_score(80)
        history.record_posture_score(85)
        now[0] = 112.0

        self.assertEqual((s1.precision_tier, s1.precision_score_pct), ("Perfect", 100.0))
        self.assertEqual((s2.precision_tier, s2.precision_score_pct), ("Good", 75.0))
        self.assertEqual((s3.precision_tier, s3.precision_score_pct), ("Perfect", 100.0))
        self.assertEqual((s4.precision_tier, s4.precision_score_pct), ("OK", 50.0))

        self.assertEqual(history.step_count, 4)
        self.assertAlmostEqual(history.total_distance_m, 0.75)
        self.assertAlmostEqual(history.average_error_m, 0.05)
        self.assertEqual(history.step_precision_counts, {"Perfect": 2, "Good": 1, "OK": 1})
        self.assertAlmostEqual(history.average_step_precision_pct, 81.25)
        self.assertEqual(history.posture_sample_count, 3)
        self.assertAlmostEqual(history.average_posture_score, 85.0)
        self.assertAlmostEqual(history.average_step_time_s, 2.0)
        self.assertAlmostEqual(history.elapsed_s, 12.0)

        buffer = io.StringIO()
        with redirect_stdout(buffer):
            history.print_summary()
        output = buffer.getvalue()
        self.assertIn("Steps completed : 4", output)
        self.assertIn("Distance walked : 0.75 m", output)
        self.assertIn("Laser accuracy  : 5.0 cm avg offset (min 2.0 cm, max 8.0 cm)", output)
        self.assertIn("Step precision  : 81.2% (2 Perfect, 1 Good, 1 OK)", output)
        self.assertIn("Posture score   : 85.0/100 (3 samples)", output)
        self.assertIn("Avg step time   : 2.00 s", output)
        self.assertIn("Session duration: 12.0 s", output)

    def test_posture_score_validation_and_singular_sample_label(self):
        history = SessionHistory(clock=lambda: 0.0)
        for bad in (-1, 100.1, float("nan"), float("inf"), False):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                history.record_posture_score(bad)

        history.record_posture_score(72.5)
        self.assertEqual(history.posture_sample_count, 1)
        self.assertAlmostEqual(history.average_posture_score, 72.5)
        self.assertIn("Posture score   : 72.5/100 (1 sample)", history.format_summary())

    def test_record_step_without_normalized_distance_leaves_precision_na(self):
        history = SessionHistory(clock=lambda: 0.0)
        record = history.record_step(
            foot="left", step_number=1, gather=False, distance_m=0.25, error_m=0.03, duration_s=1.0,
        )
        self.assertIsNone(record.normalized_distance)
        self.assertIsNone(record.precision_tier)
        self.assertIsNone(record.precision_score_pct)
        self.assertIsNone(history.average_step_precision_pct)
        self.assertIn("Step precision  : N/A", history.format_summary())


class SessionStorageTests(unittest.TestCase):
    def test_save_load_and_aggregate_multiple_sessions_with_live(self):
        with tempfile.TemporaryDirectory() as tmp:
            sessions_path = Path(tmp) / "sessions.json"
            live_path = Path(tmp) / "live_session.json"

            # Empty session is not saved.
            empty = SessionHistory(clock=lambda: 0.0, session_id="empty")
            self.assertIsNone(save_session(empty, path=sessions_path))
            self.assertEqual(load_sessions(sessions_path), [])

            # Session 1: 2 steps (Perfect + Good), 2 posture samples (80, 90).
            t1 = [0.0]
            h1 = SessionHistory(clock=lambda: t1[0], session_id="s1", started_at_iso="2026-12-14T09:00:00+00:00")
            h1.record_step(foot="left", step_number=1, gather=False, distance_m=0.25,
                           error_m=0.02, duration_s=1.5, normalized_distance=0.20)
            h1.record_step(foot="right", step_number=2, gather=False, distance_m=0.25,
                           error_m=0.06, duration_s=2.0, normalized_distance=0.50)
            h1.record_posture_score(80)
            h1.record_posture_score(90)
            t1[0] = 10.0
            save_session(h1, path=sessions_path)

            # Live session: 1 OK step (50%), 1 posture sample (100).
            t2 = [100.0]
            events = []
            h_live = SessionHistory(
                clock=lambda: t2[0],
                session_id="live-1",
                started_at_iso="2026-12-14T10:00:00+00:00",
                on_change=lambda hist: events.append(hist.step_count),
            )
            h_live.record_step(foot="left", step_number=1, gather=False, distance_m=0.25,
                               error_m=0.10, duration_s=2.5, normalized_distance=0.80)
            h_live.record_posture_score(100)
            t2[0] = 105.0
            self.assertEqual(events, [1, 1])

            write_live_session(h_live, path=live_path, now=1000.0)
            self.assertIsNotNone(load_live_session(live_path, max_age_s=15.0, now=1010.0))
            self.assertIsNone(load_live_session(live_path, max_age_s=15.0, now=1020.0))

            payload = build_dashboard_payload(
                load_sessions(sessions_path),
                load_live_session(live_path, max_age_s=15.0, now=1005.0),
                now=1005.0,
            )
            self.assertTrue(payload["live_active"])
            self.assertEqual(len(payload["sessions"]), 2)
            self.assertEqual(payload["summary"]["total_sessions"], 2)
            self.assertEqual(payload["summary"]["total_steps"], 3)
            self.assertAlmostEqual(payload["summary"]["total_distance_m"], 0.75)
            self.assertEqual(payload["summary"]["overall_precision_counts"], {"Perfect": 1, "Good": 1, "OK": 1})
            # (100 + 75 + 50) / 3 = 75.0
            self.assertAlmostEqual(payload["summary"]["overall_precision_pct"], 75.0)
            # (80 + 90 + 100) / 3 = 90.0
            self.assertAlmostEqual(payload["summary"]["overall_posture_score"], 90.0)

            clear_live_session(path=live_path)
            self.assertIsNone(load_live_session(live_path))

    def test_preview_sessions_builds_valid_dashboard_payload(self):
        completed, live = preview_sessions()
        payload = build_dashboard_payload(completed, live, preview=True)
        self.assertTrue(payload["preview"])
        self.assertTrue(payload["live_active"])
        self.assertEqual(len(payload["sessions"]), len(completed) + 1)
        self.assertGreater(payload["summary"]["total_distance_m"], 0.0)
        self.assertIsNotNone(payload["summary"]["overall_precision_pct"])
        self.assertIsNotNone(payload["summary"]["overall_posture_score"])


if __name__ == "__main__":
    unittest.main()
