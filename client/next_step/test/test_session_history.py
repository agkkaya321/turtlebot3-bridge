"""Unit tests for SessionHistory statistics and terminal summary formatting."""

import io
import unittest
from contextlib import redirect_stdout

from next_step.session_history import SessionHistory


class SessionHistoryTests(unittest.TestCase):
    def test_empty_session_summary(self):
        now = [10.0]
        history = SessionHistory(clock=lambda: now[0])
        now[0] = 14.5

        self.assertEqual(history.step_count, 0)
        self.assertEqual(history.total_distance_m, 0.0)
        self.assertIsNone(history.average_error_m)
        self.assertIsNone(history.average_step_time_s)
        self.assertAlmostEqual(history.elapsed_s, 4.5)

        summary = history.format_summary()
        self.assertIn("Steps completed : 0", summary)
        self.assertIn("Distance walked : 0.00 m", summary)
        self.assertIn("Laser accuracy  : N/A", summary)
        self.assertIn("Avg step time   : N/A", summary)
        self.assertIn("Session duration: 4.5 s", summary)

    def test_records_steps_and_computes_metrics(self):
        now = [100.0]
        history = SessionHistory(clock=lambda: now[0])

        history.record_step(foot="left", step_number=1, gather=False, distance_m=0.25, error_m=0.02, duration_s=1.5)
        history.record_step(foot="right", step_number=2, gather=False, distance_m=0.25, error_m=0.06, duration_s=2.5)
        history.record_step(foot="left", step_number=3, gather=False, distance_m=0.25, error_m=0.04, duration_s=2.0)
        history.record_step(foot="right", step_number=4, gather=True, distance_m=0.0, error_m=0.08, duration_s=2.0)
        now[0] = 112.0

        self.assertEqual(history.step_count, 4)
        self.assertAlmostEqual(history.total_distance_m, 0.75)
        self.assertAlmostEqual(history.average_error_m, 0.05)
        self.assertAlmostEqual(history.average_step_time_s, 2.0)
        self.assertAlmostEqual(history.elapsed_s, 12.0)

        buffer = io.StringIO()
        with redirect_stdout(buffer):
            history.print_summary()
        output = buffer.getvalue()
        self.assertIn("Steps completed : 4", output)
        self.assertIn("Distance walked : 0.75 m", output)
        self.assertIn("Laser accuracy  : 5.0 cm avg offset (min 2.0 cm, max 8.0 cm)", output)
        self.assertIn("Avg step time   : 2.00 s", output)
        self.assertIn("Session duration: 12.0 s", output)


if __name__ == "__main__":
    unittest.main()
