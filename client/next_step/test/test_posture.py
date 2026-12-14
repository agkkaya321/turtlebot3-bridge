"""Test continuous acquisition, presence, and lifecycle without a robot."""

from email.message import Message
import base64
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import subprocess
import sys
import threading
import unittest
from unittest.mock import Mock, patch

from robot import BridgeClient
from next_step.main import Main
from next_step.posture_analysis.decode_live_stream import LiveStreamDecoder
from next_step.posture_analysis.posture_detector import PosePresence, PostureDetector
from next_step.finite_state_machine.states.posture_checking_state import PostureCheckingState


class PresenceTests(unittest.TestCase):
    def test_no_deadline_when_waiting_for_first_result(self):
        presence = PosePresence()
        self.assertEqual(presence.status(3600), {"present": False, "fresh": False})

    def test_presence_can_return_after_a_long_absence(self):
        presence = PosePresence()
        presence.observe(True, 109)
        presence.observe(False, 110)
        self.assertFalse(presence.status(3600)["present"])
        presence.observe(True, 3600)
        self.assertEqual(presence.status(3601), {"present": True, "fresh": True})

    def test_stale_result_and_out_of_order_callback_do_not_restore_presence(self):
        presence = PosePresence()
        presence.observe(True, 101)
        presence.observe(False, 102)
        presence.observe(True, 100.5)
        self.assertFalse(presence.status(103)["present"])
        self.assertFalse(presence.status(106)["fresh"])

    def test_frozen_positive_result_expires(self):
        presence = PosePresence()
        presence.observe(True, 101)
        self.assertFalse(presence.status(105)["present"])


class NativeLogTests(unittest.TestCase):
    def test_native_diagnostics_are_filtered_but_errors_and_stderr_are_restored(self):
        code = '''
import os
from next_step.posture_analysis.native_logs import NativeLogFilter
logs = NativeLogFilter()
logs.start()
os.write(2, b"I0000 00:00:123456.123456 123 gl_context.cc:407] INFO atypical format\\n")
os.write(2, b"I0000 00:00:00.123456 123 gl_context.cc:407] GL version\\n")
os.write(2, b"W0000 00:00:00.123456 123 inference_feedback_manager.cc:121] feedback\\n")
os.write(2, b"INFO: Created TensorFlow Lite XNNPACK delegate for CPU.\\n")
os.write(2, b"[ WARN:0@0.001] global cap.cpp debug\\n")
os.write(2, b"E0000 00:00:00.123456 123 graph.cc:1] native failure\\n")
os.write(2, b"Stop not confirmed: robot disconnected\\n")
logs.close()
logs.close()
os.write(2, b"stderr restored\\n")
'''
        result = subprocess.run([sys.executable, "-B", "-c", code],
                                cwd=Path(__file__).resolve().parents[2],
                                capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn(b"GL version", result.stderr)
        self.assertNotIn(b"atypical format", result.stderr)
        self.assertNotIn(b"feedback", result.stderr)
        self.assertNotIn(b"TensorFlow", result.stderr)
        self.assertNotIn(b"cap.cpp", result.stderr)
        self.assertIn(b"native failure", result.stderr)
        self.assertIn(b"robot disconnected", result.stderr)
        self.assertIn(b"stderr restored", result.stderr)


class CameraTransportTests(unittest.TestCase):
    def response(self, status=200, kind="image/jpeg"):
        response = Mock(status=status)
        response.headers = Message()
        response.headers["Content-Type"] = kind
        response.headers["X-Frame-Seq"] = "42"
        response.read.return_value = b"jpeg"
        response.__enter__ = Mock(return_value=response)
        response.__exit__ = Mock(return_value=False)
        return response

    def test_camera_route_returns_bytes_and_sequence(self):
        bridge = BridgeClient("http://localhost:9876")
        bridge._http = Mock()
        bridge._http.open.return_value = self.response()
        self.assertEqual(bridge.camera_frame(41), (b"jpeg", 42))
        bridge._http.open.assert_called_once_with("http://localhost:9876/camera/frame?after=41", timeout=4.0)

    def test_no_frame_is_not_decoded(self):
        bridge = BridgeClient()
        bridge._http = Mock()
        response = self.response(status=204)
        bridge._http.open.return_value = response
        self.assertIsNone(bridge.camera_frame())
        response.read.assert_not_called()

    def test_wrong_content_type_is_rejected(self):
        bridge = BridgeClient()
        bridge._http = Mock()
        bridge._http.open.return_value = self.response(kind="application/json")
        with self.assertRaises(ValueError):
            bridge.camera_frame()


@unittest.skipUnless(importlib.util.find_spec("cv2"), "Optional OpenCV dependency is not installed")
class DecoderTests(unittest.TestCase):
    def test_real_jpeg_decoding_rgb_conversion_and_monotone_timestamps(self):
        import cv2
        import numpy as np
        decoder = LiveStreamDecoder()
        source = np.full((8, 12, 3), (15, 30, 240), dtype=np.uint8)
        ok, jpeg = cv2.imencode(".jpg", source)
        self.assertTrue(ok)
        decoder.bridge = Mock()
        decoder.bridge.camera_frame.side_effect = [(jpeg.tobytes(), 4), (jpeg.tobytes(), 5), None]
        with patch("time.monotonic_ns", return_value=1_000_000):
            first, stamp1 = decoder.get_image()
            second, stamp2 = decoder.get_image()
        self.assertEqual(first.shape, (8, 12, 3))
        self.assertGreater(stamp2, stamp1)
        rgb = decoder.bgr_to_rgb(second)
        np.testing.assert_array_equal(rgb[:, :, 0], second[:, :, 2])
        np.testing.assert_array_equal(rgb[:, :, 2], second[:, :, 0])
        self.assertIsNone(decoder.get_image())
        self.assertEqual(decoder.frame_nb, 0)

    def test_bad_jpeg_is_rejected(self):
        decoder = LiveStreamDecoder()
        decoder.bridge = Mock()
        decoder.bridge.camera_frame.return_value = (b"not jpeg", 1)
        with self.assertRaises(ValueError):
            decoder.get_image()


@unittest.skipUnless(importlib.util.find_spec("cv2"), "Optional OpenCV dependency is not installed")
class CallbackTests(unittest.TestCase):
    def test_detected_landmarks_and_the_matching_image_reach_the_ui(self):
        import cv2
        import numpy as np

        detector = PostureDetector("http://localhost:9999")
        detector.cv2 = cv2
        detector.ui = Mock()
        detector._presence = PosePresence()
        rgb = np.full((24, 32, 3), (240, 30, 15), dtype=np.uint8)
        output_image = Mock()
        output_image.numpy_view.return_value = rgb
        pose = [SimpleNamespace(x=i / 40, y=i / 50, visibility=0.9) for i in range(33)]
        # Keep low-visibility landmarks unchanged; drawing decides which to show.
        pose[-1].visibility = 0.1

        detector._on_result(SimpleNamespace(pose_landmarks=[pose]), output_image, 1234000)
        detector._publish()

        path, packet = detector.ui._post.call_args.args
        self.assertEqual(path, "/local/posture")
        self.assertEqual(packet["timestamp_ms"], 1234000)
        self.assertEqual(len(packet["poses"]), 1)
        self.assertEqual(len(packet["poses"][0]), 33)
        self.assertEqual(packet["poses"][0][11], {"x": 11 / 40, "y": 11 / 50, "visibility": 0.9})
        self.assertEqual(packet["poses"][0][-1]["visibility"], 0.1)
        jpeg = np.frombuffer(base64.b64decode(packet["image"]), dtype=np.uint8)
        decoded = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape, rgb.shape)
        np.testing.assert_allclose(decoded[0, 0], (15, 30, 240), atol=3)
        with patch("time.monotonic", return_value=1234.1):
            self.assertAlmostEqual(detector.status()["posture_score"], 0.06)
            self.assertTrue(detector.status()["present"])
            stamp, torso = detector.torso_observation(max_age=0.5)
            self.assertEqual(stamp, 1234)
            self.assertEqual(torso, tuple((i / 40, i / 50) for i in (11, 12, 23, 24)))
        with patch("time.monotonic", return_value=1234.6):
            self.assertIsNone(detector.torso_observation(max_age=0.5))

        # An empty result removes the old points instead of keeping a stale pose.
        detector._on_result(SimpleNamespace(pose_landmarks=[]), output_image, 1234100)
        detector._publish()
        self.assertEqual(detector.ui._post.call_args.args[1]["poses"], [])
        with patch("time.monotonic", return_value=1234.2):
            self.assertEqual(detector.status(), {"present": False, "fresh": True, "error": None, "posture_score": None})
            self.assertIsNone(detector.torso_observation(max_age=0.5))


@patch("builtins.print")
class PostureStateTests(unittest.TestCase):
    def test_state_keeps_waiting_without_finishing_or_repeating_absence_message(self, output):
        robot = Main()
        robot.forward(.05)
        state = PostureCheckingState(robot)
        with patch("next_step.finite_state_machine.states.posture_checking_state.PostureDetector") as factory, patch(
                "next_step.finite_state_machine.states.posture_checking_state.monotonic", return_value=0) as clock:
            detector = factory.return_value
            detector.status.return_value = {"present": False, "fresh": True, "error": None}
            state.enter()
            output.assert_called_once_with("Entering state: posture_checking", flush=True)
            output.reset_mock()
            self.assertEqual(robot.command, (0, 0))
            state.loop()
            self.assertFalse(robot._finished)
            output.assert_called_once()
            self.assertIn("No pose detected", output.call_args.args[0])
            for _ in range(600):
                state.loop()
            self.assertFalse(robot._finished)
            output.assert_called_once()
            detector.status.return_value.update(present=True)
            clock.return_value = 1
            state.loop()
            clock.return_value = 2.1
            state.loop()
            detector.status.return_value.update(present=False)
            clock.return_value = 2.2
            state.loop()
            clock.return_value = 3.3
            state.loop()
            self.assertEqual(output.call_count, 3)
            self.assertIn("Pose detected", output.call_args_list[1].args[0])
            state.exit()
            detector.close.assert_called_once()

    def test_analysis_error_is_visible_even_with_a_recent_pose(self, output):
        state = PostureCheckingState(Main())
        state.detector = Mock()
        for present in (True, False):
            with self.subTest(present=present):
                state._last_message = None
                output.reset_mock()
                state.detector.status.return_value = {
                    "present": present, "fresh": True,
                    "error": "Posture analysis failed: could not encode image",
                }
                state.loop()
                state.loop()
                output.assert_called_once_with(
                    "Posture analysis failed: could not encode image", flush=True)

    def test_main_releases_state_on_keyboard_interrupt(self, _):
        robot = Main()
        robot.fsm = Mock()
        with patch("tb3.Robot.run", side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                robot.run()
        robot.fsm.close.assert_called_once()

    def test_brief_detection_flicker_does_not_repeat_absence_logs(self, output):
        state = PostureCheckingState(Main())
        state.detector = Mock()
        status = {"present": False, "fresh": True, "error": None}
        state.detector.status.return_value = status
        with patch("next_step.finite_state_machine.states.posture_checking_state.monotonic") as clock:
            for i in range(40):
                clock.return_value = i / 10
                status["present"] = bool(i % 2)
                state.loop()
        self.assertEqual(output.call_count, 1)

    def test_camera_test_starts_without_motor_readiness_or_telemetry(self, _):
        robot = Main()
        robot.bridge = Mock()
        original_loop = robot.loop
        def one_cycle():
            self.assertEqual(list(robot.fsm.states.values()), [robot.fsm.current_state])
            self.assertIsInstance(robot.fsm.current_state, PostureCheckingState)
            original_loop()
            robot.finish()
        with patch("next_step.finite_state_machine.states.posture_checking_state.PostureDetector") as factory, patch.object(
                robot, "loop", side_effect=one_cycle), patch("tb3.time.sleep"):
            factory.return_value.status.return_value = {"present": True, "fresh": True, "error": None}
            robot.camera_test()
        factory.return_value.start.assert_called_once()
        factory.return_value.close.assert_called_once()
        self.assertEqual(robot.bridge.mock_calls, [])
        self.assertFalse(robot.dry_run)
        self.assertFalse(robot._camera_only)

    def test_acquisition_worker_closes_landmarker_on_stop(self, _):
        detector = PostureDetector("http://localhost:9999")
        detector._landmarker = Mock()
        detector.ui = Mock()
        entered = threading.Event()

        def wait_frame():
            entered.set()
            detector._stop.wait(1)
            return None

        detector.stream.get_image = wait_frame
        detector._publisher = threading.Thread(target=detector._publish_loop)
        detector._publisher.start()
        detector._thread = threading.Thread(target=detector._run)
        detector._thread.start()
        self.assertTrue(entered.wait(1))
        detector.close()
        detector._landmarker.close.assert_called_once()
        detector.ui._post.assert_called_once_with("/local/posture", {"stopped": True}, timeout=0.5)

    def test_result_is_published_while_camera_waits_for_another_frame(self, _):
        detector = PostureDetector("http://localhost:9999")
        detector._landmarker = Mock()
        detector.ui = Mock()
        entered, published = threading.Event(), threading.Event()
        def wait_frame():
            entered.set()
            detector._stop.wait(2)
            return None
        def post(path, packet, **kwargs):
            if "poses" in packet:
                published.set()
        detector.ui._post.side_effect = post
        detector.stream.get_image = wait_frame
        detector._publisher = threading.Thread(target=detector._publish_loop)
        detector._thread = threading.Thread(target=detector._run)
        detector._publisher.start()
        detector._thread.start()
        try:
            self.assertTrue(entered.wait(1))
            # Simulate a completed callback while the next camera read is blocked.
            with detector._lock:
                detector._pending = {"timestamp_ms": 1, "image": "jpeg", "poses": [[{}] * 33]}
            detector._result_ready.set()
            self.assertTrue(published.wait(0.5), "Result waited for another camera response")
            self.assertFalse(detector._stop.is_set())
        finally:
            detector.close()
        self.assertEqual(detector.ui._post.call_args.args[1], {"stopped": True})

    def test_repeated_interrupt_does_not_abort_detector_cleanup(self, _):
        detector = PostureDetector("http://localhost:9999")
        worker = Mock()
        worker.is_alive.side_effect = [True, True, False, False]
        worker.join.side_effect = [KeyboardInterrupt, None]
        detector._thread = worker
        detector.close()
        self.assertEqual(worker.join.call_count, 2)
        self.assertIsNone(detector._thread)

    def test_posture_state_records_deduplicated_scores_to_session_history(self, _):
        # Uncalibrated mode: uses forward_lean_score and deduplicates repeated timestamps.
        robot = Main()
        state = PostureCheckingState(robot)
        state.detector = Mock()
        state.detector.status.return_value = {"present": True, "fresh": True, "error": None}
        upright = ((0.6, 0.3), (0.4, 0.3), (0.56, 0.6), (0.44, 0.6))  # 100
        leaned = ((0.6, 0.39), (0.4, 0.39), (0.56, 0.6), (0.44, 0.6))  # 70
        state.detector.torso_observation.side_effect = [
            (10.0, upright),
            (10.0, upright),  # Duplicate timestamp ignored.
            (10.5, leaned),
        ]
        state.loop()
        state.loop()
        state.loop()
        self.assertEqual(robot.session_history.posture_scores, [100.0, 70.0])
        self.assertAlmostEqual(robot.session_history.average_posture_score, 85.0)

        # Calibrated mode: uses score_against_upright_span and deduplicates repeated timestamps.
        cal_robot = Main()
        calibration = Mock()
        calibration.zero_confirmed = True
        calibration.reference = (((0.6, 0.3), (0.4, 0.3)), ((0.56, 0.6), (0.44, 0.6)))
        calibration.detect_user_on_camera.side_effect = [
            (20.0, upright),
            (20.0, upright),
            (20.5, leaned),
        ]
        cal_state = PostureCheckingState(cal_robot, calibration)
        cal_state.loop()
        cal_state.loop()
        cal_state.loop()
        self.assertEqual(cal_robot.session_history.posture_scores, [100.0, 70.0])
        self.assertAlmostEqual(cal_robot.session_history.average_posture_score, 85.0)


if __name__ == "__main__":
    unittest.main()
