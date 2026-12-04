"""Run MediaPipe LIVE_STREAM on the Mac, acquiring and publishing outside the FSM loop."""

import base64
import json
import os
from pathlib import Path
import socket
import struct
import threading
import time

from robot import BridgeClient
from .decode_live_stream import LiveStreamDecoder
from .native_logs import NativeLogFilter
from .posture_score import compute_posture_score

DEFAULT_MODEL = Path(__file__).with_name("pose_landmarker_lite.task")


class PosePresence:
    """Track the latest observed presence."""

    def __init__(self):
        self.last_result = None
        self.present = False

    def observe(self, present, captured_at):
        # An older asynchronous result must not replace the latest one.
        if self.last_result is not None and captured_at <= self.last_result:
            return False

        self.last_result = captured_at
        self.present = bool(present)
        return True

    def status(self, now):
        fresh = self.last_result is not None and now - self.last_result < 3.0

        return {
            "present": self.present and fresh,
            "fresh": fresh,
        }


class PostureDetector:
    def __init__(self, bridge_url, ui_url="http://127.0.0.1:8080", model_path=None):
        self.mp = None
        self.cv2 = None

        self.stream = LiveStreamDecoder(bridge_url)
        self.ui = BridgeClient(ui_url)
        self.model_path = Path(model_path or os.environ.get("POSE_MODEL", DEFAULT_MODEL)).expanduser()

        self._lock = threading.Lock()
        self._stop = threading.Event()

        self._thread = None
        self._publisher = None
        self._result_ready = threading.Event()
        self._pending = None
        self._error = None
        self._score = None
        self._torso = None
        self._calibration_pending = None
        self._presence = None
        self._landmarker = None

        self._logs = NativeLogFilter()
        self._view_server = None
        self._view_thread = None

    def _request_camera_view(self):
        """Ask an already open local UI tab to show the camera view."""
        try:
            host, port = self.ui.url.rsplit(":", 1)
            if host not in ("http://127.0.0.1", "http://localhost"):
                return
            with socket.create_connection(("127.0.0.1", int(port)), timeout=0.5) as connection:
                connection.sendall(b"GET /local/camera-view HTTP/1.0\r\nHost: localhost\r\n\r\n")
                connection.recv(256)
        except (OSError, ValueError):
            pass  # The UI may not be running; posture analysis still works.

    def start(self):
        if not self.model_path.is_file():
            raise FileNotFoundError(
                f"MediaPipe model not found: {self.model_path}. "
                "See docs/POSTURE.md to install the model and dependencies."
            )

        # Starts the logger for debug purposes
        self._logs.start()

        # Try to launch the detector, if not successful, close the logger
        try:
            self._start_detector()
        except BaseException:
            self._logs.close()
            raise

    def _start_detector(self):
        # Import the libraries
        try:
            import cv2
            import mediapipe as mp
        except ImportError as error:
            raise RuntimeError("Install the dependencies from client/next_step/posture_analysis/requirements.txt") from error

        self.cv2, self.mp = cv2, mp
        self._stop.clear()
        self._result_ready.clear()
        self._pending = self._error = None

        # Base script from the tutorial
        options = mp.tasks.vision.PoseLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=str(self.model_path)),
            running_mode=mp.tasks.vision.RunningMode.LIVE_STREAM,
            num_poses=1,
            result_callback=self._on_result,
        )

        # Starts the detector
        self._landmarker = mp.tasks.vision.PoseLandmarker.create_from_options(options)
        # Verifies if there is a person in the frame
        self._presence = PosePresence()
        self._request_camera_view()
        self._publisher = threading.Thread(target=self._publish_loop, name="posture-ui", daemon=True)
        self._publisher.start()
        # Launch a new thread to run the detector
        self._thread = threading.Thread(target=self._run, name="posture-camera", daemon=True)
        self._thread.start()
        print(f"MediaPipe started: model={self.model_path.name}, UI={self.ui.url}", flush=True)

    def get_landmarker(self):
        return self._landmarker

    def _on_result(self, result, output_image, timestamp_ms):
        if self._stop.is_set():
            return
        try:
            poses = [[
                    {
                        "x": float(p.x),
                        "y": float(p.y),
                        "visibility": float(p.visibility if p.visibility is not None else 1.0)
                    } for p in pose] for pose in result.pose_landmarks]

            score = None
            points = None
            if poses:
                torso = [poses[0][i] for i in (11, 12, 23, 24)]
                if all(p["visibility"] >= 0.5 and 0 <= p["x"] <= 1 and 0 <= p["y"] <= 1 for p in torso):
                    points = tuple((p["x"], p["y"]) for p in torso)
                    score = compute_posture_score(points)

            # Publish the exact callback image, even when MediaPipe drops frames.
            bgr = self.cv2.cvtColor(output_image.numpy_view(), self.cv2.COLOR_RGB2BGR)
            ok, jpeg = self.cv2.imencode(".jpg", bgr, [self.cv2.IMWRITE_JPEG_QUALITY, 80])

            if not ok:
                raise ValueError("Could not encode the analyzed image.")
            with self._lock:
                if not self._presence.observe(bool(poses), timestamp_ms / 1000):
                    return
                self._score = score
                self._torso = points
                self._pending = {
                    "timestamp_ms": timestamp_ms, "poses": poses,
                    "image": base64.b64encode(jpeg).decode("ascii"),
                }
            self._result_ready.set()
        except Exception as error:
            with self._lock:
                self._error = f"Posture analysis failed: {error}"

    def status(self):
        with self._lock:
            status = self._presence.status(time.monotonic())
            status["posture_score"] = self._score if status["present"] else None
            status["error"] = self._error
            return status

    def torso_observation(self, max_age):
        with self._lock:
            stamp = self._presence.last_result
            if self._error or self._torso is None or time.monotonic() - stamp > max_age:
                return None
            return stamp, self._torso

    def set_calibration(self, packet):
        with self._lock:
            self._calibration_pending = packet
        self._result_ready.set()

    def _publish(self):
        with self._lock:
            packet, self._pending = self._pending, None
            calibration, self._calibration_pending = self._calibration_pending, None
        for route, payload in (("/local/calibration", calibration), ("/local/posture", packet)):
            if payload is None:
                continue
            try:
                self.ui._post(route, payload, timeout=0.5)
                self._ui_warned = False
            except Exception as error:
                if not getattr(self, "_ui_warned", False):
                    print(f"Posture display unavailable ({self.ui.url}): {error}", flush=True)
                    self._ui_warned = True

    def _publish_loop(self):
        """Send completed results without waiting for the next camera response."""
        try:
            while not self._stop.is_set():
                self._result_ready.wait(0.2)
                self._result_ready.clear()
                if not self._stop.is_set():
                    self._publish()
        finally:
            # This worker owns UI writes, so an old packet cannot follow this clear.
            try:
                self.ui._post("/local/posture", {"stopped": True}, timeout=0.5)
            except Exception:
                pass  # The UI also expires images if the connection is unavailable.

    def _run(self):
        # Method for running the posture thread
        try:
            while not self._stop.is_set():
                try:
                    frame = self.stream.get_image()
                    if self._stop.is_set():
                        break
                    if frame is None:
                        continue

                    bgr_frame, timestamp_ms = frame
                    rgb_frame = self.stream.bgr_to_rgb(bgr_frame)
                    mp_image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb_frame)

                    # Just dispatch the frame; _on_result handles the output
                    self._landmarker.detect_async(mp_image, timestamp_ms)

                except Exception as error:
                    with self._lock:
                        self._error = f"Camera stream / analysis unavailable: {error}"
                    self._stop.wait(0.2)
                else:
                    with self._lock:
                        self._error = None
        finally:
            try:
                self._landmarker.close()
            finally:
                self._logs.close()
                self._stop.set()
                self._result_ready.set()

    def close(self):
        self._stop.set()
        self._result_ready.set()
        deadline = time.monotonic() + 6
        for attribute in ("_publisher", "_thread"):
            worker = getattr(self, attribute)
            if worker is None:
                continue
            while worker.is_alive() and time.monotonic() < deadline:
                try:
                    worker.join(timeout=min(0.1, max(0, deadline - time.monotonic())))
                except KeyboardInterrupt:
                    # A second Ctrl+C must not interrupt native resource cleanup.
                    continue
            if worker.is_alive():
                print(f"Posture shutdown still waiting for {worker.name}.", flush=True)
            else:
                setattr(self, attribute, None)
