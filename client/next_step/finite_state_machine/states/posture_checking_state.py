from ..state import State
from ...posture_analysis.posture_detector import PostureDetector
from ...posture_analysis.posture_score import forward_lean_score, score_against_upright_span
from time import monotonic

MESSAGE_STABILITY_SECONDS = 1.0
POSTURE_OBSERVATION_MAX_AGE = 0.50


class PostureCheckingState(State):
    def __init__(self, robot=None, calibration=None):
        super().__init__("posture_checking", robot)
        self.detector = None
        self.calibration = calibration
        self._last_message = None
        self._candidate_message = None
        self._candidate_since = 0.0
        self._last_recorded_posture_stamp = None

    def _record_posture_score(self, score, stamp=None):
        if stamp is not None and stamp == self._last_recorded_posture_stamp:
            return
        session_history = getattr(self.robot, "session_history", None) if self.robot is not None else None
        if session_history is None:
            return
        self._last_recorded_posture_stamp = stamp
        session_history.record_posture_score(score)

    def enter(self):
        super().enter()
        # At the state entrance, ensure that the robot is immobile
        self.robot.stop()
        self._last_message = None
        self._candidate_message = None
        self._last_recorded_posture_stamp = None

        if self.calibration is not None and self.calibration.zero_confirmed:
            self.detector = self.calibration.detector
            self.calibration.report(self.name, "tracking")
            return

        # Initiate the posture detector
        self.detector = PostureDetector(
            self.robot.bridge.url,
            ui_url=getattr(self.robot, "ui_url", "http://127.0.0.1:8080"),
            model_path=getattr(self.robot, "pose_model", None),
        )

        # and start it...
        self.detector.start()

    def loop(self):
        if self.calibration is not None and self.calibration.zero_confirmed:
            observation = self.calibration.detect_user_on_camera()
            if observation is None:
                self.calibration.report(self.name, "framing")
            else:
                stamp, points = observation
                score = self.compute_posture_score(points)
                self._record_posture_score(score, stamp)
                self.calibration.report(self.name, "tracking", score, stamp)
            return

        status = self.detector.status() # Dictionary with Present, fresh, error
        message = status["error"]

        if message is None and not status["present"]:
            if status["fresh"]:
                message = (
                    "[POSTURE_CHECK] No pose detected -> Keep the shoulders and hips in view "

                )
            else:
                message = "[POSTURE_CHECK] Waiting for an image"

        if message is None:
            message = "[POSTURE_CHECK] Pose detected"
            torso_observation = getattr(self.detector, "torso_observation", None)
            if callable(torso_observation):
                observation = torso_observation(max_age=POSTURE_OBSERVATION_MAX_AGE)
                if (isinstance(observation, tuple) and len(observation) == 2
                        and isinstance(observation[0], (int, float))
                        and isinstance(observation[1], (tuple, list)) and len(observation[1]) == 4):
                    stamp, points = observation
                    score = forward_lean_score(points, self.measurements.person_height_m)
                    self._record_posture_score(score, stamp)

        # Brief detection misses must not flood the console with absence messages.
        # Only the log is debounced: frames, points and stale-result expiry are unchanged.
        now = monotonic()
        if message != self._candidate_message:
            self._candidate_message = message
            self._candidate_since = now
        stable = now - self._candidate_since >= MESSAGE_STABILITY_SECONDS
        if message != self._last_message and (self._last_message is None or status["error"] or stable):
            print(message, flush=True)
            self._last_message = message

    def compute_posture_score(self, points):
        shoulders, hips = self.calibration.reference
        return score_against_upright_span(points, hips[0][1] - shoulders[0][1])

    def exit(self):
        # On exit, we stop the robot for now just to test
        self.robot.stop()
        # We stop the detector for now, but it may be reused later to optimize the memory
        if self.detector is not None:
            if self.calibration is None or self.detector is not self.calibration.detector:
                self.detector.close()
            self.detector = None

    def get_name(self):
        return "[POSTURE_CHECK]"