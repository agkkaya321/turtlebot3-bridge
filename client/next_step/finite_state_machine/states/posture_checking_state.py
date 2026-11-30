from ..state import State
from ...posture_analysis.posture_detector import PostureDetector
from time import monotonic

MESSAGE_STABILITY_SECONDS = 1.0

class PostureCheckingState(State):
    def __init__(self, robot=None):
        super().__init__("posture_checking", robot)
        self.detector = None
        self._last_message = None
        self._candidate_message = None
        self._candidate_since = 0.0

    def enter(self):
        # At the state entrance, ensure that the robot is immobile
        self.robot.stop()
        self._last_message = None
        self._candidate_message = None

        # Initiate the posture detector
        self.detector = PostureDetector(
            self.robot.bridge.url,
            ui_url=getattr(self.robot, "ui_url", "http://127.0.0.1:8080"),
            model_path=getattr(self.robot, "pose_model", None),
        )

        # and start it...
        self.detector.start()

    def loop(self):

        status = self.detector.status() # Dictionary with Present, fresh, error
        message = status["error"]

        if message is None and not status["present"]:
            if status["fresh"]:
                message = (
                    "No pose detected. Check framing, lighting and camera orientation. "
                    "Keep the shoulders and hips in view; include the feet for step analysis."
                )
            else:
                message = "Waiting for an image."

        if message is None:
            message = "Pose detected."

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

    def exit(self):
        # On exit, we stop the robot for now just to test
        self.robot.stop()
        # We stop the detector for now, but it may be reused later to optimize the memory
        if self.detector is not None:
            self.detector.close()
            self.detector = None
