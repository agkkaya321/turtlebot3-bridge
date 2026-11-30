import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from next_step.finite_state_machine.fsm import FiniteStateMachine
from next_step.measurements import Measurements
from tb3 import Robot


class Main(Robot):
    verbose = False  # Show the tracking summary without technical diagnostics.

    def __init__(self, *args, initial_state=2, ui_url="http://127.0.0.1:8080", pose_model=None,
                 measurements=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.measurements = Measurements() if measurements is None else measurements
        if not isinstance(self.measurements, Measurements):
            raise TypeError("measurements must be a Measurements instance.")
        self.initial_state = initial_state
        self.ui_url = ui_url
        self.pose_model = pose_model
        self.fsm = None
        self._camera_only = False

    def setup(self):
        self.fsm = FiniteStateMachine(self)
        self.fsm.transition(self.initial_state)

    def loop(self):
        self.fsm.loop()

    def user_follow_test(self):
        """Start LiDAR following; motors are enabled unless dry_run is set."""
        self.initial_state = 1
        self.run()

    def camera_test(self):
        """Run camera analysis without motor readiness or unrelated telemetry polling."""
        self.initial_state = 2
        previous_dry_run = self.dry_run
        self._camera_only = self.dry_run = True
        try:
            self.run()
        finally:
            self._camera_only = False
            self.dry_run = previous_dry_run

    def _refresh(self):
        if not self._camera_only:
            super()._refresh()

    def run(self):
        try:
            super().run()
        finally:
            # Robot.run() stops the motors before releasing the camera and MediaPipe.
            if self.fsm is not None:
                self.fsm.get_current_state().exit()


if __name__ == "__main__":
    robot = Main()

    # Choose one test: comment out the other call.
    robot.camera_test()
    # robot.user_follow_test()  # Motors are enabled; use Main(dry_run=True) to disable them.
