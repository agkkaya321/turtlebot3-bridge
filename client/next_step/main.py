import os
import sys
from pathlib import Path
from urllib.parse import urlparse
import webbrowser

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from next_step.finite_state_machine.fsm import FiniteStateMachine
from next_step.finite_state_machine.states.calibration_state import POSTURE_CHECKING, REPOSITIONING
from next_step.measurements import Measurements
from tb3 import Robot


class Main(Robot):
    verbose = False  # Show the tracking summary without technical diagnostics.

    def __init__(self, *args, initial_state=POSTURE_CHECKING, ui_url="http://127.0.0.1:8080", pose_model=None,
                 measurements=None, simulate_laser_zero=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.measurements = Measurements() if measurements is None else measurements
        if not isinstance(self.measurements, Measurements):
            raise TypeError("measurements must be a Measurements instance.")
        self.initial_state = initial_state
        self.ui_url = ui_url
        self.pose_model = pose_model
        self.simulate_laser_zero = simulate_laser_zero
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

    def camera_test(self, *, calibration=False):
        """Disable drive commands. Calibration also reads odometry and LiDAR."""
        self.initial_state = REPOSITIONING if calibration else POSTURE_CHECKING
        previous_dry_run = self.dry_run
        self.dry_run = True
        self._camera_only = not calibration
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
                self.fsm.close()


if __name__ == "__main__":
    if getattr(sys, "frozen", False):
        project_root = Path(sys.executable).resolve().parents[2]  # build/nextstep/nextstep
    else:
        project_root = Path(__file__).resolve().parents[2]  # client/next_step/main.py
    ui_url_file = project_root / ".local" / "ui-url"
    ui_url = ui_url_file.read_text(encoding="utf-8").strip() if ui_url_file.is_file() else "http://127.0.0.1:8080"
    parsed_ui = urlparse(ui_url)
    if parsed_ui.hostname in ("127.0.0.1", "localhost"):
        webbrowser.open(f"{ui_url}/#pilotage", new=0)

    robot = Main(ui_url=ui_url)

    # Choose one test: comment out the other call.
    robot.camera_test(calibration=True)  # Use calibration=True for the guided calibration sequence.
    # robot.user_follow_test()  # Motors are enabled; use Main(dry_run=True) to disable them.
