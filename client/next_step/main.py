import os
import math
import sys
from pathlib import Path
from urllib.parse import urlparse
import webbrowser

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from next_step.finite_state_machine.fsm import FiniteStateMachine
from next_step.finite_state_machine.states.calibration_state import POSTURE_CHECKING, REPOSITIONING
from next_step.measurements import Measurements
from next_step.session.history import SessionHistory
from next_step.transform import Transform, Vector3
from next_step.axis import AxisFrame
from tb3 import Robot


class Main(Robot):
    verbose = False  # Show the tracking summary without technical diagnostics.

    def __init__(self, *args, initial_state=POSTURE_CHECKING, ui_url="http://127.0.0.1:8080", pose_model=None,
                 measurements=None, simulate_laser_zero=False, level_servo_home=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.measurements = Measurements() if measurements is None else measurements
        if not isinstance(self.measurements, Measurements):
            raise TypeError("measurements must be a Measurements instance.")
        self.initial_state = initial_state
        self.ui_url = ui_url
        self.pose_model = pose_model
        self.simulate_laser_zero = simulate_laser_zero or self.dry_run
        self.level_servo_home = level_servo_home
        self.fsm = None
        self._camera_only = False
        self.calibration_axes: AxisFrame | None = None
        self.transforms: dict[str, Transform] = {}
        self.session_history = SessionHistory()

    def clear_calibration_transforms(self):
        self.transform = None
        self.calibration_axes = None
        self.transforms.clear()

    def record_calibration_scene(self, axes: AxisFrame, midpoint, leg_centers):
        """Record a scene snapshot for a person facing the robot on level ground."""
        origin = Vector3(1.0, 0.0, 1.0)  # Robot ground position in the scene.
        heading = axes.project(Vector3(1.0, 0.0, 0.0))
        yaw = math.degrees(math.atan2(heading.x, heading.z))  # Unity local forward is +Z.
        robot = self.record_calibrated_transform(origin, Vector3(0.0, yaw, 0.0))
        camera_position = Vector3(origin.x, self.measurements.camera_height_m, origin.z)
        offset = axes.project(Vector3(*midpoint, 0.0))
        user_position = Vector3(origin.x + offset.x, origin.y, origin.z + offset.z)
        facing_robot = Vector3(0.0, 270.0, 0.0)
        # The anatomical left leg is on the scene's +Z side when facing -X.
        feet = [axes.project(Vector3(*center, 0.0)) for center in leg_centers]
        left = max(feet, key=lambda foot: foot.z)
        left_foot = Vector3(origin.x + left.x - self.measurements.shin_to_foot_m, origin.y, origin.z + left.z)
        step_target = Vector3(left_foot.x - self.measurements.step_length_m[0], left_foot.y, left_foot.z)
        mount = axes.project(Vector3(self.measurements.laser_forward_of_lidar_m,
                                     self.measurements.laser_left_of_lidar_m,
                                     self.measurements.laser_above_lidar_m))
        laser_position = Vector3(origin.x + mount.x, self.measurements.lidar_height_m + mount.y,
                                 origin.z + mount.z)
        self.calibration_axes = axes
        self.transforms = {
            "robot": robot,
            "camera": Transform(camera_position, robot.rotation),
            "laser_home": Transform(laser_position, robot.rotation),
            "user": Transform(user_position, facing_robot),
            "left_foot": Transform(left_foot, facing_robot),
            "left_step_target": Transform(step_target, facing_robot),
        }

    def setup(self):
        self.fsm = FiniteStateMachine(self, posture_only=self._camera_only)
        if not self._camera_only:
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
    robot.camera_test()
    # robot.user_follow_test()  # Motors are enabled; use Main(dry_run=True) to disable them.
