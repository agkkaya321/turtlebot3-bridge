import math
from time import monotonic

from next_step.axis import axes_for_pair
from next_step.finite_state_machine.states.calibration_state import CalibrationState
from next_step.leg_detection.lidar import analyze_scan

POSE_MAX_AGE = 0.50
STABLE_POSE_SECONDS = 0.2
LANDMARK_TOLERANCE = 0.02  # Fraction of the image width or height.
LEG_THRESHOLD_YAW = 0.5  # Half the ESP servo command resolution.

class CaptureReferenceState(CalibrationState):
    def __init__(self, name, robot, calibration):
        super().__init__(name, robot, calibration)
        self.last_frame = None
        self.first_frame = None
        self.entered_at = None
        self.anchor = None

    def enter(self):
        super().enter()
        self.entered_at = monotonic()
        self.anchor = self.first_frame = self.last_frame = None

    def get_name(self):
        return "[CAPTURE_REFERENCE_STATE]"

    @staticmethod
    def compute_ideal_posture(points):
        """Level each segment at its observed midpoint, keeping its horizontal endpoints."""
        def level(left, right):
            y = (left[1] + right[1]) / 2
            return (left[0], y), (right[0], y)

        return level(*points[:2]), level(*points[2:])

    def loop(self):
        user = self.calibration.detect_user_on_camera()

        if user is None or not self.calibration.stationary():
            print(f"{self.get_name()} : No user detected on camera", flush=True)
            return

        stamp, points = user

        if stamp <= self.entered_at or stamp == self.last_frame:
            return

        if (self.anchor is None or stamp - self.last_frame > POSE_MAX_AGE
                or any(abs(a - b) > LANDMARK_TOLERANCE for p, q in zip(points, self.anchor)
                       for a, b in zip(p, q))):
            self.anchor, self.first_frame = points, stamp

        self.last_frame = stamp
        shoulders, hips = self.compute_ideal_posture(points)

        if (stamp - self.first_frame < STABLE_POSE_SECONDS or shoulders[0][1] >= hips[0][1]
                or shoulders[0][0] == shoulders[1][0] or hips[0][0] == hips[1][0]):

            self.calibration.report(self.name, "stand_upright")
            return

        scan = analyze_scan(self.robot.scan(max_age=0.5))
        target = scan["target"]

        if target is None:
            print(f"{self.get_name()} : No target")
            return

        axes = axes_for_pair(scan)

        if axes is None:
            print(f"{self.get_name()} : No axes")
            return

        leg_centers = [scan["clusters"][i - 1]["center"] for i in scan["selected_clusters"]]

        self.robot.record_calibration_scene(axes, target, leg_centers)

        foot = self.robot.transforms["left_foot"].position
        step = self.robot.transforms["left_step_target"].position

        print(f"{self.get_name()} : Foot pos = {foot}, Expected step pos = {step}, Robot pos = {self.robot.transform}")

        if not self.robot.simulate_laser_zero:
            _, yaw = self.measurements.level_reference_angles(*target).to_degrees()
            if abs(yaw) > LEG_THRESHOLD_YAW:
                if self.calibration.last_waiting != "laser_center":
                    print(f"{self.get_name()} : Laser ref rejected, please bring your leg closer to each other")
                return

        self.calibration.reference = (shoulders, hips)
        self.calibration.leg_position_m = target
        self.calibration.distance_m = math.hypot(*target)

        print(f"{self.get_name()} Distance lidar to leg = {self.calibration.distance_m:.2f} m.", flush=True)

