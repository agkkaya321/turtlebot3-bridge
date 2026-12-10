"""Stationary calibration with a shared camera and explicit sensor-driven transitions."""

import math
from time import monotonic

from robot import BridgeError
from tb3 import Robot
from ..state import State
from ...axis import axes_for_pair
from ...leg_detection.lidar import analyze_scan
from ...posture_analysis.posture_detector import PostureDetector

REPOSITIONING, REFERENCE_CAPTURE, LASER_ZEROING = 5, 6, 7
POSTURE_CHECKING = 2
ODOM_MAX_AGE = 0.20
POSE_MAX_AGE = 0.50

WAIT_MESSAGES = {
    "framing": "Waiting for a camera frame with visible shoulders and hips.",
    "standstill": "Waiting for odometry to confirm the robot is stationary.",
    "new_frame": "Robot stationary. Waiting for a newer camera frame.",
    "stand_upright": "Stand upright and hold still to capture the reference.",
    "lidar": "Pose stable. Waiting for a leg on a fresh LiDAR scan.",
    "laser_feedback": "Waiting for servo home confirmation.",
    "laser_home_setup": "No servo command sent. Verify the saved home. See the UI server terminal for servo A/B feedback.",
    "laser_center": "Keep both legs in view and center their midpoint in front of the robot.",
    "laser_error": "Servo home was not confirmed. Check the ESP and restart calibration.",
    "tracking": "Tracking posture against the captured reference.",
}

class Calibration:
    """Own the detector and the in-memory reference for one calibration run."""

    def __init__(self, robot):
        self.servo_home_reached = None
        self.leg_scan = None
        self.leg_axes = None
        self.leg_centers = None
        self.leg_position_m = None
        self.step_index = 1
        self.next_laser_state = None
        self.last_waiting = None
        self.simulated_zero = None
        self.laser_target = None
        self.reference = None
        self.distance_m = None
        self.robot = robot
        self.detector = None
        self.reset()

    def reset(self):
        self.last_waiting = None
        self.reference = None
        self.distance_m = None
        self.leg_scan = None
        self.leg_axes = None
        self.leg_centers = None
        self.leg_position_m = None
        self.step_index = 1
        self.next_laser_state = None
        self.laser_target = None
        self.simulated_zero = False
        self.servo_home_reached = False

    def start(self):
        if self.detector is None:
            self.detector = PostureDetector(self.robot.bridge.url, ui_url=self.robot.ui_url,
                                            model_path=self.robot.pose_model)
            self.detector.start()

    @property
    def zero_confirmed(self):
        return self.servo_home_reached or self.simulated_zero

    def close(self):
        if self.detector is not None:
            self.detector.close()
            self.detector = None
        self.reset()

    def detect_user_on_camera(self):
        """Return the receipt time and four visible torso points from one fresh image."""
        return self.detector.torso_observation(max_age=POSE_MAX_AGE)

    def stationary(self):
        odom = self.robot.pose(max_age=ODOM_MAX_AGE)
        if not odom:
            return False
        linear, angular = odom.get("linear_mps"), odom.get("angular_rad_s")
        return (linear is not None and angular is not None
                and abs(linear) <= 0.005 and abs(angular) <= 0.02)

    def report(self, phase, waiting, score=None, score_time=None):
        if waiting != self.last_waiting:
            print(WAIT_MESSAGES[waiting], flush=True)
            self.last_waiting = waiting
        self.detector.set_calibration({
            "phase": phase, "waiting": waiting, "reference": self.reference,
            "distance_m": self.distance_m, "laser_target": self.laser_target,
            "simulated_zero": self.simulated_zero, "score": score,
            "servo_home_reached": self.servo_home_reached,
            "score_time": score_time, "timestamp": monotonic(),
            "camera_error": self.detector.status()["error"],
        })


class CalibrationState(State):
    def __init__(self, name, robot, calibration):
        super().__init__(name, robot)
        self.calibration = calibration

    def get_user_height(self):
        return self.measurements.person_height_m

    def get_name(self):
        return "[CALIBRATION]"
