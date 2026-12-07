"""Stationary calibration with a shared camera and explicit sensor-driven transitions."""

import math
from time import monotonic

from ..state import State
from ...leg_detection.lidar import extract_target
from ...posture_analysis.posture_detector import PostureDetector

REPOSITIONING, REFERENCE_CAPTURE, LASER_ZEROING = 5, 6, 7
POSTURE_CHECKING = 2
ODOM_MAX_AGE = 0.20
POSE_MAX_AGE = 0.50
STABLE_POSE_SECONDS = 0.50
LANDMARK_TOLERANCE = 0.02  # Fraction of the image width or height.
WAIT_MESSAGES = {
    "framing": "Waiting for a camera frame with visible shoulders and hips.",
    "standstill": "Waiting for odometry to confirm the robot is stationary.",
    "new_frame": "Robot stationary. Waiting for a newer camera frame.",
    "stand_upright": "Stand upright and hold still to capture the reference.",
    "lidar": "Pose stable. Waiting for a leg on a fresh LiDAR scan.",
    "laser_feedback": "Laser zero recorded as a target. Waiting for confirmation.",
    "tracking": "Tracking posture against the captured reference.",
}


class Calibration:
    """Own the detector and the in-memory reference for one calibration run."""

    def __init__(self, robot):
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
        self.laser_target = None
        self.simulated_zero = False

    def start(self):
        if self.detector is None:
            self.detector = PostureDetector(self.robot.bridge.url, ui_url=self.robot.ui_url,
                                            model_path=self.robot.pose_model)
            self.detector.start()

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
            "score_time": score_time, "timestamp": monotonic(),
            "camera_error": self.detector.status()["error"],
        })


class CalibrationState(State):
    def __init__(self, name, robot, calibration):
        super().__init__(name, robot)
        self.calibration = calibration

    def get_user_height(self):
        return self.measurements.person_height_m


class RepositioningState(CalibrationState):
    def enter(self):
        super().enter()
        self.robot.stop()
        self.calibration.reset()
        self.calibration.start()
        self.last_sample = self.stopped_at = self.last_check = None
        self.sample_count = 0
        self.calibration.report(self.name, "framing")

    def loop(self):
        now = monotonic()
        interrupted = self.last_check is not None and now - self.last_check > POSE_MAX_AGE
        self.last_check = now

        if interrupted or not self.calibration.stationary():
            self.last_sample = self.stopped_at = None
            self.sample_count = 0
        elif self.stopped_at is None:
            # Freshness windows cannot overlap: one cached odom sample cannot count twice.
            if self.last_sample is None or now - self.last_sample > ODOM_MAX_AGE:
                self.last_sample = now
                self.sample_count += 1
                if self.sample_count == 3:
                    self.stopped_at = now

        observation = self.calibration.detect_user_on_camera()

        if observation is None:
            self.calibration.report(self.name, "framing")
        elif self.stopped_at is None:
            self.calibration.report(self.name, "standstill")
        elif observation[0] <= self.stopped_at:
            self.calibration.report(self.name, "new_frame")
        else:
            self.robot.fsm.transition(REFERENCE_CAPTURE)


class ReferenceCaptureState(CalibrationState):
    def enter(self):
        super().enter()
        self.entered_at = monotonic()
        self.anchor = self.first_frame = self.last_frame = None
        self.calibration.report(self.name, "stand_upright")

    @staticmethod
    def compute_ideal_posture(points):
        """Level each segment at its observed midpoint, keeping its horizontal endpoints."""
        def level(left, right):
            y = (left[1] + right[1]) / 2
            return ((left[0], y), (right[0], y))

        return level(*points[:2]), level(*points[2:])

    def record_user_distance(self):
        """Return range to the current LiDAR leg candidate on a fresh scan."""
        target = extract_target(self.robot.scan(max_age=0.5))
        return math.hypot(*target) if target is not None else None

    def loop(self):
        observation = self.calibration.detect_user_on_camera()

        if observation is None or not self.calibration.stationary():
            reason = "Torso out of view or frame stale" if observation is None else "Standstill no longer confirmed"
            print(f"{reason}. Restarting positioning.", flush=True)
            self.robot.fsm.transition(REPOSITIONING)
            return

        stamp, points = observation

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

        distance = self.record_user_distance()

        if distance is None:
            self.calibration.report(self.name, "lidar")
            return

        self.calibration.reference = (shoulders, hips)
        self.calibration.distance_m = distance
        print(f"Upright posture captured. Distance from LiDAR to leg target: {distance:.2f} m.", flush=True)

        self.robot.fsm.transition(LASER_ZEROING)


class LaserZeroingState(CalibrationState):
    def reset_laser_to_base(self):
        """Request horizontal and vertical zero. No hardware driver is installed."""
        self.calibration.laser_target = (0.0, 0.0)

    def enter(self):
        super().enter()
        self.reset_laser_to_base()
        self.calibration.report(self.name, "laser_feedback")

    def loop(self):
        if self.robot.simulate_laser_zero:
            self.calibration.simulated_zero = True
            print("Laser zero confirmation simulated.", flush=True)
            self.robot.fsm.transition(POSTURE_CHECKING)
        else:
            self.calibration.report(self.name, "laser_feedback")
