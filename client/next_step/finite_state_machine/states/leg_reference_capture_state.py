"""LiDAR-only capture of a two-leg reference pair before laser aiming."""

import math

from ...axis import axes_for_pair
from ...laser_aiming.footstep_trial import plan_steps
from ...leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan
from ..state import State

SCAN_MAX_AGE = 0.5  # Seconds.


class LegReferenceCaptureState(State):
    """Capture one fresh two-leg LiDAR pair and store it on calibration."""

    def __init__(self, robot=None, calibration=None, *,
                 half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD,
                 next_state=None,
                 require_stationary=True):
        super().__init__("leg_reference_capture", robot)
        self.calibration = calibration
        self.half_angle_rad = half_angle_rad
        self.next_state = next_state
        self.require_stationary = require_stationary
        self._completed = False
        self._last_waiting = None

    def get_name(self):
        return "[LEG_REFERENCE_CAPTURE]"

    def _report_waiting(self, key, message):
        if key != self._last_waiting:
            print(f"{self.get_name()} {message}", flush=True)
            self._last_waiting = key

    def enter(self):
        super().enter()
        self._completed = False
        self._last_waiting = None
        if self.robot is not None:
            self.robot.stop()
        if self.calibration is not None:
            self.calibration.leg_scan = None
            self.calibration.leg_centers = None
            self.calibration.leg_position_m = None
            self.calibration.distance_m = None
            self.calibration.step_index = 1

    def loop(self):
        if self.robot is not None:
            self.robot.stop()

        if self.require_stationary and self.calibration is not None and not self.calibration.stationary():
            self._report_waiting("standstill", "Waiting for the robot to come to a standstill.")
            return

        scan = self.robot.scan(max_age=SCAN_MAX_AGE)
        result = analyze_scan(scan, half_angle_rad=self.half_angle_rad)
        selected = result["selected_clusters"]

        if len(selected) != 2:
            if scan is None:
                reason = "no fresh LiDAR scan"
            elif len(selected) == 1:
                reason = "only one leg candidate"
            else:
                reason = result["reason"].replace("_", " ")
            self._report_waiting(reason, f"Waiting for two leg candidates: {reason}.")
            return

        axes = axes_for_pair(result)
        if axes is None:
            self._report_waiting("no_axes", "Waiting for valid leg axes.")
            return

        try:
            feet, _ = plan_steps(result, (("left", 1),), self.measurements, use_front_foot=True)
        except ValueError as error:
            self._report_waiting(str(error), f"Waiting for a valid leg pair: {error}")
            return

        target = result["target"]
        distance = math.hypot(*target)

        if self.calibration is not None:
            self.calibration.leg_scan = result
            self.calibration.leg_centers = list(feet)
            self.calibration.leg_position_m = target
            self.calibration.distance_m = distance
            self.calibration.step_index = 1

        if hasattr(self.robot, "record_calibration_scene"):
            self.robot.record_calibration_scene(axes, target, list(feet))

        print(f"{self.get_name()} Left leg: ({feet[0][0]:+.3f}, {feet[0][1]:+.3f}) m | "
              f"Right leg: ({feet[1][0]:+.3f}, {feet[1][1]:+.3f}) m | "
              f"Midpoint: ({target[0]:+.3f}, {target[1]:+.3f}) m ({distance:.3f} m).", flush=True)

        self._completed = True
        self.exit()

    def exit(self):
        if self.robot is not None:
            self.robot.stop()
        super().exit()
        if self._completed:
            self._completed = False
            preferred = getattr(self.calibration, "next_laser_state", None) if self.calibration is not None else None
            target_state = preferred if preferred is not None else self.next_state
            if (target_state is not None
                    and self.robot is not None
                    and getattr(self.robot, "fsm", None) is not None):
                self.robot.fsm.transition(target_state, call_exit=False)
