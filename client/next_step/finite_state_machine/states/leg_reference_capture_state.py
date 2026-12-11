"""LiDAR-only capture of an averaged two-leg reference pair before laser aiming."""

import math

from ...axis import axes_for_pair
from ...laser_aiming.footstep_trial import plan_steps
from ...leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan
from ..state import State

SCAN_MAX_AGE = 0.5  # Seconds.
CAPTURE_SAMPLES = 5  # Distinct scans averaged to smooth LiDAR cluster noise.


class LegReferenceCaptureState(State):
    """Capture and average a fresh two-leg LiDAR pair and store it on calibration."""

    def __init__(self,
                 robot=None,
                 calibration=None, *,
                 half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD,
                 sample_count=CAPTURE_SAMPLES,
                 next_state=None,
                 require_stationary=True
                 ):
        super().__init__("leg_reference_capture", robot)
        self.calibration = calibration
        self.half_angle_rad = half_angle_rad
        self.sample_count = max(1, int(sample_count))
        self.next_state = next_state
        self.require_stationary = require_stationary
        self._samples = []
        self._last_stamp_ns = None
        self._completed = False
        self._last_waiting = None

    def get_name(self):
        return "[LEG_REFERENCE_CAPTURE]"

    def _report_waiting(self, key, message):
        if key != self._last_waiting:
            print(f"{self.get_name()} {message}", flush=True)
            self._last_waiting = key

    @staticmethod
    def _scan_stamp_ns(scan):
        stamp = scan.get("stamp")
        if isinstance(stamp, dict) and "sec" in stamp and "nanosec" in stamp:
            return stamp["sec"] * 1_000_000_000 + stamp["nanosec"]
        return None

    def enter(self):
        super().enter()
        self._samples = []
        self._last_stamp_ns = None
        self._completed = False
        self._last_waiting = None

        if self.robot is not None:
            self.robot.stop()

        if self.calibration is not None:
            self.calibration.leg_scan = None
            self.calibration.leg_axes = None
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

        if scan is None:
            self._report_waiting("no fresh LiDAR scan", "Waiting for two leg candidates: no fresh LiDAR scan.")
            return

        stamp_ns = self._scan_stamp_ns(scan)

        if stamp_ns is not None and stamp_ns == self._last_stamp_ns:
            return

        self._last_stamp_ns = stamp_ns

        result = analyze_scan(scan, half_angle_rad=self.half_angle_rad)
        selected = result["selected_clusters"]

        if len(selected) != 2:
            if len(selected) == 1:
                reason = "only one leg candidate"
            else:
                reason = result["reason"].replace("_", " ")
            self._report_waiting(reason, f"Waiting for two leg candidates: {reason}.")
            return

        if axes_for_pair(result) is None:
            self._report_waiting("no_axes", "Waiting for valid leg axes.")
            return

        try:
            feet, _ = plan_steps(result, (("left", 1),), self.measurements, use_front_foot=True)
        except ValueError as error:
            self._report_waiting(str(error), f"Waiting for a valid leg pair: {error}")
            return

        self._samples.append((feet[0], feet[1]))

        if len(self._samples) < self.sample_count:
            self._report_waiting(
                f"sampling_{len(self._samples)}",
                f"Averaging leg reference ({len(self._samples)}/{self.sample_count} scans)...",
            )
            return

        count = len(self._samples)

        avg_left = (
            sum(sample[0][0] for sample in self._samples) / count,
            sum(sample[0][1] for sample in self._samples) / count,
        )

        avg_right = (
            sum(sample[1][0] for sample in self._samples) / count,
            sum(sample[1][1] for sample in self._samples) / count,
        )

        avg_mid = ((avg_left[0] + avg_right[0]) / 2.0, (avg_left[1] + avg_right[1]) / 2.0)

        averaged_result = {
            "target": avg_mid,
            "selected_clusters": [1, 2],
            "clusters": [{"center": avg_left}, {"center": avg_right}],
        }

        axes = axes_for_pair(averaged_result)
        feet, _ = plan_steps(averaged_result, (("left", 1),), self.measurements, use_front_foot=True)
        target = averaged_result["target"]
        distance = math.hypot(*target)
        bearing_deg = math.degrees(math.atan2(target[1], target[0]))

        if self.calibration is not None:
            self.calibration.leg_scan = averaged_result
            self.calibration.leg_axes = axes
            self.calibration.leg_centers = list(feet)
            self.calibration.leg_position_m = target
            self.calibration.distance_m = distance
            self.calibration.step_index = 1

        if hasattr(self.robot, "record_calibration_scene"):
            self.robot.record_calibration_scene(axes, target, list(feet))

        if hasattr(self.robot, "publish_lidar_overlay"):
            self.robot.publish_lidar_overlay({
                "active": True,
                "axes": {"x": [axes.x.x, axes.x.y], "z": [axes.z.x, axes.z.y]},
                "midpoint": [target[0], target[1]],
                "legs": {"left": [feet[0][0], feet[0][1]], "right": [feet[1][0], feet[1][1]]},
                "target": None,
            })

        print(f"{self.get_name()} Averaged {count} scans | "
              f"Left leg: ({feet[0][0]:+.3f}, {feet[0][1]:+.3f}) m | "
              f"Right leg: ({feet[1][0]:+.3f}, {feet[1][1]:+.3f}) m | "
              f"Midpoint: ({target[0]:+.3f}, {target[1]:+.3f}) m ({distance:.3f} m, bearing {bearing_deg:+.1f} deg).",
              flush=True)

        left_x = axes.x.x * feet[0][0] + axes.x.y * feet[0][1]
        left_z = axes.z.x * feet[0][0] + axes.z.y * feet[0][1]

        right_x = axes.x.x * feet[1][0] + axes.x.y * feet[1][1]
        right_z = axes.z.x * feet[1][0] + axes.z.y * feet[1][1]

        mid_x = axes.x.x * target[0] + axes.x.y * target[1]
        mid_z = axes.z.x * target[0] + axes.z.y * target[1]

        print(f"{self.get_name()} On axes (X, Z): Left=({left_x:+.3f}, {left_z:+.3f}) m | "
              f"Right=({right_x:+.3f}, {right_z:+.3f}) m | Mid=({mid_x:+.3f}, {mid_z:+.3f}) m.", flush=True)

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
