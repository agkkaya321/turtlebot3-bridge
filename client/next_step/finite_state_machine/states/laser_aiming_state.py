import math
from time import monotonic

from ..state import State
from ...laser_aiming import laser_aiming_test
from ...laser_aiming.footstep_trial import plan_steps
from ...leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan
from ...leg_detection.target_zone import TargetZoneDetector
from ...measurements import LaserAngles, ground_impact, hypothensus

SCAN_MAX_AGE = 0.5  # Seconds.
STEP_RADIUS_M = 0.08  # Matches the 8 cm dashed zone on the LiDAR UI.
STEP_HOLD_S = 0.30  # Seconds a leg cluster must remain inside the raycast zone.
STEP_MAX_GAP_S = 1.0  # Tolerates 5 Hz polling and short Wi-Fi latency spikes.
LOG_INTERVAL = 1.0  # Seconds between waiting status lines.


class LaserAimingState(State):
    """Aim at one anatomical foot using captured leg references or fallback measurements."""

    foot: str
    hypothensus = staticmethod(hypothensus)

    def __init__(self, robot=None, calibration=None, *, next_state=None,
                 hold_seconds=None, finish_on_exit=False,
                 wait_for_step=False, return_home_on_exit=None,
                 step_radius_m=STEP_RADIUS_M, step_hold_s=STEP_HOLD_S,
                 step_max_gap_s=STEP_MAX_GAP_S, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD):
        super().__init__(f"laser_aiming_{self.foot}", robot)
        self.calibration = calibration
        self.next_state = next_state
        self.hold_seconds = hold_seconds
        self.finish_on_exit = finish_on_exit
        self.wait_for_step = wait_for_step
        self.return_home_on_exit = (not wait_for_step) if return_home_on_exit is None else return_home_on_exit
        self.step_radius_m = step_radius_m
        self.step_hold_s = step_hold_s
        self.step_max_gap_s = step_max_gap_s
        self.half_angle_rad = half_angle_rad
        self.target_floor_xy = None
        self.raycast_impact_xy = None
        self.servo_target = None
        self._raycast_yaw_rad = 0.0
        self._detector = None
        self._phase = "idle"
        self._hold_started_at = None
        self._last_log_state = None
        self._last_log_at = -float("inf")
        self._completed = False

    def _effective_hold_seconds(self):
        return laser_aiming_test.HOLD_SECONDS if self.hold_seconds is None else self.hold_seconds

    @property
    def step_line(self):
        if self.calibration is not None:
            return getattr(self.calibration, "step_index", 1)
        return 1

    @property
    def initial_distance_m(self):
        if self.calibration is not None and self.calibration.leg_position_m is not None:
            forward, _ = self.calibration.leg_position_m
            return forward - self.measurements.shin_to_foot_m
        return self.measurements.person_distance_m

    @property
    def angle_limits(self):
        return self.measurements.laser_angle_limits(self.foot, person_distance_m=self.initial_distance_m)

    def angles_for_step(self, step_length_m, foot_spacing_m):
        return self.measurements.laser_angles(self.foot, step_length_m, foot_spacing_m,
                                              person_distance_m=self.initial_distance_m)

    def compute_next_step_angle(self, step_length_m=None, foot_spacing_m=None) -> tuple[float, float]:
        """Return (horizontal, vertical) in radians, with negative pitch toward the floor."""
        leg_scan = getattr(self.calibration, "leg_scan", None) if self.calibration is not None else None
        if step_length_m is None and foot_spacing_m is None and leg_scan is not None:
            _, targets = plan_steps(leg_scan, ((self.foot, self.step_line),), self.measurements)
            _, x, y, angles = targets[0]
            self.target_floor_xy = (x, y)
            return angles.yaw_rad, angles.pitch_rad

        self.target_floor_xy = None
        if step_length_m is None:
            step_length_m = self.measurements.step_length_m[0]
        if foot_spacing_m is None:
            foot_spacing_m = self.measurements.foot_spacing_m[0]
        angles = self.angles_for_step(step_length_m, foot_spacing_m)
        return angles.yaw_rad, angles.pitch_rad

    def _servo_raycast_impact(self, a, b):
        pitch_rad = math.radians(-(a - laser_aiming_test.HOME_A) / laser_aiming_test.A_DOWN)
        yaw_rad = math.radians(-(b - laser_aiming_test.HOME_B) / laser_aiming_test.B_FOOT_LEFT)
        origin = (0.0, self.measurements.laser_left_of_lidar_m, self.measurements.laser_height_m)
        impact = ground_impact(origin, LaserAngles(pitch_rad=pitch_rad, yaw_rad=yaw_rad))
        return impact, yaw_rad

    def _move_servo_checked(self, label, a, b):
        print(f"{self.get_name()} {label}: A={a} deg, B={b} deg", flush=True)
        if self.robot is None or not hasattr(self.robot, "move_servo"):
            return float(a), float(b)
        status = self.robot.move_servo(a=a, b=b, wait=True)
        if not isinstance(status, dict):
            return float(a), float(b)
        confirmed = {}
        for axis, target in (("a", a), ("b", b)):
            feedback = status.get(axis)
            if not (isinstance(feedback, dict)
                    and feedback.get("ok")
                    and feedback.get("c") == target
                    and abs(feedback.get("p", target + 1) - target) <= 0.5):
                raise RuntimeError(f"Servo {axis.upper()} did not confirm {target} deg: {feedback}")
            confirmed[axis] = float(feedback["p"])
        return confirmed["a"], confirmed["b"]

    def enter(self):
        super().enter()
        self._phase = "idle"
        self._hold_started_at = None
        self._completed = False
        self._detector = None
        self._last_log_state = None
        self._last_log_at = -float("inf")
        self.servo_target = None
        self.target_floor_xy = None
        self.raycast_impact_xy = None
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()

        try:
            yaw, pitch = self.compute_next_step_angle()
            a, b = laser_aiming_test.angles_to_servos(yaw, pitch)
        except ValueError as error:
            print(f"{self.get_name()} Step {self.step_line} target unavailable: {error}", flush=True)
            if self.finish_on_exit and self.robot is not None and hasattr(self.robot, "finish"):
                self.robot.finish()
            return

        self.servo_target = (a, b)
        floor_text = ""
        if self.target_floor_xy is not None:
            floor_text = f"floor ({self.target_floor_xy[0]:+.3f}, {self.target_floor_xy[1]:+.3f}) m, "
        print(f"{self.get_name()} Step {self.step_line} ({self.foot} foot): {floor_text}"
              f"yaw {math.degrees(yaw):+.2f} deg, pitch {math.degrees(pitch):+.2f} deg, "
              f"A={a} deg, B={b} deg.", flush=True)

        if self.robot is None or not hasattr(self.robot, "move_servo"):
            return

        actual_a, actual_b = self._move_servo_checked(f"Step {self.step_line} ({self.foot} foot)", a, b)
        self.raycast_impact_xy, self._raycast_yaw_rad = self._servo_raycast_impact(actual_a, actual_b)

        if self.wait_for_step:
            self._detector = TargetZoneDetector(
                radius_m=self.step_radius_m,
                hold_s=self.step_hold_s,
                max_gap_s=self.step_max_gap_s,
            )
            self._detector.start_target(self.raycast_impact_xy)
            self._phase = "waiting_for_step"
            print(f"{self.get_name()} Raycast impact ({self.raycast_impact_xy[0]:+.3f}, "
                  f"{self.raycast_impact_xy[1]:+.3f}) m — waiting for leg within "
                  f"{self.step_radius_m * 100:.1f} cm ({self.step_hold_s:.2f} s).", flush=True)
        else:
            self._phase = "holding"
            self._hold_started_at = monotonic()
            print(f"{self.get_name()} Hold for {self._effective_hold_seconds():g} s", flush=True)

    def _scan_timestamp_ns(self, scan):
        stamp = scan.get("stamp")
        if isinstance(stamp, dict) and "sec" in stamp and "nanosec" in stamp:
            return stamp["sec"] * 1_000_000_000 + stamp["nanosec"]
        return round(getattr(self.robot, "t", 0.0) * 1_000_000_000)

    def _observe_step(self):
        scan = self.robot.scan(max_age=SCAN_MAX_AGE)
        if scan is None:
            return self._detector.update(None, ())
        stamp_ns = self._scan_timestamp_ns(scan)
        sector = min(math.radians(60), max(self.half_angle_rad, abs(self._raycast_yaw_rad) + math.radians(15)))
        result = analyze_scan(scan, half_angle_rad=sector)
        centers = [result["clusters"][i - 1]["center"] for i in result["selected_clusters"]]
        if not centers and self._detector.seen_free and result["reason"] == "no_coherent_pair":
            accepted = [cluster["center"] for cluster in result["clusters"] if cluster["accepted"]]
            if 1 <= len(accepted) <= 2:
                centers = accepted
        return self._detector.update(stamp_ns, centers)

    def _log_step_observation(self, obs):
        now = getattr(self.robot, "t", 0.0)
        if obs.state != self._last_log_state or now - self._last_log_at >= LOG_INTERVAL:
            self._last_log_state = obs.state
            self._last_log_at = now
            dist_text = "unknown" if obs.distance_m is None else f"{obs.distance_m * 100:.1f} cm"
            print(f"{self.get_name()} Step {self.step_line}: state={obs.state} "
                  f"distance={dist_text} radius={self.step_radius_m * 100:.1f} cm "
                  f"occupied={obs.occupied_s:.2f}/{self.step_hold_s:.2f} s", flush=True)

    def loop(self):
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()

        if self._phase == "waiting_for_step":
            obs = self._observe_step()
            if obs is None:
                return
            self._log_step_observation(obs)
            if obs.just_confirmed:
                print(f"{self.get_name()} Step {self.step_line} ({self.foot} foot) reached!", flush=True)
                if self.calibration is not None:
                    self.calibration.step_index += 1
                self._phase = "done"
                self._completed = True
                self.exit()
            return

        if self._phase != "holding":
            return
        if monotonic() - self._hold_started_at < self._effective_hold_seconds():
            return

        if self.return_home_on_exit:
            self._move_servo_checked("Home", laser_aiming_test.HOME_A, laser_aiming_test.HOME_B)
        self._phase = "done"
        self._completed = True
        self.exit()

    def exit(self):
        if self._phase == "holding" and self.return_home_on_exit:
            self._phase = "idle"
            try:
                self._move_servo_checked("Home", laser_aiming_test.HOME_A, laser_aiming_test.HOME_B)
            except Exception as error:
                print(f"{self.get_name()} Could not return laser to home: {error}", flush=True)
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()
        super().exit()
        if self._completed:
            self._completed = False
            if (self.next_state is not None
                    and self.robot is not None
                    and getattr(self.robot, "fsm", None) is not None):
                self.robot.fsm.transition(self.next_state, call_exit=False)
            elif self.finish_on_exit and self.robot is not None and hasattr(self.robot, "finish"):
                self.robot.finish()

    def get_name(self):
        return f"[LASER_{self.foot.upper()}]"
