import math
from time import monotonic

from ..state import State
from ...laser_aiming import laser_aiming_test
from ...laser_aiming.footstep_trial import plan_steps
from ...measurements import hypothensus


class LaserAimingState(State):
    """Aim at one anatomical foot using captured leg references or fallback measurements."""

    foot: str
    hypothensus = staticmethod(hypothensus)

    def __init__(self, robot=None, calibration=None, *, next_state=None,
                 hold_seconds=None, finish_on_exit=False):
        super().__init__(f"laser_aiming_{self.foot}", robot)
        self.calibration = calibration
        self.next_state = next_state
        self.hold_seconds = hold_seconds
        self.finish_on_exit = finish_on_exit
        self.target_floor_xy = None
        self.servo_target = None
        self._phase = "idle"
        self._hold_started_at = None
        self._completed = False

    def _effective_hold_seconds(self):
        return laser_aiming_test.HOLD_SECONDS if self.hold_seconds is None else self.hold_seconds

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
            _, targets = plan_steps(leg_scan, ((self.foot, 1),), self.measurements)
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

    def _move_servo_checked(self, label, a, b):
        print(f"{self.get_name()} {label}: A={a} deg, B={b} deg", flush=True)
        if self.robot is None or not hasattr(self.robot, "move_servo"):
            return
        status = self.robot.move_servo(a=a, b=b, wait=True)
        if not isinstance(status, dict):
            return
        for axis, target in (("a", a), ("b", b)):
            feedback = status.get(axis)
            if not (isinstance(feedback, dict)
                    and feedback.get("ok")
                    and feedback.get("c") == target
                    and abs(feedback.get("p", target + 1) - target) <= 0.5):
                raise RuntimeError(f"Servo {axis.upper()} did not confirm {target} deg: {feedback}")

    def enter(self):
        super().enter()
        self._phase = "idle"
        self._hold_started_at = None
        self._completed = False
        self.servo_target = None
        self.target_floor_xy = None
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()

        try:
            yaw, pitch = self.compute_next_step_angle()
            a, b = laser_aiming_test.angles_to_servos(yaw, pitch)
        except ValueError as error:
            print(f"{self.get_name()} Step target unavailable: {error}", flush=True)
            if self.finish_on_exit and self.robot is not None and hasattr(self.robot, "finish"):
                self.robot.finish()
            return

        self.servo_target = (a, b)
        floor_text = ""
        if self.target_floor_xy is not None:
            floor_text = f"floor ({self.target_floor_xy[0]:+.3f}, {self.target_floor_xy[1]:+.3f}) m, "
        print(f"{self.get_name()} Step target: {floor_text}"
              f"yaw {math.degrees(yaw):+.2f} deg, pitch {math.degrees(pitch):+.2f} deg, "
              f"A={a} deg, B={b} deg.", flush=True)

        if self.robot is None or not hasattr(self.robot, "move_servo"):
            return

        self._move_servo_checked(f"{self.foot.capitalize()} foot", a, b)
        self._phase = "holding"
        self._hold_started_at = monotonic()
        print(f"{self.get_name()} Hold for {self._effective_hold_seconds():g} s", flush=True)

    def loop(self):
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()
        if self._phase != "holding":
            return
        if monotonic() - self._hold_started_at < self._effective_hold_seconds():
            return

        self._move_servo_checked("Home", laser_aiming_test.HOME_A, laser_aiming_test.HOME_B)
        self._phase = "done"
        self._completed = True
        self.exit()

    def exit(self):
        if self._phase == "holding":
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
