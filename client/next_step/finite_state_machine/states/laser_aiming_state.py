import math

from ..state import State
from ...measurements import hypothensus


class LaserAimingState(State):
    """Aim at one anatomical foot using the centered person's initial position."""

    foot: str
    hypothensus = staticmethod(hypothensus)

    def __init__(self, robot=None, calibration=None):
        super().__init__(f"laser_aiming_{self.foot}", robot)
        self.calibration = calibration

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
        if step_length_m is None:
            step_length_m = self.measurements.step_length_m[0]
        if foot_spacing_m is None:
            foot_spacing_m = self.measurements.foot_spacing_m[0]
        angles = self.angles_for_step(step_length_m, foot_spacing_m)
        return angles.yaw_rad, angles.pitch_rad

    def enter(self):
        super().enter()
        try:
            yaw, pitch = self.compute_next_step_angle()
        except ValueError as error:
            print(f"{self.get_name()} Step target unavailable: {error}", flush=True)
            return
        print(f"{self.get_name()} Step target: yaw {math.degrees(yaw):+.2f} deg, "
              f"pitch {math.degrees(pitch):+.2f} deg.", flush=True)

    def get_name(self):
        return f"[LASER_{self.foot.upper()}]"
