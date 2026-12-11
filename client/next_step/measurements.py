"""Transport-independent NextStep measurements in meters and laser angles in radians.

Assume flat ground and a centered person facing and stepping toward a stationary
robot. Distance is measured from the laser's ground projection; no offset
between the laser and the robot's origin is corrected here.
"""

from dataclasses import dataclass
import math

def _finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("The value must be finite.")
    return value

def cm_to_m(value):
    """Convert a length from centimeters to meters."""
    return _finite(value) / 100.0

def mm_to_m(value):
    """Convert a length from millimeters to meters."""
    return _finite(value) / 1000.0

def hypothensus(a: float, b: float) -> float:
    """Return the hypotenuse of a right triangle from its two legs."""
    return math.hypot(_finite(a), _finite(b))

def m_to_cm(value):
    return _finite(value) * 100.0

def degrees_to_radians(value):
    return math.radians(_finite(value))

def radians_to_degrees(value):
    return math.degrees(_finite(value))

@dataclass(frozen=True)
class LaserAngles:
    """Negative pitch points downward; positive yaw points to the robot's left."""

    pitch_rad: float
    yaw_rad: float

    def to_degrees(self):
        """Return (vertical angle, horizontal angle) in degrees."""
        return radians_to_degrees(self.pitch_rad), radians_to_degrees(self.yaw_rad)

def ground_impact(origin, angles: LaserAngles) -> tuple[float, float]:
    """Intersect a beam from (forward, left, height) in meters with the floor."""
    x, y, height = map(_finite, origin)
    pitch, yaw = _finite(angles.pitch_rad), _finite(angles.yaw_rad)
    if height <= 0 or not -math.pi / 2 <= pitch < 0:
        raise ValueError("A floor intersection requires a positive height and a downward beam.")
    distance = height / math.tan(-pitch)
    return x + distance * math.cos(yaw), y + distance * math.sin(yaw)


@dataclass(frozen=True)
class LaserAngleLimits:
    """Independent (minimum, maximum) bounds, not paired foot placement targets."""

    pitch_rad: tuple[float, float]
    yaw_rad: tuple[float, float]

    def to_degrees(self):
        """Return (vertical interval, horizontal interval) in degrees."""
        return (tuple(map(radians_to_degrees, self.pitch_rad)),
                tuple(map(radians_to_degrees, self.yaw_rad)))

@dataclass(frozen=True)
class Measurements:
    """Per-instance configuration; use dataclasses.replace to adjust it.

    Intervals are ordered (minimum, maximum). Foot spacing is the total distance
    between the feet, not the distance from one foot to the center.
    Person height is entered manually in meters.
    """

    robot_height_m: float = 0.14
    robot_with_stage_height_m: float = 0.315
    laser_height_m: float = 0.297
    person_height_m: float = 1.80
    person_distance_m: float = 2.275
    foot_spacing_m: tuple[float, float] = (0.25, 0.50)
    step_length_m: tuple[float, float] = (0.25, 0.50)
    lidar_height_m: float = 0.1875
    camera_height_m: float = 0.33
    laser_forward_of_lidar_m: float = 0.030
    laser_left_of_lidar_m: float = 0.020
    shin_to_foot_m: float = 0.15  # Estimated forward offset from shin to forefoot toward the robot.

    def __post_init__(self):
        object.__setattr__(self, "laser_forward_of_lidar_m", _finite(self.laser_forward_of_lidar_m))
        object.__setattr__(self, "laser_left_of_lidar_m", _finite(self.laser_left_of_lidar_m))
        offset = _finite(self.shin_to_foot_m)
        object.__setattr__(self, "shin_to_foot_m", offset)
        for name in ("robot_height_m", "robot_with_stage_height_m", "laser_height_m",
                     "person_height_m", "person_distance_m", "lidar_height_m", "camera_height_m"):
            value = _finite(getattr(self, name))
            if value <= 0:
                raise ValueError(f"{name} must be strictly positive.")
            object.__setattr__(self, name, value)
        for name in ("foot_spacing_m", "step_length_m"):
            bounds = tuple(_finite(value) for value in getattr(self, name))
            if len(bounds) != 2 or not 0 < bounds[0] <= bounds[1]:
                raise ValueError(f"{name} must contain two ordered positive bounds.")
            object.__setattr__(self, name, bounds)
        if self.step_length_m[1] >= self.person_distance_m:
            raise ValueError("Maximum step length must be less than the person-to-robot distance.")

    def longitudinal_distance_m(self, step_length_m: float, person_distance_m=None) -> float:
        """Subtract the step toward the robot from the initial person distance."""
        step = _finite(step_length_m)
        if not self.step_length_m[0] <= step <= self.step_length_m[1]:
            raise ValueError("Step length is outside the configured range.")
        distance = self.person_distance_m if person_distance_m is None else _finite(person_distance_m)
        if distance <= step:
            raise ValueError("The step target must be in front of the laser.")
        return distance - step

    def lateral_offset_m(self, foot: str, foot_spacing_m: float) -> float:
        """Return half the total foot spacing, positive for the person's right foot."""
        if foot not in ("left", "right"):
            raise ValueError("foot must be 'left' or 'right'.")
        spacing = _finite(foot_spacing_m)
        if not self.foot_spacing_m[0] <= spacing <= self.foot_spacing_m[1]:
            raise ValueError("Foot spacing is outside the configured range.")
        return -spacing / 2 if foot == "left" else spacing / 2

    @staticmethod
    def ground_distance_m(longitudinal_m: float, lateral_m: float) -> float:
        """Return the ground distance sqrt(longitudinal² + lateral²)."""
        return hypothensus(longitudinal_m, lateral_m)

    @staticmethod
    def horizontal_angle_rad(longitudinal_m: float, lateral_m: float) -> float:
        """Return the yaw from straight ahead, positive toward the robot's left."""
        return math.atan2(_finite(lateral_m), _finite(longitudinal_m))

    def level_reference_angles(self, forward_m: float, left_m: float) -> LaserAngles:
        """Project a scan point to the emitter's height, on a level robot."""
        if _finite(forward_m) <= 0:
            raise ValueError("The reference must be in front of the LiDAR.")
        return LaserAngles(pitch_rad=0.0, yaw_rad=self.horizontal_angle_rad(forward_m, left_m))

    @property
    def laser_above_lidar_m(self):
        return self.laser_height_m - self.lidar_height_m

    @property
    def laser_origin_m(self) -> tuple[float, float, float]:
        """Emitter position (forward, left, height) in the LiDAR frame."""
        return (self.laser_forward_of_lidar_m, self.laser_left_of_lidar_m, self.laser_height_m)

    def vertical_angle_rad(self, ground_distance_m: float) -> float:
        """Return the downward pitch from horizontal using the laser mounting height."""
        distance = _finite(ground_distance_m)
        if distance < 0:
            raise ValueError("Ground distance must be nonnegative.")
        beam_length = hypothensus(distance, self.laser_height_m)
        return -math.asin(self.laser_height_m / beam_length)

    def target_distance_bounds_m(self):
        """Return longitudinal distances to future foot placements (near, far)."""
        shortest_step, longest_step = self.step_length_m
        return self.longitudinal_distance_m(longest_step), self.longitudinal_distance_m(shortest_step)

    def laser_angles(self, foot, step_length_m, foot_spacing_m, *, person_distance_m=None):
        """Return beam pitch and yaw for the next placement of the anatomical foot."""
        longitudinal = self.longitudinal_distance_m(step_length_m, person_distance_m)
        lateral = self.lateral_offset_m(foot, foot_spacing_m)
        return self.angles_to_ground_point(longitudinal, lateral)

    def angles_to_ground_point(self, longitudinal: float, lateral: float) -> LaserAngles:
        """Beam angles to a floor point relative to the laser emitter (forward, left)."""
        if _finite(longitudinal) <= 0:
            raise ValueError("The ground target must be in front of the laser.")
        ground = self.ground_distance_m(longitudinal, lateral)
        return LaserAngles(
            pitch_rad=self.vertical_angle_rad(ground),
            yaw_rad=math.asin(lateral / ground),
        )

    def angles_to_lidar_ground_point(self, x_m: float, y_m: float) -> LaserAngles:
        """Beam angles to a floor point expressed in the LiDAR (forward, left) frame."""
        return self.angles_to_ground_point(
            _finite(x_m) - self.laser_forward_of_lidar_m,
            _finite(y_m) - self.laser_left_of_lidar_m,
        )

    def laser_angle_limits(self, foot, *, person_distance_m=None):
        """Recalculate exact bounds from the dimensions, without rounding."""
        corners = [self.laser_angles(foot, step, spacing, person_distance_m=person_distance_m)
                   for step in self.step_length_m for spacing in self.foot_spacing_m]
        return LaserAngleLimits(
            pitch_rad=(min(a.pitch_rad for a in corners), max(a.pitch_rad for a in corners)),
            yaw_rad=(min(a.yaw_rad for a in corners), max(a.yaw_rad for a in corners)),
        )


DEFAULT_MEASUREMENTS = Measurements()
