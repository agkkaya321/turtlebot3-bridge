"""Compare torso height in the camera image with a fixed reference."""

from collections.abc import Sequence
import math

Point = tuple[float, float]
Segment = tuple[Point, Point]

# Provisional fraction of the image height. Calibrate with the same camera framing.
BASE_DIFFERENCE_SHOULDER_HIPS = 0.30
# The simulated upright reference above represents a 1.80 m person at fixed depth.
REFERENCE_PERSON_HEIGHT_M = 1.80


def distance(point1: Point, point2: Point) -> float:
    """Return the 2D Manhattan distance in normalized image coordinates."""
    return abs(point1[0] - point2[0]) + abs(point1[1] - point2[1])


def _vertical_span(shoulders: Segment, hips: Segment) -> float:
    shoulder_y = (shoulders[0][1] + shoulders[1][1]) / 2
    hip_y = (hips[0][1] + hips[1][1]) / 2
    return hip_y - shoulder_y


def height_difference_between_shoulders_and_hips(segment1: Segment, segment2: Segment) -> float:
    """Return the absolute vertical separation between the segment midpoints."""
    return abs(_vertical_span(segment1, segment2))


def compute_posture_score(points: Sequence[Point]) -> float:
    """Return absolute deviation from the reference. Zero is an exact match.

    Supply left shoulder, right shoulder, left hip and right hip, in that order.
    """
    left_shoulder, right_shoulder, left_hip, right_hip = points
    height = height_difference_between_shoulders_and_hips(
        (left_shoulder, right_shoulder), (left_hip, right_hip)
    )
    return abs(height - BASE_DIFFERENCE_SHOULDER_HIPS)


def forward_lean_score(points: Sequence[Point], person_height_m: float) -> int:
    """Score apparent torso shortening in a fixed frontal view from 0 to 100.

    Supply normalized (x, y) pairs for left/right shoulders then left/right hips.
    Image y increases downward. The simulated upright span scales with manual
    height assuming the same body proportions, distance and camera framing.
    """
    if not math.isfinite(person_height_m) or person_height_m <= 0:
        raise ValueError("Person height must be finite and positive.")
    if len(points) != 4 or any(len(point) != 2 for point in points):
        raise ValueError("Supply two shoulder points and two hip points as (x, y) pairs.")
    if not all(0 <= value <= 1 for point in points for value in point):
        raise ValueError("Landmark coordinates must be normalized between 0 and 1.")

    upright_span = (BASE_DIFFERENCE_SHOULDER_HIPS / REFERENCE_PERSON_HEIGHT_M) * person_height_m
    return score_against_upright_span(points, upright_span)


def score_against_upright_span(points: Sequence[Point], upright_span: float) -> int:
    """Percentage of the reference vertical torso span retained in the current pose."""
    if not math.isfinite(upright_span) or upright_span <= 0:
        raise ValueError("The upright reference span must be positive and finite.")
    span = _vertical_span(points[:2], points[2:])
    if span <= 0:
        return 0
    if span >= upright_span:
        return 100
    return round(100 * span / upright_span)


def posture_category(score: int) -> str:
    if not isinstance(score, int) or not 0 <= score <= 100:
        raise ValueError("Posture score must be an integer between 0 and 100.")
    if score <= 50:
        return "Poor"
    if score <= 75:
        return "Moderate"
    return "Good"
