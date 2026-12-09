"""Scene positions in metres and Unity-style Euler angles in degrees."""

from dataclasses import dataclass
import math
from typing import NamedTuple


class Vector3(NamedTuple):
    x: float
    y: float
    z: float

    def dot(self, other: "Vector3") -> float:
        return self.x * other.x + self.y * other.y + self.z * other.z


@dataclass(frozen=True)
class Transform:
    position: Vector3
    rotation: Vector3

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (*self.position, *self.rotation)):
            raise ValueError("Transform components must be finite.")
        # A tiny negative angle can round to exactly 360.0 after the first modulo.
        angles = Vector3(*((angle % 360.0) % 360.0 for angle in self.rotation))
        object.__setattr__(self, "rotation", angles)
