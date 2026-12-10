"""Measure a LiDAR frame once: +X toward the leg midpoint, +Y up, +Z right.

Run from the repository root: python3 client/next_step/axis.py
Set BRIDGE_URL to the tunnel URL if start.sh uses a different bridge port.
"""

from dataclasses import dataclass
import math
import os
from pathlib import Path
import sys
import time
from urllib.error import URLError

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.leg_detection.lidar import analyze_scan
from next_step.transform import Vector3
from robot import BridgeClient


@dataclass(frozen=True)
class AxisFrame:
    """Unit axes at the LiDAR origin, expressed as (forward, left, up)."""

    x: Vector3
    y: Vector3
    z: Vector3

    @classmethod
    def from_horizontal_direction(cls, forward: float, left: float):
        length = math.hypot(forward, left)
        if not math.isfinite(length) or length == 0:
            raise ValueError("Expected a finite, nonzero horizontal direction.")
        forward, left = forward / length, left / length
        # A level LiDAR defines +Y as up. The cross product X × Y points right.
        return cls(x=Vector3(forward, left, 0.0), y=Vector3(0.0, 0.0, 1.0), z=Vector3(left, -forward, 0.0))

    def project(self, vector: Vector3) -> Vector3:
        """Express a LiDAR (forward, left, up) displacement in the measured axes."""
        return Vector3(self.x.dot(vector), self.y.dot(vector), self.z.dot(vector))


def axes_for_pair(scan_result) -> AxisFrame | None:
    """Use the pair from one already analysed scan, without polling the bridge."""
    if scan_result["target"] is None or len(scan_result["selected_clusters"]) != 2:
        return None
    return AxisFrame.from_horizontal_direction(*scan_result["target"])


# Example orientation retained from the third snapshot, independent of live readings.
REFERENCE_AXES = AxisFrame.from_horizontal_direction(0.999, -0.047)


def capture_pair(bridge, timeout=10.0, *, half_angle_rad=None):
    """Return one analyzed scan containing a fresh, unambiguous pair."""
    deadline = time.monotonic() + timeout
    last_reason = None
    while time.monotonic() < deadline:
        try:
            scan = bridge.sensor("scan", max_age=0.5)
        except (TimeoutError, URLError) as error:
            if isinstance(error, URLError) and not isinstance(error.reason, TimeoutError):
                raise
            if last_reason != "timeout":
                print("Telemetry timed out. Retrying within the measurement window.", flush=True)
                last_reason = "timeout"
            time.sleep(0.2)
            continue
        result = analyze_scan(scan, half_angle_rad=half_angle_rad)
        selected = result["selected_clusters"]
        if len(selected) == 2:
            return result
        reason = "no fresh scan" if scan is None else result["reason"].replace("_", " ")
        if len(selected) == 1:
            reason = "only one leg candidate"
        if reason != last_reason:
            print(f"Waiting for two leg candidates: {reason}.", flush=True)
            last_reason = reason
        time.sleep(0.2)
    return None


def measure_axis(bridge, timeout=10.0) -> AxisFrame | None:
    """Return the frame from a fresh pair, or None if the measurement times out."""
    result = capture_pair(bridge, timeout)
    if result is None:
        print("No axis measured before timeout.", file=sys.stderr)
        return None
    frame = axes_for_pair(result)
    forward, left = result["target"]
    distance = math.hypot(forward, left)
    for index in result["selected_clusters"]:
        x, y = result["clusters"][index - 1]["center"]
        print(f"Leg candidate {index}: ({x:+.3f}, {y:+.3f}) m")
    print(f"Midpoint: ({forward:+.3f}, {left:+.3f}) m, distance {distance:.3f} m")
    for name, vector in (("X", frame.x), ("Y", frame.y), ("Z", frame.z)):
        print(f"+{name} unit vector (forward, left, up): "
              f"({vector[0]:+.3f}, {vector[1]:+.3f}, {vector[2]:+.3f})")
    print(f"Bearing from LiDAR forward: {math.degrees(math.atan2(left, forward)):+.1f} deg")
    return frame


if __name__ == "__main__":
    bridge = BridgeClient(os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"))
    print(f"LiDAR snapshot via {bridge.url}. Coordinates: (forward, left).", flush=True)
    try:
        sys.exit(0 if measure_axis(bridge) else 1)
    except OSError as error:
        sys.exit(f"Cannot read telemetry from {bridge.url}: {error}")
    except KeyboardInterrupt:
        sys.exit(130)
