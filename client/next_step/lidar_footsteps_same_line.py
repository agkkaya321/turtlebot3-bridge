"""Measure two leg clusters and preview left and right floor placements on one line."""

import math
import os
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.axis import axes_for_pair, capture_pair
from next_step.leg_detection.lidar import PAIR_MIN_LATERAL_SEPARATION
from next_step.measurements import DEFAULT_MEASUREMENTS
from next_step.transform import Vector3
from robot import BridgeClient


SAME_LINE = (("left", 1), ("right", 1))


def plan_steps(scan_result, sequence, measurements=DEFAULT_MEASUREMENTS):
    """Use the original midpoint and measured spacing for every target in the plan."""
    axes = axes_for_pair(scan_result)
    if axes is None:
        raise ValueError("Two leg clusters from the same scan are required.")
    mid_x, mid_y = scan_result["target"]
    centers = [scan_result["clusters"][i - 1]["center"] for i in scan_result["selected_clusters"]]
    # Scene +Z points to the person's anatomical left when facing the robot.
    feet = sorted(centers, key=lambda p: axes.z.dot(Vector3(*p, 0)), reverse=True)
    spacing = axes.z.dot(Vector3(feet[0][0] - feet[1][0], feet[0][1] - feet[1][1], 0))
    if spacing < PAIR_MIN_LATERAL_SEPARATION:
        raise ValueError("The leg centers are too closely aligned along the walking direction.")
    targets = []
    for foot, line in sequence:
        advance = line * measurements.step_length_m[0]
        if advance >= math.hypot(mid_x, mid_y):
            raise ValueError("A planned step reaches or passes the robot.")
        lateral = spacing / 2 if foot == "left" else -spacing / 2
        x = mid_x - advance * axes.x.x + lateral * axes.z.x
        y = mid_y - advance * axes.x.y + lateral * axes.z.y
        angles = measurements.angles_to_ground_point(x, y)
        targets.append((foot, x, y, angles))
    return feet, targets


def run(bridge, sequence=SAME_LINE):
    result = capture_pair(bridge)
    if result is None:
        raise ValueError("No fresh leg pair found within 10 seconds.")
    feet, targets = plan_steps(result, sequence)
    print("LiDAR coordinates in meters: x forward, y left.")
    for index, (x, y) in enumerate(feet, 1):
        print(f"Foot {index} ({'left' if index == 1 else 'right'}) cluster mean: ({x:+.3f}, {y:+.3f})")
    x, y = result["target"]
    print(f"Initial midpoint: ({x:+.3f}, {y:+.3f})")
    for number, (foot, x, y, angles) in enumerate(targets, 1):
        pitch, yaw = angles.to_degrees()
        print(f"Step {number}, {foot} foot: floor ({x:+.3f}, {y:+.3f}) m, "
              f"yaw {yaw:+.2f} deg, pitch {pitch:+.2f} deg")


def main(sequence):
    bridge = BridgeClient(os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"))
    try:
        run(bridge, sequence)
    except (OSError, ValueError, RuntimeError) as error:
        sys.exit(f"LiDAR footstep preview failed: {error}")
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == "__main__":
    main(SAME_LINE)
