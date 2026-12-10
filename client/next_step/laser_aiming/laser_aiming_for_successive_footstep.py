"""Project three successive footsteps on an empty floor: left, right, left.

Use --dry-run to preview the target depths and servo commands offline.
Set BRIDGE_URL to the HTTP tunnel URL for a hardware run.
"""

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from next_step.laser_aiming.laser_aiming_test import angles_to_servos, run_cli, run_targets
from next_step.measurements import DEFAULT_MEASUREMENTS


def run(bridge, measurements=DEFAULT_MEASUREMENTS):
    advance = measurements.step_length_m[0]
    spacing = measurements.foot_spacing_m[0]
    depth = measurements.person_distance_m
    targets = []
    for number, foot in enumerate(("left", "right", "left"), start=1):
        # Each placement advances from the previous target line, starting at the feet.
        angles = measurements.laser_angles(foot, advance, spacing, person_distance_m=depth)
        depth -= advance
        label = f"Step {number}: {foot} foot, {depth:.3f} m forward of robot"
        targets.append((label, angles_to_servos(angles.yaw_rad, angles.pitch_rad)))
    run_targets(bridge, targets)


if __name__ == "__main__":
    run_cli(run, __doc__)
