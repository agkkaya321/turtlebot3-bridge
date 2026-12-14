"""NextStep step-by-step fast demo: 1 step -> short backup (~25 cm) -> opposite foot -> repeat."""

import argparse
from collections import deque
from dataclasses import replace
import math
import os
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.demo import DemoRobot, default_ui_url
from next_step.finite_state_machine.fsm import USER_FOLLOW
from next_step.finite_state_machine.states.laser_aiming_state import STEP_RADIUS_X_M, STEP_RADIUS_Z_M
from next_step.leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD
from next_step.measurements import DEFAULT_MEASUREMENTS

# Defaults tuned for low-wait incremental walking (Option 2):
# 1 step at a time (no gather step), brisk backup, fewer reference scans and shorter hold.
FAST_DISTANCE_M = 1.50
FAST_DISTANCE_TOLERANCE_M = 0.05
FAST_ANGLE_TOLERANCE_DEG = 3.0
FAST_LINEAR_GAIN = 1.2
FAST_STABLE_CYCLES = 2
FAST_WINDOW_SIZE = 3
FAST_CAPTURE_SAMPLES = 2
FAST_STEP_HOLD_S = 0.30


class FastDemoRobot(DemoRobot):
    """Alternate left/right single steps with a short backup between every step."""

    def __init__(self,
                 *args,
                 distance_tolerance_m=FAST_DISTANCE_TOLERANCE_M,
                 angle_tolerance_rad=math.radians(FAST_ANGLE_TOLERANCE_DEG),
                 stable_cycles=FAST_STABLE_CYCLES,
                 capture_samples=FAST_CAPTURE_SAMPLES,
                 step_hold_s=FAST_STEP_HOLD_S,
                 linear_gain=FAST_LINEAR_GAIN,
                 window_size=FAST_WINDOW_SIZE,
                 steps_per_cycle=1,
                 gather_last_step=False,
                 **kwargs):
        super().__init__(
            *args,
            distance_tolerance_m=distance_tolerance_m,
            angle_tolerance_rad=angle_tolerance_rad,
            stable_cycles=stable_cycles,
            capture_samples=capture_samples,
            step_hold_s=step_hold_s,
            steps_per_cycle=steps_per_cycle,
            gather_last_step=gather_last_step,
            **kwargs,
        )
        self.linear_gain = linear_gain
        self.window_size = max(1, int(window_size))

    def setup(self):
        super().setup()
        user_follow = self.fsm.states[USER_FOLLOW]
        user_follow.linear_gain = self.linear_gain
        user_follow.window_size = self.window_size
        user_follow.distance_measurements = deque(maxlen=self.window_size)
        user_follow.bearing_measurements = deque(maxlen=self.window_size)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"),
                        help="Bridge HTTP URL (default: BRIDGE_URL or http://127.0.0.1:8000).")
    parser.add_argument("--ui-url", default=default_ui_url(),
                        help="Local UI server URL for the LiDAR axes overlay (default: .local/ui-url or http://127.0.0.1:8080).")
    parser.add_argument("--hz", type=float, default=5.0,
                        help="Control loop frequency in Hz (default: 5).")
    parser.add_argument("--distance", type=float, default=FAST_DISTANCE_M,
                        help=f"Target distance to user in meters (default: {FAST_DISTANCE_M}).")
    parser.add_argument("--tolerance", type=float, default=FAST_DISTANCE_TOLERANCE_M,
                        help=f"Distance tolerance in meters to exit user_follow (default: {FAST_DISTANCE_TOLERANCE_M}).")
    parser.add_argument("--angle-tolerance-deg", type=float, default=FAST_ANGLE_TOLERANCE_DEG,
                        help=f"Heading tolerance in degrees to face the user midpoint (default: {FAST_ANGLE_TOLERANCE_DEG:g}).")
    parser.add_argument("--linear-gain", type=float, default=FAST_LINEAR_GAIN,
                        help=f"Proportional gain for forward/backward repositioning (default: {FAST_LINEAR_GAIN:g}).")
    parser.add_argument("--stable-cycles", type=int, default=FAST_STABLE_CYCLES,
                        help=f"Consecutive in-tolerance cycles before leg capture (default: {FAST_STABLE_CYCLES}).")
    parser.add_argument("--half-angle-deg", type=float, default=math.degrees(FOOTSTEP_HALF_ANGLE_RAD),
                        help="LiDAR sector half-angle in degrees for leg reference capture (default: 20).")
    parser.add_argument("--capture-samples", type=int, default=FAST_CAPTURE_SAMPLES,
                        help=f"Distinct LiDAR scans averaged during leg reference capture (default: {FAST_CAPTURE_SAMPLES}).")
    parser.add_argument("--step-radius-x-cm", type=float, default=STEP_RADIUS_X_M * 100,
                        help=f"Ellipse semi-axis along walking axis X in cm (default: {STEP_RADIUS_X_M * 100:g}).")
    parser.add_argument("--step-radius-z-cm", type=float, default=STEP_RADIUS_Z_M * 100,
                        help=f"Ellipse semi-axis along lateral axis Z in cm (default: {STEP_RADIUS_Z_M * 100:g}).")
    parser.add_argument("--step-hold", type=float, default=FAST_STEP_HOLD_S,
                        help=f"Seconds a leg cluster must stay inside the raycast zone (default: {FAST_STEP_HOLD_S:g}).")
    parser.add_argument("--dry-run", action="store_true",
                        help="Disable wheel drive commands while running the FSM.")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not 0 < args.half_angle_deg <= 90:
        parser.error("--half-angle-deg must be greater than 0 and at most 90.")
    if args.tolerance < 0:
        parser.error("--tolerance must be nonnegative.")
    if args.angle_tolerance_deg <= 0:
        parser.error("--angle-tolerance-deg must be strictly positive.")
    if args.linear_gain <= 0:
        parser.error("--linear-gain must be strictly positive.")
    if args.stable_cycles < 1:
        parser.error("--stable-cycles must be at least 1.")
    if args.capture_samples < 1:
        parser.error("--capture-samples must be at least 1.")
    if args.step_radius_x_cm <= 0:
        parser.error("--step-radius-x-cm must be strictly positive.")
    if args.step_radius_z_cm <= 0:
        parser.error("--step-radius-z-cm must be strictly positive.")
    if args.step_hold <= 0:
        parser.error("--step-hold must be strictly positive.")

    measurements = replace(DEFAULT_MEASUREMENTS, person_distance_m=args.distance)
    robot = FastDemoRobot(
        url=args.url,
        ui_url=args.ui_url,
        hz=args.hz,
        dry_run=args.dry_run,
        measurements=measurements,
        distance_tolerance_m=args.tolerance,
        angle_tolerance_rad=math.radians(args.angle_tolerance_deg),
        center_heading=True,
        linear_gain=args.linear_gain,
        stable_cycles=args.stable_cycles,
        half_angle_rad=math.radians(args.half_angle_deg),
        capture_samples=args.capture_samples,
        step_radius_x_m=args.step_radius_x_cm / 100.0,
        step_radius_z_m=args.step_radius_z_cm / 100.0,
        step_hold_s=args.step_hold,
    )
    robot.run()


if __name__ == "__main__":
    main()
