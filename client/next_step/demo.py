"""NextStep FSM demo: user follow -> leg reference capture -> laser aiming left."""

import argparse
from dataclasses import replace
import math
import os
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.finite_state_machine.fsm import (
    FiniteStateMachine,
    LASER_AIMING_LEFT,
    USER_FOLLOW,
)
from next_step.finite_state_machine.states.calibration_state import REFERENCE_CAPTURE
from next_step.finite_state_machine.states.user_follow_state import (
    DISTANCE_TOLERANCE_M,
    STABLE_CYCLES,
)
from next_step.leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD
from next_step.main import Main
from next_step.measurements import DEFAULT_MEASUREMENTS


class DemoRobot(Main):
    """Run the initial three-state NextStep sequence through the FSM."""

    def __init__(self, *args, distance_tolerance_m=DISTANCE_TOLERANCE_M,
                 stable_cycles=STABLE_CYCLES,
                 half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD,
                 hold_seconds=None, **kwargs):
        super().__init__(*args, initial_state=USER_FOLLOW, **kwargs)
        self.distance_tolerance_m = distance_tolerance_m
        self.stable_cycles = stable_cycles
        self.half_angle_rad = half_angle_rad
        self.hold_seconds = hold_seconds

    def setup(self):
        self.fsm = FiniteStateMachine(self)

        follow = self.fsm.states[USER_FOLLOW]
        follow.distance_tolerance_m = self.distance_tolerance_m
        follow.stable_cycles = self.stable_cycles
        follow.next_state = REFERENCE_CAPTURE

        capture = self.fsm.states[REFERENCE_CAPTURE]
        capture.half_angle_rad = self.half_angle_rad
        capture.next_state = LASER_AIMING_LEFT

        aim_left = self.fsm.states[LASER_AIMING_LEFT]
        aim_left.hold_seconds = self.hold_seconds
        aim_left.finish_on_exit = True

        self.fsm.transition(USER_FOLLOW)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"),
                        help="Bridge HTTP URL (default: BRIDGE_URL or http://127.0.0.1:8000).")
    parser.add_argument("--hz", type=float, default=10.0, help="Control loop frequency in Hz (default: 10).")
    parser.add_argument("--distance", type=float, default=DEFAULT_MEASUREMENTS.person_distance_m,
                        help=f"Target distance to user in meters (default: {DEFAULT_MEASUREMENTS.person_distance_m}).")
    parser.add_argument("--tolerance", type=float, default=DISTANCE_TOLERANCE_M,
                        help=f"Distance tolerance in meters to exit user_follow (default: {DISTANCE_TOLERANCE_M}).")
    parser.add_argument("--half-angle-deg", type=float, default=math.degrees(FOOTSTEP_HALF_ANGLE_RAD),
                        help="LiDAR sector half-angle in degrees for leg reference capture (default: 20).")
    parser.add_argument("--hold-seconds", type=float, default=None,
                        help="Override laser hold duration in seconds (default: HOLD_SECONDS in laser_aiming_test.py).")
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

    measurements = replace(DEFAULT_MEASUREMENTS, person_distance_m=args.distance)
    robot = DemoRobot(
        url=args.url,
        hz=args.hz,
        dry_run=args.dry_run,
        measurements=measurements,
        distance_tolerance_m=args.tolerance,
        half_angle_rad=math.radians(args.half_angle_deg),
        hold_seconds=args.hold_seconds,
    )
    robot.run()


if __name__ == "__main__":
    main()
