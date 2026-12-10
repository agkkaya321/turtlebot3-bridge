"""NextStep FSM demo: user follow -> leg reference capture -> alternating left/right laser aiming."""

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
    LASER_AIMING_RIGHT,
    USER_FOLLOW,
)
from next_step.finite_state_machine.states.calibration_state import REFERENCE_CAPTURE
from next_step.finite_state_machine.states.laser_aiming_state import STEP_HOLD_S, STEP_RADIUS_M
from next_step.finite_state_machine.states.user_follow_state import (
    DISTANCE_TOLERANCE_M,
    STABLE_CYCLES,
)
from next_step.leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD
from next_step.main import Main
from next_step.measurements import DEFAULT_MEASUREMENTS


class DemoRobot(Main):
    """Run the NextStep FSM cycle: user_follow -> capture -> N steps -> user_follow."""

    def __init__(self, *args, distance_tolerance_m=DISTANCE_TOLERANCE_M,
                 stable_cycles=STABLE_CYCLES,
                 half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD,
                 step_radius_m=STEP_RADIUS_M,
                 step_hold_s=STEP_HOLD_S,
                 steps_per_cycle=3, **kwargs):
        super().__init__(*args, initial_state=USER_FOLLOW, **kwargs)
        self.distance_tolerance_m = distance_tolerance_m
        self.stable_cycles = stable_cycles
        self.half_angle_rad = half_angle_rad
        self.step_radius_m = step_radius_m
        self.step_hold_s = step_hold_s
        self.steps_per_cycle = steps_per_cycle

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
        aim_right = self.fsm.states[LASER_AIMING_RIGHT]

        for state, opposite in ((aim_left, LASER_AIMING_RIGHT), (aim_right, LASER_AIMING_LEFT)):
            state.wait_for_step = True
            state.return_home_on_exit = False
            state.step_radius_m = self.step_radius_m
            state.step_hold_s = self.step_hold_s
            state.half_angle_rad = self.half_angle_rad
            state.max_steps = self.steps_per_cycle
            state.next_state = opposite
            state.after_cycle_state = USER_FOLLOW
            state.finish_on_exit = True

        self.fsm.transition(USER_FOLLOW)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"),
                        help="Bridge HTTP URL (default: BRIDGE_URL or http://127.0.0.1:8000).")
    parser.add_argument("--hz", type=float, default=5.0, help="Control loop frequency in Hz (default: 5).")
    parser.add_argument("--distance", type=float, default=DEFAULT_MEASUREMENTS.person_distance_m,
                        help=f"Target distance to user in meters (default: {DEFAULT_MEASUREMENTS.person_distance_m}).")
    parser.add_argument("--tolerance", type=float, default=DISTANCE_TOLERANCE_M,
                        help=f"Distance tolerance in meters to exit user_follow (default: {DISTANCE_TOLERANCE_M}).")
    parser.add_argument("--half-angle-deg", type=float, default=math.degrees(FOOTSTEP_HALF_ANGLE_RAD),
                        help="LiDAR sector half-angle in degrees for leg reference capture (default: 20).")
    parser.add_argument("--step-radius-cm", type=float, default=STEP_RADIUS_M * 100,
                        help=f"Radius around raycast impact to validate a footstep in cm (default: {STEP_RADIUS_M * 100:g}).")
    parser.add_argument("--step-hold", type=float, default=STEP_HOLD_S,
                        help=f"Seconds a leg cluster must stay inside the raycast zone (default: {STEP_HOLD_S:g}).")
    parser.add_argument("--steps-per-cycle", type=int, default=3,
                        help="Number of steps before returning to user_follow (default: 3).")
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
    if args.step_radius_cm <= 0:
        parser.error("--step-radius-cm must be strictly positive.")
    if args.step_hold <= 0:
        parser.error("--step-hold must be strictly positive.")
    if args.steps_per_cycle < 1:
        parser.error("--steps-per-cycle must be at least 1.")

    measurements = replace(DEFAULT_MEASUREMENTS, person_distance_m=args.distance)
    robot = DemoRobot(
        url=args.url,
        hz=args.hz,
        dry_run=args.dry_run,
        measurements=measurements,
        distance_tolerance_m=args.tolerance,
        stable_cycles=max(1, round(args.hz)),
        half_angle_rad=math.radians(args.half_angle_deg),
        step_radius_m=args.step_radius_cm / 100.0,
        step_hold_s=args.step_hold,
        steps_per_cycle=args.steps_per_cycle,
    )
    robot.run()


if __name__ == "__main__":
    main()
