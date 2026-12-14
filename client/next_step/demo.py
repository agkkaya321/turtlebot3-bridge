"""NextStep FSM demo: user follow -> leg reference capture -> 3+1 laser aiming cycle."""

import argparse
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import sys
from time import monotonic
from urllib.request import ProxyHandler, Request, build_opener

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.finite_state_machine.fsm import (
    FiniteStateMachine,
    LASER_AIMING_LEFT,
    LASER_AIMING_RIGHT,
    USER_FOLLOW,
)
from next_step.finite_state_machine.states.calibration_state import REFERENCE_CAPTURE
from next_step.finite_state_machine.states.laser_aiming_state import (
    STEP_HOLD_S,
    STEP_RADIUS_X_M,
    STEP_RADIUS_Z_M,
)
from next_step.finite_state_machine.states.leg_reference_capture_state import CAPTURE_SAMPLES
from next_step.finite_state_machine.states.user_follow_state import (
    ANGLE_TOLERANCE_RAD,
    DISTANCE_TOLERANCE_M,
    STABLE_CYCLES,
)
from next_step.leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD
from next_step.main import Main
from next_step.measurements import DEFAULT_MEASUREMENTS
from next_step.session.history import SessionHistory
from next_step.session.storage import (
    DEFAULT_LIVE_PATH,
    DEFAULT_SESSIONS_PATH,
    clear_live_session,
    save_session,
    write_live_session,
)

LIVE_SYNC_INTERVAL_S = 1.0


def default_ui_url():
    project_root = Path(__file__).resolve().parents[2]
    ui_url_file = project_root / ".local" / "ui-url"
    if ui_url_file.is_file():
        url = ui_url_file.read_text(encoding="utf-8").strip()
        if url:
            return url
    return "http://127.0.0.1:8080"


class DemoRobot(Main):
    """Run the NextStep FSM cycle: user_follow -> capture -> N advancing + 1 gather step -> repeat."""

    def __init__(self,
                 *args,
                 distance_tolerance_m=DISTANCE_TOLERANCE_M,
                 angle_tolerance_rad=ANGLE_TOLERANCE_RAD,
                 center_heading=True,
                 stable_cycles=STABLE_CYCLES,
                 half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD,
                 capture_samples=CAPTURE_SAMPLES,
                 step_radius_x_m=STEP_RADIUS_X_M,
                 step_radius_z_m=STEP_RADIUS_Z_M,
                 step_hold_s=STEP_HOLD_S,
                 steps_per_cycle=3,
                 gather_last_step=True,
                 persist_sessions=True,
                 sessions_path=DEFAULT_SESSIONS_PATH,
                 live_session_path=DEFAULT_LIVE_PATH,
                 **kwargs):
        super().__init__(*args, initial_state=USER_FOLLOW, **kwargs)

        self.distance_tolerance_m = distance_tolerance_m
        self.angle_tolerance_rad = angle_tolerance_rad
        self.center_heading = center_heading
        self.stable_cycles = stable_cycles
        self.half_angle_rad = half_angle_rad
        self.capture_samples = capture_samples
        self.step_radius_x_m = step_radius_x_m
        self.step_radius_z_m = step_radius_z_m
        self.step_hold_s = step_hold_s
        self.steps_per_cycle = steps_per_cycle
        self.gather_last_step = gather_last_step
        self.persist_sessions = persist_sessions
        self.sessions_path = Path(sessions_path)
        self.live_session_path = Path(live_session_path)
        self._last_live_sync = -float("inf")
        self.session_history = SessionHistory()
        self._ui_http = build_opener(ProxyHandler({}))

    def _sync_live_session(self, history=None):
        """Best-effort write of the active session snapshot for the Health UI."""
        if not self.persist_sessions:
            return
        target = self.session_history if history is None else history
        try:
            write_live_session(target, path=self.live_session_path)
            self._last_live_sync = monotonic()
        except OSError:
            pass

    def publish_lidar_overlay(self, payload):
        """Best-effort local POST to the UI server (no Wi-Fi/SSH traffic)."""
        if not self.ui_url:
            return
        url = self.ui_url.rstrip("/") + "/local/lidar_overlay"
        request = Request(
            url,
            data=json.dumps(payload, allow_nan=False).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with self._ui_http.open(request, timeout=0.15):
                pass
        except OSError:
            pass

    def setup(self):
        on_change = self._sync_live_session if self.persist_sessions else None
        self.session_history = SessionHistory(on_change=on_change)
        self._sync_live_session(self.session_history)
        self.fsm = FiniteStateMachine(self)

        user_follow = self.fsm.states[USER_FOLLOW]
        user_follow.distance_tolerance_m = self.distance_tolerance_m
        user_follow.angle_tolerance_rad = self.angle_tolerance_rad
        user_follow.center_heading = self.center_heading
        user_follow.stable_cycles = self.stable_cycles
        user_follow.next_state = REFERENCE_CAPTURE # Next state after user follow is reference state

        ref_capture = self.fsm.states[REFERENCE_CAPTURE]
        ref_capture.half_angle_rad = self.half_angle_rad
        ref_capture.sample_count = self.capture_samples
        ref_capture.next_state = LASER_AIMING_LEFT # Next state after reference capture is defined here

        aim_left = self.fsm.states[LASER_AIMING_LEFT]
        aim_right = self.fsm.states[LASER_AIMING_RIGHT]

        for state, opposite in ((aim_left, LASER_AIMING_RIGHT), (aim_right, LASER_AIMING_LEFT)):
            state.wait_for_step = True
            state.return_home_on_exit = False
            state.step_radius_x_m = self.step_radius_x_m
            state.step_radius_z_m = self.step_radius_z_m
            state.step_hold_s = self.step_hold_s
            state.half_angle_rad = self.half_angle_rad
            state.max_steps = self.steps_per_cycle
            state.gather_last_step = self.gather_last_step
            state.next_state = opposite
            state.after_cycle_state = USER_FOLLOW
            state.finish_on_exit = True

        self.fsm.transition(USER_FOLLOW) # Directly transition to user follow at the beginning

    def loop(self):
        super().loop()
        if self.persist_sessions and monotonic() - self._last_live_sync >= LIVE_SYNC_INTERVAL_S:
            self._sync_live_session(self.session_history)

    def run(self):
        try:
            super().run()
        finally:
            self.publish_lidar_overlay({"active": False})
            if self.persist_sessions:
                try:
                    save_session(self.session_history, path=self.sessions_path)
                except OSError:
                    pass
                try:
                    clear_live_session(path=self.live_session_path)
                except OSError:
                    pass
            self.session_history.print_summary()


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"),
                        help="Bridge HTTP URL (default: BRIDGE_URL or http://127.0.0.1:8000).")
    parser.add_argument("--ui-url", default=default_ui_url(),
                        help="Local UI server URL for the LiDAR axes overlay (default: .local/ui-url or http://127.0.0.1:8080).")
    parser.add_argument("--hz", type=float, default=5.0, help="Control loop frequency in Hz (default: 5).")
    parser.add_argument("--distance", type=float, default=DEFAULT_MEASUREMENTS.person_distance_m,
                        help=f"Target distance to user in meters (default: {DEFAULT_MEASUREMENTS.person_distance_m}).")
    parser.add_argument("--tolerance", type=float, default=DISTANCE_TOLERANCE_M,
                        help=f"Distance tolerance in meters to exit user_follow (default: {DISTANCE_TOLERANCE_M}).")
    parser.add_argument("--angle-tolerance-deg", type=float, default=math.degrees(ANGLE_TOLERANCE_RAD),
                        help=f"Heading tolerance in degrees to face the user midpoint (default: {math.degrees(ANGLE_TOLERANCE_RAD):g}).")
    parser.add_argument("--half-angle-deg", type=float, default=math.degrees(FOOTSTEP_HALF_ANGLE_RAD),
                        help="LiDAR sector half-angle in degrees for leg reference capture (default: 20).")
    parser.add_argument("--capture-samples", type=int, default=CAPTURE_SAMPLES,
                        help=f"Distinct LiDAR scans averaged during leg reference capture (default: {CAPTURE_SAMPLES}).")
    parser.add_argument("--step-radius-x-cm", type=float, default=STEP_RADIUS_X_M * 100,
                        help=f"Ellipse semi-axis along walking axis X in cm (default: {STEP_RADIUS_X_M * 100:g}).")
    parser.add_argument("--step-radius-z-cm", type=float, default=STEP_RADIUS_Z_M * 100,
                        help=f"Ellipse semi-axis along lateral axis Z in cm (default: {STEP_RADIUS_Z_M * 100:g}).")
    parser.add_argument("--step-hold", type=float, default=STEP_HOLD_S,
                        help=f"Seconds a leg cluster must stay inside the raycast zone (default: {STEP_HOLD_S:g}).")
    parser.add_argument("--steps-per-cycle", type=int, default=3,
                        help="Number of advancing steps before the gathering step and user_follow (default: 3).")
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
    if args.capture_samples < 1:
        parser.error("--capture-samples must be at least 1.")
    if args.step_radius_x_cm <= 0:
        parser.error("--step-radius-x-cm must be strictly positive.")
    if args.step_radius_z_cm <= 0:
        parser.error("--step-radius-z-cm must be strictly positive.")
    if args.step_hold <= 0:
        parser.error("--step-hold must be strictly positive.")
    if args.steps_per_cycle < 1:
        parser.error("--steps-per-cycle must be at least 1.")

    measurements = replace(DEFAULT_MEASUREMENTS, person_distance_m=args.distance)
    robot = DemoRobot(
        url=args.url,
        ui_url=args.ui_url,
        hz=args.hz,
        dry_run=args.dry_run,
        measurements=measurements,
        distance_tolerance_m=args.tolerance,
        angle_tolerance_rad=math.radians(args.angle_tolerance_deg),
        center_heading=True,
        stable_cycles=max(1, round(args.hz)),
        half_angle_rad=math.radians(args.half_angle_deg),
        capture_samples=args.capture_samples,
        step_radius_x_m=args.step_radius_x_cm / 100.0,
        step_radius_z_m=args.step_radius_z_cm / 100.0,
        step_hold_s=args.step_hold,
        steps_per_cycle=args.steps_per_cycle,
        gather_last_step=True,
    )
    robot.run()


if __name__ == "__main__":
    main()
