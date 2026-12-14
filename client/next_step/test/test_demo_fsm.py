"""End-to-end offline tests for the NextStep FSM demo sequence."""

import io
import math
from pathlib import Path
import tempfile
import unittest
from contextlib import redirect_stdout
from unittest.mock import Mock, patch

from next_step.demo import DemoRobot
from next_step.demo_fast import FastDemoRobot
from next_step.session.storage import load_live_session, load_sessions
from next_step.finite_state_machine.fsm import LASER_AIMING_LEFT, LASER_AIMING_RIGHT, USER_FOLLOW
from next_step.finite_state_machine.states.calibration_state import REFERENCE_CAPTURE
from next_step.laser_aiming.footstep_trial import plan_steps
from next_step.laser_aiming.laser_aiming_test import HOME_A, HOME_B, angles_to_servos
from next_step.leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan
from next_step.measurements import Measurements


def legs_scan(*clusters, stamp_s=None, half_width=0.05):
    """Synthetic 360-ray LiDAR scan with shin-sized clusters at given (x, y) centers."""
    ranges = []
    angle_min = -math.pi
    for index in range(360):
        theta = angle_min + math.radians(index)
        cos_t = math.cos(theta)
        best = None
        if cos_t > 0:
            for lx, ly in clusters:
                y = lx * math.tan(theta)
                if abs(y - ly) < half_width:
                    r = lx / cos_t
                    if best is None or r < best:
                        best = r
        ranges.append(best)
    scan = {
        "ranges": ranges,
        "angle_min": angle_min,
        "angle_increment": math.radians(1),
        "range_min": 0.12,
        "range_max": 3.5,
    }
    if stamp_s is not None:
        sec = int(stamp_s)
        scan["stamp"] = {"sec": sec, "nanosec": round((stamp_s - sec) * 1_000_000_000)}
    return scan


def make_demo_robot(distance=1.5, *, stable_cycles=3, step_radius_x_m=0.18, step_radius_z_m=0.10,
                    step_hold_s=0.50, capture_samples=5, center_heading=True,
                    persist_sessions=False, sessions_path=None, live_session_path=None):
    extra = {"persist_sessions": persist_sessions}
    if sessions_path is not None:
        extra["sessions_path"] = sessions_path
    if live_session_path is not None:
        extra["live_session_path"] = live_session_path
    robot = DemoRobot(
        ui_url=None,
        measurements=Measurements(person_distance_m=distance),
        distance_tolerance_m=0.08,
        stable_cycles=stable_cycles,
        capture_samples=capture_samples,
        center_heading=center_heading,
        step_radius_x_m=step_radius_x_m,
        step_radius_z_m=step_radius_z_m,
        step_hold_s=step_hold_s,
        **extra,
    )
    robot.bridge = Mock(spec=["move_servo", "stop", "velocity", "telemetry"])
    robot.bridge.move_servo.side_effect = lambda a, b, wait=True: {
        axis: {"c": val, "p": val, "ok": True} for axis, val in (("a", a), ("b", b))
    }
    robot.overlays = []
    robot.publish_lidar_overlay = lambda payload: robot.overlays.append(payload)
    return robot


def set_telemetry(robot, scan, *, linear_mps=0.0, angular_rad_s=0.0, age_ms=0):
    robot._telemetry = {
        "sensors": {
            "scan": {"data": scan, "age_ms": age_ms},
            "odom": {"data": {"linear_mps": linear_mps, "angular_rad_s": angular_rad_s}, "age_ms": 0},
        },
        "limits": {"wheel_mps": 0.10},
    }


@patch("builtins.print")
class DemoFsmTests(unittest.TestCase):
    def test_step_detection_alternates_left_right_left_without_returning_home(self, _):
        robot = make_demo_robot(distance=1.5, stable_cycles=3, step_radius_x_m=0.18, step_radius_z_m=0.10,
                                step_hold_s=0.50)
        robot.setup()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])

        # 1. Approach target distance and center heading -> exit USER_FOLLOW -> REFERENCE_CAPTURE.
        set_telemetry(robot, legs_scan((2.0, -0.10), (2.0, 0.10), stamp_s=0.1), linear_mps=0.05)
        robot.t = 0.1
        robot.loop()
        self.assertGreater(robot.command[0], 0)

        set_telemetry(robot, legs_scan((1.7, -0.10), (1.7, 0.10), stamp_s=0.5), linear_mps=0.05)
        robot.t = 0.5
        robot.loop()

        ref_left, ref_right = (1.5, -0.10), (1.5, 0.10)
        ref_scan = legs_scan(ref_left, ref_right, stamp_s=1.0)
        robot.fsm.states[USER_FOLLOW].distance_measurements.clear()
        robot.fsm.states[USER_FOLLOW].bearing_measurements.clear()
        set_telemetry(robot, ref_scan, linear_mps=0.02)
        for step in range(3):
            robot.t = 1.0 + step * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])

        # 2. Stationary capture averages 5 distinct scans -> exits REFERENCE_CAPTURE -> LASER_AIMING_LEFT (step 1).
        for sample in range(5):
            set_telemetry(robot, legs_scan(ref_left, ref_right, stamp_s=2.0 + sample * 0.2),
                          linear_mps=0.0, angular_rad_s=0.0)
            robot.t = 2.0 + sample * 0.2
            robot.loop()
            if sample < 4:
                self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])
        left_state = robot.fsm.states[LASER_AIMING_LEFT]
        right_state = robot.fsm.states[LASER_AIMING_RIGHT]
        self.assertIs(robot.fsm.get_current_state(), left_state)
        self.assertEqual(robot.fsm.calibration.step_index, 1)

        expected_scan = analyze_scan(ref_scan, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD)
        _, targets = plan_steps(
            expected_scan,
            (("left", 1), ("right", 2), ("left", 3), ("right", 3)),
            robot.measurements,
            use_front_foot=True,
        )
        step1_ab = angles_to_servos(targets[0][3].yaw_rad, targets[0][3].pitch_rad)
        step2_ab = angles_to_servos(targets[1][3].yaw_rad, targets[1][3].pitch_rad)
        step3_ab = angles_to_servos(targets[2][3].yaw_rad, targets[2][3].pitch_rad)
        step4_ab = angles_to_servos(targets[3][3].yaw_rad, targets[3][3].pitch_rad)
        self.assertEqual(robot.bridge.move_servo.call_args_list,
                         [unittest.mock.call(*step1_ab, wait=True)])
        # Overlay published with axes, legs, midpoint and Step 1 target.
        self.assertTrue(robot.overlays[-1]["active"])
        self.assertIsNotNone(robot.overlays[-1]["axes"])
        self.assertIsNotNone(robot.overlays[-1]["target"])
        self.assertEqual(robot.overlays[-1]["step"], 1)
        self.assertFalse(robot.overlays[-1]["gather"])

        # 3. Clear scan (even with extra background furniture causing ambiguous_target!),
        #    then left foot steps onto Step 1 raycast and holds 0.50 s (not confirmed at 0.40 s).
        chair = (1.5, 0.45)
        self.assertEqual(analyze_scan(legs_scan(ref_left, ref_right, chair))["reason"], "ambiguous_target")
        step1_impact = left_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(ref_left, ref_right, chair, stamp_s=3.2))
        robot.t = 3.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)

        for dt in (3.4, 3.6, 3.8):
            set_telemetry(robot, legs_scan(step1_impact, ref_right, chair, stamp_s=dt))
            robot.t = dt
            robot.loop()
        # Only 0.40 s elapsed (3.4 -> 3.8) < 0.50 s: still in left_state!
        self.assertIs(robot.fsm.get_current_state(), left_state)
        set_telemetry(robot, legs_scan(step1_impact, ref_right, chair, stamp_s=4.0))
        robot.t = 4.0
        robot.loop()
        # Now 0.60 s >= 0.50 s -> transitioned to LASER_AIMING_RIGHT (step 2).
        self.assertIs(robot.fsm.get_current_state(), right_state)
        self.assertEqual(robot.fsm.calibration.step_index, 2)
        self.assertEqual(robot.bridge.move_servo.call_args_list, [
            unittest.mock.call(*step1_ab, wait=True),
            unittest.mock.call(*step2_ab, wait=True),
        ])

        # 4. Right foot steps onto Step 2 raycast -> transitions back to LASER_AIMING_LEFT (step 3).
        step2_impact = right_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(step1_impact, ref_right, chair, stamp_s=4.2))
        robot.t = 4.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), right_state)

        for dt in (4.4, 4.6, 4.8, 5.0):
            set_telemetry(robot, legs_scan(step1_impact, step2_impact, chair, stamp_s=dt))
            robot.t = dt
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)
        self.assertEqual(robot.fsm.calibration.step_index, 3)
        self.assertEqual(robot.bridge.move_servo.call_args_list, [
            unittest.mock.call(*step1_ab, wait=True),
            unittest.mock.call(*step2_ab, wait=True),
            unittest.mock.call(*step3_ab, wait=True),
        ])

        # 5. Left foot steps onto Step 3 raycast -> Step 4 is the GATHER step (RIGHT on same line 3)!
        step3_impact = left_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(step1_impact, step2_impact, chair, stamp_s=5.2))
        robot.t = 5.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)

        for dt in (5.4, 5.6, 5.8, 6.0):
            set_telemetry(robot, legs_scan(step3_impact, step2_impact, chair, stamp_s=dt))
            robot.t = dt
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), right_state)
        self.assertEqual(robot.fsm.calibration.step_index, 4)
        self.assertTrue(right_state.is_gather_step)
        self.assertEqual(right_state.step_line, 3)
        self.assertTrue(robot.overlays[-1]["gather"])
        self.assertEqual(robot.bridge.move_servo.call_args_list, [
            unittest.mock.call(*step1_ab, wait=True),
            unittest.mock.call(*step2_ab, wait=True),
            unittest.mock.call(*step3_ab, wait=True),
            unittest.mock.call(*step4_ab, wait=True),
        ])

        # 6. Right foot steps onto Step 4 (gather on line 3) -> completes 3+1 cycle -> returns to USER_FOLLOW!
        step4_impact = right_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(step3_impact, step2_impact, chair, stamp_s=6.2))
        robot.t = 6.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), right_state)

        for dt in (6.4, 6.6, 6.8, 7.0):
            set_telemetry(robot, legs_scan(step3_impact, step4_impact, chair, stamp_s=dt))
            robot.t = dt
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])
        self.assertFalse(robot._finished)
        self.assertFalse(robot.overlays[-1]["active"])  # Cleared while driving in USER_FOLLOW.
        self.assertEqual(robot.session_history.step_count, 4)
        self.assertAlmostEqual(robot.session_history.total_distance_m, 0.75)
        self.assertIsNotNone(robot.session_history.average_error_m)
        self.assertLess(robot.session_history.average_error_m, 0.05)
        self.assertEqual(robot.session_history.step_precision_counts, {"Perfect": 4, "Good": 0, "OK": 0})
        self.assertAlmostEqual(robot.session_history.average_step_precision_pct, 100.0)
        self.assertIsNone(robot.session_history.average_posture_score)
        self.assertIsNotNone(robot.session_history.average_step_time_s)
        self.assertGreaterEqual(robot.session_history.average_step_time_s, 0.0)

        # 7. Robot backs up in USER_FOLLOW, recaptures fresh axes/legs (5 scans),
        #    and Cycle 2 resumes with LEFT (opposite of Step 4 RIGHT)!
        set_telemetry(robot, legs_scan(step3_impact, step4_impact, stamp_s=7.2))
        robot.t = 7.2
        robot.loop()
        self.assertLess(robot.command[0], 0)  # Backing up since user is closer than 1.50 m.

        cycle2_scan = legs_scan((1.50, -0.10), (1.50, 0.10), stamp_s=8.5)
        robot.fsm.states[USER_FOLLOW].distance_measurements.clear()
        robot.fsm.states[USER_FOLLOW].bearing_measurements.clear()
        set_telemetry(robot, cycle2_scan, linear_mps=0.0)
        for step in range(3):
            robot.t = 8.5 + step * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])
        for sample in range(5):
            set_telemetry(robot, legs_scan((1.50, -0.10), (1.50, 0.10), stamp_s=9.2 + sample * 0.2),
                          linear_mps=0.0)
            robot.t = 9.2 + sample * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)
        self.assertEqual(robot.fsm.calibration.step_index, 1)
        self.assertFalse(left_state.is_gather_step)

        # 8. Closing the FSM leaves the laser at its aimed rotation (never returns to home).
        robot.fsm.close()
        self.assertNotIn(unittest.mock.call(HOME_A, HOME_B, wait=True),
                         robot.bridge.move_servo.call_args_list)

    def test_close_during_follow_or_capture_does_not_advance_state(self, _):
        robot = make_demo_robot()
        robot.setup()
        robot.fsm.close()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])
        robot.bridge.move_servo.assert_not_called()

    def test_unreachable_later_step_returns_to_user_follow(self, _):
        robot = make_demo_robot(distance=1.5, stable_cycles=1, capture_samples=1)
        robot.setup()
        ref_scan = legs_scan((1.5, -0.10), (1.5, 0.10), stamp_s=1.0)
        set_telemetry(robot, ref_scan, linear_mps=0.0)
        robot.t = 1.0
        robot.loop()  # USER_FOLLOW -> REFERENCE_CAPTURE
        robot.t = 1.2
        robot.loop()  # REFERENCE_CAPTURE -> LASER_AIMING_LEFT (step 1)
        self.assertEqual(robot.bridge.move_servo.call_count, 1)

        # Jump step_index past the robot so the next transition returns to USER_FOLLOW instead of crashing.
        robot.fsm.calibration.step_index = 20
        robot.fsm.transition(LASER_AIMING_RIGHT)
        self.assertFalse(robot._finished)
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])
        self.assertEqual(robot.bridge.move_servo.call_count, 1)

    def test_user_follow_rotates_to_center_off_axis_person_within_wheel_limits(self, _):
        robot = make_demo_robot(distance=1.5, stable_cycles=2, capture_samples=1, center_heading=True)
        robot.setup()

        # Person at good distance (~1.50 m) but shifted to the robot's left (y = +0.18 m, ~+6.8 deg).
        set_telemetry(robot, legs_scan((1.50, 0.08), (1.50, 0.28), stamp_s=0.2))
        robot.t = 0.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])
        self.assertGreater(robot.command[1], 0)  # Turns left toward +y.

        # Combined forward + turn also stays strictly within wheel speed limit (0.10 m/s).
        robot.fsm.states[USER_FOLLOW]._reset()
        set_telemetry(robot, legs_scan((2.00, 0.15), (2.00, 0.35), stamp_s=1.4))
        robot.t = 1.4
        robot.loop()
        linear, angular = robot.command
        self.assertGreater(linear, 0)
        self.assertGreater(angular, 0)
        self.assertLessEqual(abs(linear) + abs(angular) * 0.08, 0.10 + 1e-9)

        # Once centered (y ~ 0, |bearing| <= 1.5 deg) and at target distance, exits to REFERENCE_CAPTURE.
        robot.fsm.states[USER_FOLLOW]._reset()
        set_telemetry(robot, legs_scan((1.50, -0.10), (1.50, 0.10), stamp_s=2.6))
        robot.t = 2.6
        robot.loop()
        robot.t = 2.8
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])

    def test_capture_ignores_duplicate_stamps_and_averages_five_scans(self, _):
        robot = make_demo_robot(distance=1.5, stable_cycles=1, capture_samples=5, center_heading=False)
        robot.setup()
        robot.fsm.transition(REFERENCE_CAPTURE)
        # Repeat the exact same stamp twice -> only counts as 1 sample.
        scan0 = legs_scan((1.48, -0.10), (1.48, 0.10), stamp_s=1.0)
        set_telemetry(robot, scan0, linear_mps=0.0)
        robot.loop()
        robot.loop()
        self.assertEqual(len(robot.fsm.states[REFERENCE_CAPTURE]._samples), 1)
        # Send 4 more distinct scans with symmetric offsets around 1.50 m -> average lands at ~1.50 m.
        for idx, x in enumerate((1.49, 1.50, 1.51, 1.52), start=1):
            set_telemetry(robot, legs_scan((x, -0.10), (x, 0.10), stamp_s=1.0 + idx * 0.2), linear_mps=0.0)
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[LASER_AIMING_LEFT])
        self.assertAlmostEqual(robot.fsm.calibration.leg_position_m[0], 1.50, places=2)

    def test_step_has_no_timeout_and_records_sub_ellipse_precision_tiers(self, _):
        robot = make_demo_robot(distance=1.5, stable_cycles=1, capture_samples=1,
                                step_radius_x_m=0.18, step_radius_z_m=0.10, step_hold_s=0.50)
        robot.setup()
        ref_left, ref_right = (1.5, -0.10), (1.5, 0.10)
        set_telemetry(robot, legs_scan(ref_left, ref_right, stamp_s=1.0), linear_mps=0.0)
        robot.t = 1.0
        robot.loop()  # USER_FOLLOW -> REFERENCE_CAPTURE
        set_telemetry(robot, legs_scan(ref_left, ref_right, stamp_s=1.2), linear_mps=0.0)
        robot.t = 1.2
        robot.loop()  # REFERENCE_CAPTURE -> LASER_AIMING_LEFT (step 1)

        left_state = robot.fsm.states[LASER_AIMING_LEFT]
        right_state = robot.fsm.states[LASER_AIMING_RIGHT]
        step1_impact = left_state.raycast_impact_xy

        # Stay outside the ellipse for 60 seconds: no timeout, still waiting for step 1.
        for t in (2.0, 20.0, 40.0, 62.0):
            set_telemetry(robot, legs_scan(ref_left, ref_right, stamp_s=t))
            robot.t = t
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)
        self.assertEqual(robot.session_history.step_count, 0)

        # Land in middle sub-ellipse ("Good"): +13 cm along X (0.13 / 0.18 = 0.722 in (0.60, 0.85]).
        good_pos = (step1_impact[0] + 0.13, step1_impact[1])
        for t in (63.0, 63.3, 63.6):
            set_telemetry(robot, legs_scan(good_pos, ref_right, stamp_s=t))
            robot.t = t
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), right_state)
        self.assertEqual(robot.session_history.steps[0].precision_tier, "Good")
        self.assertAlmostEqual(robot.session_history.steps[0].precision_score_pct, 75.0)

        # Step 2 lands in outer sub-ellipse ("OK"): +16.5 cm along X (0.165 / 0.18 = 0.917 in (0.85, 1.0]).
        step2_impact = right_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(good_pos, ref_right, stamp_s=64.0))
        robot.t = 64.0
        robot.loop()
        ok_pos = (step2_impact[0] + 0.165, step2_impact[1])
        for t in (64.2, 64.5, 64.8):
            set_telemetry(robot, legs_scan(good_pos, ok_pos, stamp_s=t))
            robot.t = t
            robot.loop()
        self.assertEqual(robot.session_history.step_count, 2)
        self.assertEqual(robot.session_history.steps[1].precision_tier, "OK")
        self.assertAlmostEqual(robot.session_history.steps[1].precision_score_pct, 50.0)
        self.assertEqual(robot.session_history.step_precision_counts, {"Perfect": 0, "Good": 1, "OK": 1})
        self.assertAlmostEqual(robot.session_history.average_step_precision_pct, 62.5)


class DemoSessionSummaryTests(unittest.TestCase):
    def test_ctrl_c_interrupt_prints_session_summary(self):
        robot = make_demo_robot()
        robot.dry_run = True
        robot.bridge.telemetry.return_value = {
            "sensors": {"scan": {"data": legs_scan((1.5, -0.10), (1.5, 0.10), stamp_s=1.0), "age_ms": 0}},
            "limits": {"wheel_mps": 0.10},
        }

        def interrupt_on_loop():
            robot.session_history.record_step(
                foot="left", step_number=1, gather=False, distance_m=0.25, error_m=0.03, duration_s=1.8
            )
            raise KeyboardInterrupt

        robot.loop = interrupt_on_loop
        buffer = io.StringIO()
        with redirect_stdout(buffer):
            robot.run()

        output = buffer.getvalue()
        self.assertIn("Stop requested (Ctrl+C).", output)
        self.assertIn("=== Session Summary ===", output)
        self.assertIn("Steps completed : 1", output)
        self.assertIn("Distance walked : 0.25 m", output)
        self.assertIn("Laser accuracy  : 3.0 cm avg offset (min 3.0 cm, max 3.0 cm)", output)
        self.assertIn("Avg step time   : 1.80 s", output)

    def test_demo_persists_live_and_completed_session_to_disk(self):
        with tempfile.TemporaryDirectory() as tmp:
            sessions_path = Path(tmp) / "sessions.json"
            live_path = Path(tmp) / "live_session.json"
            robot = make_demo_robot(
                persist_sessions=True,
                sessions_path=sessions_path,
                live_session_path=live_path,
            )
            robot.dry_run = True
            robot.bridge.telemetry.return_value = {
                "sensors": {"scan": {"data": legs_scan((1.5, -0.10), (1.5, 0.10), stamp_s=1.0), "age_ms": 0}},
                "limits": {"wheel_mps": 0.10},
            }

            live_snapshot = {}

            def record_then_interrupt():
                robot.session_history.record_step(
                    foot="left", step_number=1, gather=False, distance_m=0.25,
                    error_m=0.02, duration_s=1.4, normalized_distance=0.2,
                )
                live_snapshot["during"] = load_live_session(live_path)
                raise KeyboardInterrupt

            robot.loop = record_then_interrupt
            with redirect_stdout(io.StringIO()):
                robot.run()

            self.assertIsNotNone(live_snapshot["during"])
            self.assertTrue(live_snapshot["during"]["live"])
            self.assertEqual(live_snapshot["during"]["step_count"], 1)
            self.assertAlmostEqual(live_snapshot["during"]["average_step_precision_pct"], 100.0)

            # After exit, live file is cleared and session is persisted to sessions.json.
            self.assertIsNone(load_live_session(live_path))
            saved = load_sessions(sessions_path)
            self.assertEqual(len(saved), 1)
            self.assertFalse(saved[0]["live"])
            self.assertEqual(saved[0]["step_count"], 1)
            self.assertAlmostEqual(saved[0]["total_distance_m"], 0.25)


@patch("builtins.print")
class FastDemoTests(unittest.TestCase):
    def test_step_by_step_fast_demo_alternates_left_and_right_with_short_backups(self, _):
        robot = FastDemoRobot(
            ui_url=None,
            measurements=Measurements(person_distance_m=1.5),
            persist_sessions=False,
        )
        robot.bridge = Mock(spec=["move_servo", "stop", "velocity", "telemetry"])
        robot.bridge.move_servo.side_effect = lambda a, b, wait=True: {
            axis: {"c": val, "p": val, "ok": True} for axis, val in (("a", a), ("b", b))
        }
        robot.overlays = []
        robot.publish_lidar_overlay = lambda payload: robot.overlays.append(payload)
        robot.setup()

        user_follow = robot.fsm.states[USER_FOLLOW]
        left_state = robot.fsm.states[LASER_AIMING_LEFT]
        right_state = robot.fsm.states[LASER_AIMING_RIGHT]
        self.assertEqual(user_follow.linear_gain, 1.2)
        self.assertEqual(user_follow.window_size, 3)

        # 1. Start 25 cm too close -> fast backup uses higher linear_gain (clamped to wheel limit 0.18).
        robot._telemetry = {
            "sensors": {
                "scan": {"data": legs_scan((1.25, -0.10), (1.25, 0.10), stamp_s=0.2), "age_ms": 0},
                "odom": {"data": {"linear_mps": 0.0, "angular_rad_s": 0.0}, "age_ms": 0},
            },
            "limits": {"wheel_mps": 0.18},
        }
        robot.t = 0.2
        robot.loop()
        self.assertAlmostEqual(robot.command[0], -0.18)

        # 2. Reach 1.50 m and hold 2 cycles -> REFERENCE_CAPTURE -> 2 scans -> LASER_AIMING_LEFT.
        user_follow.distance_measurements.clear()
        user_follow.bearing_measurements.clear()
        ref_left, ref_right = (1.50, -0.10), (1.50, 0.10)
        set_telemetry(robot, legs_scan(ref_left, ref_right, stamp_s=1.0), linear_mps=0.0)
        for idx in range(2):
            robot.t = 1.0 + idx * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])

        for idx in range(2):
            set_telemetry(robot, legs_scan(ref_left, ref_right, stamp_s=1.6 + idx * 0.2), linear_mps=0.0)
            robot.t = 1.6 + idx * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)
        self.assertFalse(left_state.is_gather_step)

        # 3. Left foot steps onto Step 1 raycast and holds 0.30 s -> immediately returns to USER_FOLLOW!
        step1_impact = left_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(ref_left, ref_right, stamp_s=2.0))
        robot.t = 2.0
        robot.loop()
        for dt in (2.2, 2.4, 2.6):
            set_telemetry(robot, legs_scan(step1_impact, ref_right, stamp_s=dt))
            robot.t = dt
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), user_follow)
        self.assertEqual(robot.session_history.step_count, 1)
        self.assertFalse(robot.session_history.steps[0].gather)

        # 4. Short backup (~25 cm) with staggered legs (left 25 cm ahead of right):
        #    midpoint at 1.50 m -> REFERENCE_CAPTURE (2 scans) -> LASER_AIMING_RIGHT!
        staggered_left, staggered_right = (1.375, -0.10), (1.625, 0.10)
        set_telemetry(robot, legs_scan(staggered_left, staggered_right, stamp_s=3.0), linear_mps=0.0)
        for idx in range(2):
            robot.t = 3.0 + idx * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])

        for idx in range(2):
            set_telemetry(robot, legs_scan(staggered_left, staggered_right, stamp_s=3.6 + idx * 0.2), linear_mps=0.0)
            robot.t = 3.6 + idx * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), right_state)

        # 5. Right foot reaches Step 2 -> returns to USER_FOLLOW and queues LASER_AIMING_LEFT next.
        step2_impact = right_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(staggered_left, staggered_right, stamp_s=4.0))
        robot.t = 4.0
        robot.loop()
        for dt in (4.2, 4.4, 4.6):
            set_telemetry(robot, legs_scan(staggered_left, step2_impact, stamp_s=dt))
            robot.t = dt
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), user_follow)
        self.assertEqual(robot.fsm.calibration.next_laser_state, LASER_AIMING_LEFT)
        self.assertEqual(robot.session_history.step_count, 2)
        self.assertAlmostEqual(robot.session_history.total_distance_m, 0.50)
        self.assertTrue(all(not step.gather for step in robot.session_history.steps))


if __name__ == "__main__":
    unittest.main()
