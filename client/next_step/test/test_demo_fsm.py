"""End-to-end offline tests for the NextStep FSM demo sequence."""

import math
import unittest
from unittest.mock import Mock, patch

from next_step.demo import DemoRobot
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


def make_demo_robot(distance=1.5, *, stable_cycles=3, step_radius_m=0.10, step_hold_s=0.50):
    robot = DemoRobot(
        measurements=Measurements(person_distance_m=distance),
        distance_tolerance_m=0.08,
        stable_cycles=stable_cycles,
        step_radius_m=step_radius_m,
        step_hold_s=step_hold_s,
    )
    robot.bridge = Mock(spec=["move_servo", "stop", "velocity", "telemetry"])
    robot.bridge.move_servo.side_effect = lambda a, b, wait=True: {
        axis: {"c": val, "p": val, "ok": True} for axis, val in (("a", a), ("b", b))
    }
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
        robot = make_demo_robot(distance=1.5, stable_cycles=3, step_radius_m=0.10, step_hold_s=0.50)
        robot.setup()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])

        # 1. Approach target distance and exit USER_FOLLOW -> REFERENCE_CAPTURE.
        set_telemetry(robot, legs_scan((2.0, -0.13), (2.0, 0.07), stamp_s=0.1), linear_mps=0.05)
        robot.t = 0.1
        robot.loop()
        self.assertGreater(robot.command[0], 0)

        set_telemetry(robot, legs_scan((1.7, -0.13), (1.7, 0.07), stamp_s=0.5), linear_mps=0.05)
        robot.t = 0.5
        robot.loop()

        ref_left, ref_right = (1.5, -0.13), (1.5, 0.07)
        ref_scan = legs_scan(ref_left, ref_right, stamp_s=1.0)
        robot.fsm.states[USER_FOLLOW].distance_measurements.clear()
        set_telemetry(robot, ref_scan, linear_mps=0.02)
        for step in range(3):
            robot.t = 1.0 + step * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])

        # 2. Stationary capture -> exits REFERENCE_CAPTURE -> LASER_AIMING_LEFT (step 1).
        set_telemetry(robot, ref_scan, linear_mps=0.0, angular_rad_s=0.0)
        robot.t = 2.0
        robot.loop()
        left_state = robot.fsm.states[LASER_AIMING_LEFT]
        right_state = robot.fsm.states[LASER_AIMING_RIGHT]
        self.assertIs(robot.fsm.get_current_state(), left_state)
        self.assertEqual(robot.fsm.calibration.step_index, 1)

        expected_scan = analyze_scan(ref_scan, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD)
        _, targets = plan_steps(expected_scan, (("left", 1), ("right", 2), ("left", 3)),
                                robot.measurements, use_front_foot=True)
        step1_ab = angles_to_servos(targets[0][3].yaw_rad, targets[0][3].pitch_rad)
        step2_ab = angles_to_servos(targets[1][3].yaw_rad, targets[1][3].pitch_rad)
        step3_ab = angles_to_servos(targets[2][3].yaw_rad, targets[2][3].pitch_rad)
        self.assertEqual(robot.bridge.move_servo.call_args_list,
                         [unittest.mock.call(*step1_ab, wait=True)])

        # 3. Clear scan (even with extra background furniture causing ambiguous_target!),
        #    then left foot steps onto Step 1 raycast and holds 0.50 s (not confirmed at 0.40 s).
        chair = (1.5, 0.45)
        self.assertEqual(analyze_scan(legs_scan(ref_left, ref_right, chair))["reason"], "ambiguous_target")
        step1_impact = left_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(ref_left, ref_right, chair, stamp_s=2.2))
        robot.t = 2.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)

        for dt in (2.4, 2.6, 2.8):
            set_telemetry(robot, legs_scan(step1_impact, ref_right, chair, stamp_s=dt))
            robot.t = dt
            robot.loop()
        # Only 0.40 s elapsed (2.4 -> 2.8) < 0.50 s: still in left_state!
        self.assertIs(robot.fsm.get_current_state(), left_state)
        set_telemetry(robot, legs_scan(step1_impact, ref_right, chair, stamp_s=3.0))
        robot.t = 3.0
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
        set_telemetry(robot, legs_scan(step1_impact, ref_right, chair, stamp_s=3.2))
        robot.t = 3.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), right_state)

        for dt in (3.4, 3.6, 3.8, 4.0):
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

        # 5. Left foot steps onto Step 3 raycast -> after 3 steps, returns to USER_FOLLOW!
        step3_impact = left_state.raycast_impact_xy
        set_telemetry(robot, legs_scan(step1_impact, step2_impact, chair, stamp_s=4.2))
        robot.t = 4.2
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), left_state)

        for dt in (4.4, 4.6, 4.8, 5.0):
            set_telemetry(robot, legs_scan(step3_impact, step2_impact, chair, stamp_s=dt))
            robot.t = dt
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])
        self.assertFalse(robot._finished)

        # 6. Robot backs up in USER_FOLLOW, recaptures staggered legs (left forward, right behind),
        #    and Cycle 2 continues with RIGHT planned from the front foot (not midpoint)!
        set_telemetry(robot, legs_scan(step3_impact, step2_impact, stamp_s=5.2))
        robot.t = 5.2
        robot.loop()
        self.assertLess(robot.command[0], 0)  # Backing up since user is closer than 1.50 m.

        staggered_scan = legs_scan((1.45, 0.02), (1.60, 0.19), stamp_s=6.0)
        robot.fsm.states[USER_FOLLOW].distance_measurements.clear()
        set_telemetry(robot, staggered_scan, linear_mps=0.0)
        for step in range(3):
            robot.t = 6.0 + step * 0.2
            robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])
        robot.t = 6.8
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), right_state)
        self.assertEqual(robot.fsm.calibration.step_index, 1)
        # Front foot is at ~1.45 m (vs midpoint 1.525 m), so Step 1 target is ~1.30 m (well ahead of 1.45 m).
        self.assertLess(right_state.target_floor_xy[0], 1.33)

        # 7. Closing the FSM leaves the laser at its aimed rotation (never returns to home).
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
        robot = make_demo_robot(distance=1.5, stable_cycles=1)
        robot.setup()
        ref_scan = legs_scan((1.5, -0.13), (1.5, 0.07), stamp_s=1.0)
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


if __name__ == "__main__":
    unittest.main()
