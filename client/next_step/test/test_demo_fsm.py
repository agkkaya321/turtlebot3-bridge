"""End-to-end offline tests for the NextStep FSM demo sequence."""

import math
import unittest
from unittest.mock import Mock, patch

from next_step.demo import DemoRobot
from next_step.finite_state_machine.fsm import LASER_AIMING_LEFT, USER_FOLLOW
from next_step.finite_state_machine.states.calibration_state import REFERENCE_CAPTURE
from next_step.laser_aiming.laser_aiming_test import HOME_A, HOME_B, angles_to_servos
from next_step.laser_aiming.footstep_trial import plan_steps
from next_step.leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan
from next_step.measurements import Measurements


def pair_scan(x, left_band=(-0.18, -0.08), right_band=(0.02, 0.12)):
    """Synthetic 360-ray LiDAR scan with two shin-sized clusters in front."""
    ranges = []
    angle_min = -math.pi
    for index in range(360):
        theta = angle_min + math.radians(index)
        y = x * math.tan(theta)
        visible = math.cos(theta) > 0 and any(low < y < high for low, high in (left_band, right_band))
        ranges.append(x / math.cos(theta) if visible else None)
    return {
        "ranges": ranges,
        "angle_min": angle_min,
        "angle_increment": math.radians(1),
        "range_min": 0.12,
        "range_max": 3.5,
    }


def make_demo_robot(distance=1.5, *, stable_cycles=3, hold_seconds=3.0):
    robot = DemoRobot(
        measurements=Measurements(person_distance_m=distance),
        distance_tolerance_m=0.08,
        stable_cycles=stable_cycles,
        hold_seconds=hold_seconds,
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
    def test_full_three_state_sequence_via_exit_transitions(self, _):
        clock = [100.0]
        robot = make_demo_robot(distance=1.5, stable_cycles=3, hold_seconds=3.0)
        robot.setup()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])

        # 1. Far from target -> robot moves forward and stays in USER_FOLLOW.
        set_telemetry(robot, pair_scan(2.0), linear_mps=0.05)
        robot.t = 0.1
        robot.loop()
        self.assertGreater(robot.command[0], 0)
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])

        # 2. Approach smoothly to target distance -> hold stable for 3 cycles -> exit() transitions to REFERENCE_CAPTURE.
        set_telemetry(robot, pair_scan(1.7), linear_mps=0.05)
        robot.t = 0.5
        robot.loop()
        ref_scan = pair_scan(1.5, left_band=(-0.18, -0.08), right_band=(0.02, 0.12))
        robot.fsm.states[USER_FOLLOW].distance_measurements.clear()
        set_telemetry(robot, ref_scan, linear_mps=0.02)
        for step in range(3):
            robot.t = 1.0 + step * 0.1
            robot.loop()

        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])
        self.assertEqual(robot.command, (0.0, 0.0))

        # 3. While still moving, REFERENCE_CAPTURE waits for standstill.
        robot.loop()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[REFERENCE_CAPTURE])

        # 4. Once stationary, REFERENCE_CAPTURE captures the two legs and exit() enters LASER_AIMING_LEFT.
        set_telemetry(robot, ref_scan, linear_mps=0.0, angular_rad_s=0.0)
        with patch("next_step.finite_state_machine.states.laser_aiming_state.monotonic", side_effect=lambda: clock[0]):
            robot.loop()

            self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[LASER_AIMING_LEFT])
            self.assertIsNotNone(robot.fsm.calibration.leg_scan)

            # Check servo command matches plan_steps + angles_to_servos for the left foot.
            expected_scan = analyze_scan(ref_scan, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD)
            _, targets = plan_steps(expected_scan, (("left", 1),), robot.measurements)
            _, _, _, angles = targets[0]
            expected_a, expected_b = angles_to_servos(angles.yaw_rad, angles.pitch_rad)
            self.assertEqual(robot.bridge.move_servo.call_args_list,
                             [unittest.mock.call(expected_a, expected_b, wait=True)])

            # 5. Before 3 s elapsed, laser stays on target and demo does not finish.
            clock[0] = 102.5
            robot.loop()
            self.assertFalse(robot._finished)
            self.assertEqual(robot.bridge.move_servo.call_count, 1)

            # 6. After 3 s elapsed, laser returns to home (8, 140) and robot finishes cleanly.
            clock[0] = 103.0
            robot.loop()
            self.assertTrue(robot._finished)
            self.assertEqual(robot.bridge.move_servo.call_args_list, [
                unittest.mock.call(expected_a, expected_b, wait=True),
                unittest.mock.call(HOME_A, HOME_B, wait=True),
            ])

        # Closing the FSM after completion does not re-send servo commands.
        robot.fsm.close()
        self.assertEqual(robot.bridge.move_servo.call_count, 2)

    def test_close_during_follow_or_capture_does_not_advance_state(self, _):
        robot = make_demo_robot()
        robot.setup()
        robot.fsm.close()
        self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[USER_FOLLOW])
        robot.bridge.move_servo.assert_not_called()

    def test_close_during_laser_hold_returns_laser_home(self, _):
        clock = [50.0]
        robot = make_demo_robot(distance=1.5, stable_cycles=1, hold_seconds=3.0)
        robot.setup()
        ref_scan = pair_scan(1.5)
        set_telemetry(robot, ref_scan, linear_mps=0.0)
        with patch("next_step.finite_state_machine.states.laser_aiming_state.monotonic", side_effect=lambda: clock[0]):
            robot.loop()  # Exits USER_FOLLOW -> REFERENCE_CAPTURE
            robot.loop()  # Exits REFERENCE_CAPTURE -> LASER_AIMING_LEFT (moves to target)
            self.assertIs(robot.fsm.get_current_state(), robot.fsm.states[LASER_AIMING_LEFT])
            self.assertEqual(robot.bridge.move_servo.call_count, 1)
            robot.fsm.close()  # Interrupt during hold -> returns home.
        self.assertEqual(robot.bridge.move_servo.call_count, 2)
        self.assertEqual(robot.bridge.move_servo.call_args_list[-1],
                         unittest.mock.call(HOME_A, HOME_B, wait=True))


if __name__ == "__main__":
    unittest.main()
