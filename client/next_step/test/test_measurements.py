"""Unit conversions, ground targets and shared configuration, without network access."""

from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from next_step.finite_state_machine.states.laser_aiming_left_state import LaserAimingLeftState
from next_step.finite_state_machine.states.laser_aiming_right_state import LaserAimingRightState
from next_step.measurements import (
    Measurements, cm_to_m, mm_to_m, m_to_cm,
    degrees_to_radians, radians_to_degrees,
)


class MeasurementsTests(unittest.TestCase):
    def test_level_reference_with_vertical_sensor_offset(self):
        for height, offset in ((0.297, 0.1095), (0.315, 0.1275), (0.330, 0.1425)):
            config = Measurements(laser_height_m=height)
            self.assertAlmostEqual(config.laser_above_lidar_m, offset)
            for lateral in (-0.2, 0.0, 0.2):
                angles = config.level_reference_angles(2.27, lateral)
                self.assertAlmostEqual(angles.yaw_rad, math.atan2(lateral, 2.27))
                self.assertEqual(angles.pitch_rad, 0.0)

    def test_unit_conversions(self):
        self.assertEqual(cm_to_m(227.5), 2.275)
        self.assertEqual(mm_to_m(330), 0.33)
        self.assertAlmostEqual(m_to_cm(0.214), 21.4)
        self.assertAlmostEqual(degrees_to_radians(-90), -math.pi / 2)
        self.assertAlmostEqual(radians_to_degrees(math.pi), 180)
        for convert in (cm_to_m, mm_to_m, m_to_cm, degrees_to_radians, radians_to_degrees):
            for value in (math.nan, math.inf, -math.inf):
                with self.subTest(convert=convert, value=value), self.assertRaises(ValueError):
                    convert(value)

    def test_individual_formulas_for_a_25_cm_right_step(self):
        config = Measurements()
        forward = config.longitudinal_distance_m(0.25)
        lateral = config.lateral_offset_m("right", 0.375)
        self.assertAlmostEqual(forward, 2.025)
        self.assertEqual(lateral, 0.1875)
        self.assertEqual(config.lateral_offset_m("left", 0.375), -lateral)
        ground = config.ground_distance_m(forward, lateral)
        self.assertAlmostEqual(ground, 2.034, places=3)
        self.assertAlmostEqual(math.degrees(config.horizontal_angle_rad(forward, lateral)), 5.29, places=2)
        self.assertAlmostEqual(math.degrees(config.vertical_angle_rad(ground)), -8.31, places=2)

    def test_default_limits_match_documented_geometry(self):
        config = Measurements()
        near, far = config.target_distance_bounds_m()
        self.assertAlmostEqual(near, 1.775)
        self.assertAlmostEqual(far, 2.025)
        pitch, yaw = config.laser_angle_limits("left").to_degrees()
        self.assertAlmostEqual(pitch[0], -9.47591877296818)
        self.assertAlmostEqual(pitch[1], -8.281897604122614)
        self.assertAlmostEqual(yaw[0], -8.0170930737)
        self.assertAlmostEqual(yaw[1], -3.5322945839)
        right_pitch, right_yaw = config.laser_angle_limits("right").to_degrees()
        self.assertEqual(pitch, right_pitch)
        self.assertEqual(right_yaw, (-yaw[1], -yaw[0]))

    def test_rays_land_on_future_foot_positions_and_remain_within_limits(self):
        for config in (Measurements(), Measurements(laser_height_m=0.4, person_distance_m=2.5,
                                                    foot_spacing_m=(0.2, 0.4), step_length_m=(0.1, 0.5))):
            for foot, sign in (("left", -1), ("right", 1)):
                limits = config.laser_angle_limits(foot)
                for i in range(5):
                    step = config.step_length_m[0] + i / 4 * (config.step_length_m[1] - config.step_length_m[0])
                    for j in range(5):
                        spacing = config.foot_spacing_m[0] + j / 4 * (config.foot_spacing_m[1] - config.foot_spacing_m[0])
                        angles = config.laser_angles(foot, step, spacing)
                        distance = config.laser_height_m / math.tan(-angles.pitch_rad)
                        self.assertAlmostEqual(distance * math.cos(angles.yaw_rad), config.person_distance_m - step)
                        self.assertAlmostEqual(distance * math.sin(angles.yaw_rad), sign * spacing / 2)
                        self.assertLessEqual(limits.pitch_rad[0], angles.pitch_rad)
                        self.assertLessEqual(angles.pitch_rad, limits.pitch_rad[1])
                        self.assertLessEqual(limits.yaw_rad[0], angles.yaw_rad)
                        self.assertLessEqual(angles.yaw_rad, limits.yaw_rad[1])

    def test_invalid_dimensions_and_targets_are_rejected(self):
        for kwargs in ({"laser_height_m": 0}, {"person_distance_m": -1}, {"shin_to_foot_m": math.nan},
                       {"robot_height_m": math.nan}, {"person_height_m": math.inf},
                       {"foot_spacing_m": (0.5, 0.25)}, {"step_length_m": (0.2,)},
                       {"step_length_m": (0.2, 2.275)}, {"foot_spacing_m": (0, 0.5)},
                       {"step_length_m": (0.2, math.inf)}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Measurements(**kwargs)
        config = Measurements()
        for args in (("unknown", .25, .25), ("left", .51, .25), ("left", .24, .25),
                     ("right", .25, .51), ("right", .25, .24), ("left", math.nan, .25)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                config.laser_angles(*args)

    def test_both_states_project_to_the_same_forward_step_from_the_captured_midpoint(self):
        calibration = SimpleNamespace(leg_position_m=(1.65, 0.01))
        config = Measurements()
        for state_type, direction in ((LaserAimingLeftState, -1), (LaserAimingRightState, 1)):
            state = state_type(SimpleNamespace(measurements=config), calibration)
            yaw, pitch = state.compute_next_step_angle()
            ground_range = config.laser_height_m / math.tan(-pitch)
            self.assertAlmostEqual(ground_range * math.cos(yaw), 1.65 - config.shin_to_foot_m - 0.25)
            self.assertAlmostEqual(ground_range * math.sin(yaw), direction * 0.125)
            with patch("builtins.print") as output:
                state.enter()
                state.loop()
                self.assertIn("Step 1 (", output.call_args.args[0])

    def test_initial_distance_fallback_and_unreachable_step(self):
        state = LaserAimingLeftState()
        self.assertEqual(state.hypothensus(0.3, 0.4), 0.5)
        yaw, pitch = state.compute_next_step_angle(0.5, 0.4)
        self.assertAlmostEqual(yaw, math.atan2(-0.2, 2.275 - 0.5))
        self.assertAlmostEqual(pitch, -math.atan2(0.297, math.hypot(1.775, 0.2)))
        # Round-trip from LiDAR floor coordinates using the shared emitter origin (+3 cm, +2 cm, 29.7 cm).
        config = Measurements()
        from next_step.measurements import ground_impact
        for tx, ty in ((1.30, -0.14), (1.05, 0.06), (0.80, -0.10)):
            ix, iy = ground_impact(config.laser_origin_m, config.angles_to_lidar_ground_point(tx, ty))
            self.assertAlmostEqual(ix, tx)
            self.assertAlmostEqual(iy, ty)
        state = LaserAimingLeftState(calibration=SimpleNamespace(leg_position_m=(0.15, 0)))
        with self.assertRaises(ValueError):
            state.compute_next_step_angle()
        with patch("builtins.print") as output:
            state.enter()
            self.assertIn("target unavailable", output.call_args.args[0])


class LaserStateIntegrationTests(unittest.TestCase):
    @patch("builtins.print")
    def test_states_use_same_configuration_and_recalculate_after_replacement(self, _):
        from next_step.finite_state_machine.fsm import FiniteStateMachine
        from next_step.main import Main

        robot = Main()
        fsm = FiniteStateMachine(robot)
        follow, left, right = (fsm.states[i] for i in (1, 3, 4))
        follow.distance_measurements.append(2.275)
        self.assertEqual(follow.adapt_speed(), 0)
        original = left.angles_for_step(0.3, 0.4)
        robot.measurements = replace(robot.measurements, person_distance_m=2.0, laser_height_m=0.4)
        for state in (follow, left, right):
            self.assertIs(state.measurements, robot.measurements)
        self.assertAlmostEqual(follow.adapt_speed(), 0.1375)
        updated = left.angles_for_step(0.3, 0.4)
        self.assertNotEqual(original, updated)
        self.assertLess(updated.pitch_rad, original.pitch_rad)
        self.assertEqual(right.angles_for_step(0.3, 0.4).yaw_rad, -updated.yaw_rad)
        self.assertEqual(left.angle_limits, robot.measurements.laser_angle_limits("left"))
        self.assertEqual(right.angle_limits, robot.measurements.laser_angle_limits("right"))
        self.assertEqual(robot.command, (0, 0))
        self.assertEqual(Main().measurements.person_distance_m, 2.275)


if __name__ == "__main__":
    unittest.main()
