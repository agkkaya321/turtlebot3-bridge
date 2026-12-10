"""Check timed foot changes and home recovery without hardware."""

import unittest
from unittest.mock import Mock, patch

from next_step.laser_aiming import laser_aiming_test as laser
from next_step.laser_aiming import laser_aiming_for_successive_footstep as successive
from next_step.measurements import Measurements


class LaserSequenceTests(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.bridge = Mock()
        self.bridge.move_servo.side_effect = self.arrive
        self.sleep = self.enterContext(patch.object(laser.time, "sleep",
                                                   side_effect=lambda seconds: self.events.append(seconds)))
        self.enterContext(patch("builtins.print"))

    def arrive(self, a, b, wait):
        self.assertTrue(wait)
        self.events.append((a, b))
        return {axis: {"c": angle, "p": angle, "ok": True} for axis, angle in (("a", a), ("b", b))}

    def test_holds_start_after_arrival_and_home_separates_targets(self):
        laser.run(self.bridge)
        hold = laser.HOLD_SECONDS
        self.assertEqual(self.events, [(8, 140), (17, 136), hold, (8, 140), hold, (17, 144), hold, (8, 140)])

    def test_successive_steps_advance_after_each_home(self):
        successive.run(self.bridge)
        hold = laser.HOLD_SECONDS
        self.assertEqual(self.events, [
            (8, 140), (17, 136), hold, (8, 140), hold, (18, 144), hold,
            (8, 140), hold, (20, 135), hold, (8, 140),
        ])

    def test_unreachable_third_target_prevents_starting_the_sequence(self):
        with self.assertRaisesRegex(ValueError, "in front of the laser"):
            successive.run(self.bridge, Measurements(person_distance_m=0.75))
        self.assertEqual(self.events, [])

    def test_wrong_home_feedback_prevents_right_aim(self):
        def wrong_home(a, b, wait):
            response = self.arrive(a, b, wait)
            if len(self.events) == 4:
                response["b"]["p"] -= 2
            return response

        self.bridge.move_servo.side_effect = wrong_home
        with self.assertRaisesRegex(RuntimeError, "did not confirm"):
            laser.run(self.bridge)
        self.assertEqual(self.events, [(8, 140), (17, 136), laser.HOLD_SECONDS, (8, 140), (8, 140)])

    def test_interrupt_during_left_hold_returns_home(self):
        self.sleep.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            laser.run(self.bridge)
        self.assertEqual(self.events, [(8, 140), (17, 136), (8, 140)])
