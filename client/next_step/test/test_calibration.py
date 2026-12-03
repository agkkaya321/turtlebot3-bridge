"""Check manual height configuration without a robot or camera."""

from dataclasses import replace
import unittest

from next_step.main import Main


class CalibrationTests(unittest.TestCase):
    def test_calibration_reads_the_current_manual_height(self):
        robot = Main(initial_state=5)
        robot.setup()
        state = robot.fsm.get_current_state()
        self.assertEqual(state.get_user_height(), 1.80)
        robot.measurements = replace(robot.measurements, person_height_m=1.65)
        self.assertEqual(state.get_user_height(), 1.65)
