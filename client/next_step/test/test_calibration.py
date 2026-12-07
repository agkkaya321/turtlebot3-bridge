"""Run the calibration FSM with deterministic camera frames, scans and odometry."""

from dataclasses import replace
import unittest
from unittest.mock import Mock, patch

from next_step.main import Main
from .test_user_follow import scan_at

MODULE = "next_step.finite_state_machine.states.calibration_state"
UPRIGHT = ((.61, .29), (.39, .31), (.56, .69), (.44, .71))
LEANING = ((.61, .49), (.39, .51), (.56, .69), (.44, .71))


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.clock = self.enterContext(patch(MODULE + ".monotonic", return_value=10.0))
        self.detector = self.enterContext(patch(MODULE + ".PostureDetector")).return_value
        self.detector.status.return_value = {"error": None}
        self.robot = Main(initial_state=5)
        self.odom = self.enterContext(patch.object(self.robot, "pose", return_value={"linear_mps": 0, "angular_rad_s": 0}))
        self.scan = self.enterContext(patch.object(self.robot, "scan", return_value=scan_at(2)))
        self.robot.setup()
        self.addCleanup(self.robot.fsm.close)

    def cycle(self, now, stamp=None, points=UPRIGHT):
        self.clock.return_value = now
        self.detector.torso_observation.return_value = None if points is None else (stamp or now, points)
        self.robot.loop()
        return self.robot.fsm.current_state.name

    def enter_capture(self):
        for t in (10, 10.21, 10.42):
            self.assertEqual(self.cycle(t), "repositioning")
        self.assertEqual(self.cycle(10.45), "reference_capture")

    def test_calibration_reads_the_current_manual_height(self):
        state = self.robot.fsm.get_current_state()
        self.assertEqual(state.get_user_height(), 1.80)
        self.robot.measurements = replace(self.robot.measurements, person_height_m=1.65)
        self.assertEqual(state.get_user_height(), 1.65)

    def test_motion_missing_odometry_and_pre_stop_frame_block_capture(self):
        for odom in ({"linear_mps": .1, "angular_rad_s": 0},
                     {"linear_mps": 0, "angular_rad_s": .2}, None):
            self.odom.return_value = odom
            for t in (11, 11.1, 11.2):
                self.assertEqual(self.cycle(t), "repositioning")
        self.odom.return_value = {"linear_mps": 0, "angular_rad_s": 0}
        for t in (12, 12.01, 12.1, 12.22, 12.43, 12.46):
            self.assertEqual(self.cycle(t, stamp=12.1), "repositioning")
        self.assertEqual(self.cycle(12.47), "reference_capture")
        self.odom.return_value["angular_rad_s"] = .1
        self.assertEqual(self.cycle(12.48), "repositioning")
        self.assertIsNone(self.robot.fsm.calibration.reference)

    def test_pose_loss_restarts_with_the_same_camera(self):
        self.enter_capture()
        self.assertEqual(self.cycle(10.5, points=None), "repositioning")
        self.detector.start.assert_called_once()

    @patch("builtins.print")
    def test_console_reports_transitions_and_waits_once(self, output):
        self.enter_capture()
        self.scan.return_value = None
        for t in (10.5, 10.8, 11.1, 11.3):
            self.cycle(t)
        self.scan.return_value = scan_at(2)
        for t in (11.4, 11.5, 11.6):
            self.cycle(t)
        self.robot.simulate_laser_zero = True
        self.cycle(11.7)
        messages = [entry.args[0] for entry in output.call_args_list]
        self.assertEqual([msg for msg in messages if msg.startswith("Entering state:")], [
            "Entering state: reference_capture", "Entering state: laser_zeroing",
            "Entering state: posture_checking",
        ])
        self.assertEqual(messages.count("Pose stable. Waiting for a leg on a fresh LiDAR scan."), 1)
        self.assertEqual(messages.count("Laser zero recorded as a target. Waiting for confirmation."), 1)
        self.assertIn("Upright posture captured. Distance from LiDAR to leg target: 2.00 m.", messages)
        self.assertIn("Laser zero confirmation simulated.", messages)

    def test_calibration_entry_point_reads_telemetry_without_motor_commands(self):
        robot = Main()
        robot.bridge = Mock()
        robot.bridge.telemetry.return_value = {"sensors": {}}
        with patch.object(robot, "loop", side_effect=robot.finish):
            robot.camera_test(calibration=True)
        self.assertEqual(robot.fsm.current_state.name, "repositioning")
        robot.bridge.telemetry.assert_called()
        robot.bridge.velocity.assert_not_called()
        robot.bridge.stop.assert_not_called()
        self.assertFalse(robot.dry_run)

    def test_reference_waits_for_stability_unique_images_and_lidar(self):
        self.enter_capture()
        self.scan.return_value = None
        for t in (10.5, 10.7, 10.9):
            self.cycle(t)
        self.cycle(11.0, points=LEANING)
        self.cycle(11.15)
        self.cycle(11.35)
        self.cycle(11.50, stamp=11.35)
        self.assertEqual(self.robot.fsm.current_state.name, "reference_capture")
        self.cycle(11.68)
        self.assertEqual(self.detector.set_calibration.call_args.args[0]["waiting"], "lidar")
        self.scan.return_value = scan_at(2)
        self.assertEqual(self.cycle(11.8), "laser_zeroing")
        cal = self.robot.fsm.calibration
        self.assertEqual(cal.reference, (((.61, .30), (.39, .30)), ((.56, .70), (.44, .70))))
        self.assertAlmostEqual(cal.distance_m, 2)
        self.assertEqual(cal.laser_target, (0, 0))
        with patch.object(self.robot.fsm.current_state, "reset_laser_to_base") as request_zero:
            self.assertEqual(self.cycle(12), "laser_zeroing")
            request_zero.assert_not_called()
        self.robot.simulate_laser_zero = True
        self.assertEqual(self.cycle(12.1), "posture_checking")
        self.cycle(12.2, points=LEANING)
        status = self.detector.set_calibration.call_args.args[0]
        self.assertTrue(status["simulated_zero"])
        self.assertEqual(status["score"], 50)
        self.cycle(12.3, points=None)
        self.assertIsNone(self.detector.set_calibration.call_args.args[0]["score"])
        self.detector.start.assert_called_once()
        self.robot.fsm.transition(0)
        self.detector.close.assert_called_once()
        self.assertEqual(self.robot.command, (0, 0))
