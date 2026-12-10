"""Run the calibration FSM with deterministic camera frames, scans and odometry."""

from dataclasses import replace
import unittest
from unittest.mock import Mock, patch

from next_step.main import Main
from next_step.transform import Transform, Vector3
from .test_user_follow import scan_at

MODULE = "next_step.finite_state_machine.states.calibration_state"
UPRIGHT = ((.61, .29), (.39, .31), (.56, .69), (.44, .71))
LEANING = ((.61, .49), (.39, .51), (.56, .69), (.44, .71))
CENTERED_LEGS = ((-.21, -.08), (.08, .21))


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.clock = self.enterContext(patch(MODULE + ".monotonic", return_value=10.0))
        self.detector = self.enterContext(patch(MODULE + ".PostureDetector")).return_value
        self.detector.status.return_value = {"error": None}
        self.robot = Main(initial_state=5)
        self.odom = self.enterContext(patch.object(self.robot, "pose", return_value={"linear_mps": 0, "angular_rad_s": 0}))
        self.scan = self.enterContext(patch.object(self.robot, "scan", return_value=scan_at(2, CENTERED_LEGS)))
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

    def test_calibration_records_scene_from_same_scan_and_replaces_it_on_restart(self):
        self.enter_capture()
        self.robot.simulate_laser_zero = True
        for t in (10.5, 10.8):
            self.cycle(t)
        self.scan.reset_mock()
        first_pair = {"target": (1.443, -.068), "selected_clusters": [3, 1],
                      "clusters": [{"center": (1.453, .034)}, {"center": (2, -.5)},
                                   {"center": (1.433, -.170)}]}
        with patch(MODULE + ".analyze_scan", return_value=first_pair):
            self.assertEqual(self.cycle(11.1), "laser_zeroing")
        self.scan.assert_called_once_with(max_age=.5)
        axes = self.robot.calibration_axes
        self.assertAlmostEqual(axes.x.x, .999, places=3)
        self.assertEqual(axes.y, Vector3(0, 0, 1))
        self.assertAlmostEqual(axes.z.dot(axes.x), 0)
        transforms = self.robot.transforms
        self.assertIs(transforms["robot"], self.robot.transform)
        self.assertEqual(self.robot.transform.position, Vector3(1, 0, 1))
        self.assertAlmostEqual(self.robot.transform.rotation.y, 92.7, places=1)
        self.assertEqual(transforms["camera"].position, Vector3(1, .33, 1))
        self.assertEqual(transforms["camera"].rotation, self.robot.transform.rotation)
        self.assertAlmostEqual(transforms["user"].position.x, 2.445, places=3)
        self.assertAlmostEqual(transforms["user"].position.z, 1.0)
        self.assertEqual(transforms["user"].rotation, Vector3(0, 270, 0))
        left = axes.project(Vector3(1.433, -.170, 0))
        foot_x = 1 + left.x - self.robot.measurements.shin_to_foot_m
        self.assertEqual(transforms["left_foot"].position, Vector3(foot_x, 0, 1 + left.z))
        self.assertEqual(transforms["left_step_target"].position, Vector3(foot_x - .25, 0, 1 + left.z))
        laser = transforms["laser_home"]
        self.assertEqual(laser.rotation, transforms["camera"].rotation)
        self.assertAlmostEqual(laser.position.x, 1 + .02 * axes.x.y)
        self.assertAlmostEqual(laser.position.z, 1 + .02 * axes.z.y)
        self.assertAlmostEqual(laser.position.y, self.robot.measurements.laser_height_m)

        self.robot.fsm.transition(5)
        self.assertIsNone(self.robot.calibration_axes)
        self.assertIsNone(self.robot.transform)
        self.assertFalse(self.robot.transforms)
        for t in (12, 12.21, 12.42, 12.45, 12.5, 12.8, 13.1):
            self.cycle(t)
        self.assertEqual(self.robot.fsm.current_state.name, "laser_zeroing")
        self.assertAlmostEqual(self.robot.transform.rotation.y, 90.0)

    def test_transform_wraps_only_rotation_components(self):
        position = Vector3(-2, .33, 410)
        transform = Transform(position, Vector3(-5, 360, 725))
        self.assertEqual(transform.position, position)
        self.assertEqual(transform.rotation, Vector3(355, 0, 5))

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
        self.scan.return_value = scan_at(2, CENTERED_LEGS)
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
        self.assertEqual(messages.count("No servo command sent. Verify the saved home. See the UI server terminal for servo A/B feedback."), 1)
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
        self.scan.return_value = scan_at(2, CENTERED_LEGS)
        self.assertEqual(self.cycle(11.8), "laser_zeroing")
        cal = self.robot.fsm.calibration
        self.assertEqual(cal.reference, (((.61, .30), (.39, .30)), ((.56, .70), (.44, .70))))
        self.assertAlmostEqual(cal.distance_m, 2)
        self.assertAlmostEqual(cal.laser_target[0], 0)
        self.assertEqual(cal.laser_target[1], 0)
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

    def enter_mechanical_zero(self):
        self.robot.bridge = Mock()
        self.robot.level_servo_home = True
        self.scan.return_value = scan_at(2)
        self.enter_capture()
        for t in (10.5, 10.8, 11.1):
            self.cycle(t)
        self.assertEqual(self.detector.set_calibration.call_args.args[0]["waiting"], "laser_center")
        self.scan.return_value = scan_at(2, CENTERED_LEGS)
        self.assertEqual(self.cycle(11.2), "laser_zeroing")
        self.robot.bridge.servo_init.assert_called_once_with(attendre=False)

    @patch("builtins.print")
    def test_lateral_reference_from_log_is_rejected_before_zeroing(self, output):
        self.robot.bridge = Mock()
        self.enter_capture()
        # The field log contains a selected point, not the original LiDAR scan.
        side_pair = {"target": (0.129, 1.625), "selected_clusters": [1, 2],
                     "clusters": [{"center": (.029, 1.575)}, {"center": (.229, 1.675)}]}
        with patch(MODULE + ".analyze_scan", return_value=side_pair):
            for t in (10.5, 10.8, 11.1, 11.3):
                self.assertEqual(self.cycle(t), "reference_capture")
        self.assertIsNone(self.robot.fsm.calibration.reference)
        self.assertIsNone(self.robot.fsm.calibration.laser_target)
        self.assertEqual(self.robot.bridge.mock_calls, [])
        self.assertEqual(sum("bearing +85.5 deg" in call.args[0] for call in output.call_args_list), 1)
        self.assertEqual(self.cycle(11.5), "laser_zeroing")

    def test_confirm_saved_home_before_reusing_the_detector(self):
        self.enter_mechanical_zero()
        state = {"connecte": True, "init": [85, 103], "a": {"c": 85, "p": 83, "ok": False},
                 "b": {"c": 103, "p": 103, "ok": True}}
        self.robot.bridge.servo.return_value = state
        self.assertEqual(self.cycle(11.3), "laser_zeroing")
        state["a"].update(ok=True, p=85)
        self.assertEqual(self.cycle(11.9), "posture_checking")
        self.assertTrue(self.robot.fsm.calibration.servo_home_reached)
        self.assertFalse(self.robot.fsm.calibration.simulated_zero)
        self.detector.start.assert_called_once()
        self.robot.bridge.servo_init.assert_called_once()

    def test_wrong_servo_setpoint_cannot_confirm_home(self):
        self.enter_mechanical_zero()
        self.robot.bridge.servo.return_value = {
            "connecte": True, "init": [85, 103], "a": {"c": 95, "p": 95, "ok": True},
            "b": {"c": 103, "p": 103, "ok": True},
        }
        self.assertEqual(self.cycle(11.3), "laser_zeroing")
        self.assertEqual(self.detector.set_calibration.call_args.args[0]["waiting"], "laser_error")

    def test_servo_failure_does_not_confirm_or_repeat_the_order(self):
        self.enter_mechanical_zero()
        self.robot.bridge.servo.side_effect = OSError("ESP unavailable")
        for t in (11.3, 12, 13):
            self.assertEqual(self.cycle(t), "laser_zeroing")
        self.assertEqual(self.detector.set_calibration.call_args.args[0]["waiting"], "laser_error")
        self.assertFalse(self.robot.fsm.calibration.zero_confirmed)
        self.robot.bridge.servo_init.assert_called_once()

    def test_simulation_records_off_center_direction_without_servo_calls(self):
        self.robot.bridge = Mock()
        self.robot.level_servo_home = self.robot.simulate_laser_zero = True
        self.enter_capture()
        self.scan.return_value = scan_at(2, ((.12, .25), (.42, .55)))
        for t in (10.5, 10.8, 11.1, 11.2):
            self.cycle(t)
        yaw, pitch = self.robot.fsm.calibration.laser_target
        self.assertGreater(yaw, 8)
        self.assertEqual(pitch, 0)
        self.assertEqual(self.robot.fsm.current_state.name, "posture_checking")
        self.assertEqual(self.robot.bridge.mock_calls, [])
