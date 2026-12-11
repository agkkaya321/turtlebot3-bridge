"""Exercise the floor plans from LiDAR rays with unequal cluster sizes."""

import math
from dataclasses import replace
from pathlib import Path
import runpy
import unittest
from unittest.mock import Mock, patch

from next_step.axis import capture_pair
from next_step.laser_aiming.footstep_trial import observe_scan, run_trial
from next_step.laser_aiming.laser_aiming_test import A_ZERO, HOLD_SECONDS
from next_step.leg_detection.cluster_diagnostics import diagnose_clusters, read_candidates
from next_step.leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan
from next_step.laser_aiming.lidar_footsteps_same_line import SAME_LINE, plan_steps, run
from next_step.laser_aiming.lidar_footsteps_successive import SUCCESSIVE
from next_step.measurements import DEFAULT_MEASUREMENTS


def scan_with_bands(bands):
    # Rays at 0.5 degree intervals intersect two shin surfaces at x = 2 m.
    ranges = [None] * 60
    centers = []
    for band in bands:
        points_y = []
        for index in band:
            theta = math.radians(index * 0.5)
            ranges[index] = 2 / math.cos(theta)
            points_y.append(2 * math.tan(theta))
        centers.append((2, sum(points_y) / len(points_y)))
    return {"angle_min": 0, "angle_increment": math.radians(.5), "ranges": ranges}, centers


class LidarFootstepTests(unittest.TestCase):
    def test_successive_project_sends_the_reported_angles_after_one_capture(self):
        result = {"target": (1.448, -.0915), "selected_clusters": [1, 2],
                  "clusters": [{"center": (1.446, -.217)}, {"center": (1.450, .034)}]}
        bridge = Mock(spec=["sensor", "move_servo"])
        bridge.move_servo.side_effect = lambda *, a, b, wait: {
            axis: {"c": value, "p": value, "ok": True} for axis, value in (("a", a), ("b", b))}
        script = Path(__file__).resolve().parents[1] / "laser_aiming" / "lidar_footsteps_successive.py"
        with patch("sys.argv", [str(script), "--project"]), patch("builtins.print"), \
                patch("next_step.laser_aiming.footstep_trial.BridgeClient", return_value=bridge), \
                patch("next_step.laser_aiming.footstep_trial.capture_pair", return_value=result) as capture, \
                patch("next_step.laser_aiming.laser_aiming_test.time.sleep") as hold, patch("builtins.input") as prompt:
            runpy.run_path(str(script), run_name="__main__")
        capture.assert_called_once()
        prompt.assert_not_called()
        bridge.sensor.assert_not_called()
        home = (8, 140)
        expected = [home, (19, 128), home, (24, 144), home, (32, 121), home]
        self.assertEqual([call.kwargs for call in bridge.move_servo.call_args_list],
                         [dict(a=a, b=b, wait=True) for a, b in expected])
        self.assertEqual([call.args for call in hold.call_args_list], [(HOLD_SECONDS,)] * 5)

    def test_same_line_project_sends_the_reported_angles_after_one_capture(self):
        result = {"target": (1.448, -.0915), "selected_clusters": [1, 2],
                  "clusters": [{"center": (1.446, -.217)}, {"center": (1.450, .034)}]}
        bridge = Mock(spec=["sensor", "move_servo"])
        bridge.move_servo.side_effect = lambda *, a, b, wait: {
            axis: {"c": value, "p": value, "ok": True} for axis, value in (("a", a), ("b", b))}
        script = Path(__file__).resolve().parents[1] / "laser_aiming" / "lidar_footsteps_same_line.py"
        with patch("sys.argv", [str(script), "--project"]), patch("builtins.print"), \
                patch("next_step.laser_aiming.footstep_trial.BridgeClient", return_value=bridge), \
                patch("next_step.laser_aiming.footstep_trial.capture_pair", return_value=result) as capture, \
                patch("next_step.laser_aiming.laser_aiming_test.time.sleep") as hold, patch("builtins.input") as prompt:
            runpy.run_path(str(script), run_name="__main__")
        capture.assert_called_once()
        prompt.assert_not_called()
        bridge.sensor.assert_not_called()
        home = (8, 140)
        expected = [home, (19, 128), home, (19, 142), home]
        self.assertEqual([call.kwargs for call in bridge.move_servo.call_args_list],
                         [dict(a=a, b=b, wait=True) for a, b in expected])
        self.assertEqual([call.args for call in hold.call_args_list], [(HOLD_SECONDS,)] * 3)

    def test_both_sector_edges_include_only_whole_clusters(self):
        for sign in (1, -1):
            for band, expected in ((range(36, 41), 1), (range(36, 42), 0), (range(48, 53), 0)):
                with self.subTest(sign=sign, band=band):
                    scan, _ = scan_with_bands((band,))
                    scan["angle_increment"] *= sign
                    self.assertEqual(analyze_scan(scan)["valid_clusters"], 1)
                    sector = analyze_scan(scan, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD)
                    self.assertEqual(sector["valid_clusters"], expected)

    def test_lateral_cluster_excluded_from_acquisition_diagnostic_and_occupancy(self):
        side, _ = scan_with_bands((range(48, 53),))
        pair, _ = scan_with_bands((range(5, 10), range(23, 31)))
        bridge = Mock(spec=["sensor"])
        bridge.sensor.side_effect = [side, pair]
        with patch("next_step.axis.time.sleep"), patch("builtins.print"):
            result = capture_pair(bridge, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD)
        self.assertEqual(result["valid_clusters"], 2)
        self.assertEqual(bridge.sensor.call_count, 2)
        bridge.sensor.side_effect = None
        bridge.sensor.return_value = dict(side, stamp={"sec": 1, "nanosec": 0})
        with patch("builtins.input"), patch("builtins.print") as log, \
                patch("next_step.leg_detection.cluster_diagnostics.time.sleep"):
            diagnose_clusters(bridge)
        self.assertEqual(log.call_args.args[0], "Person: 0 candidates | 4+ pts: none | 5+ pts: none")
        detector = Mock()
        observe_scan(bridge, detector)
        detector.update.assert_called_once_with(1_000_000_000, [])
        self.assertEqual(len(read_candidates(bridge)), 1)  # Full pre-projection clearance scan.

    def test_diagnostic_compares_thresholds_on_the_same_scan(self):
        room, _ = scan_with_bands((range(5, 9),))
        person, _ = scan_with_bands((range(5, 9), range(23, 28)))
        bridge = Mock(spec=["sensor"])
        for threshold in (None, 5):
            bridge.sensor.side_effect = [room, person]
            with patch("builtins.input", return_value=""), patch("builtins.print") as log, \
                    patch("next_step.leg_detection.cluster_diagnostics.time.sleep"):
                diagnose_clusters(bridge, threshold)
            lines = [c.args[0] for c in log.call_args_list]
            expected = "4+ pts: #1,#2 | 5+ pts: #2" if threshold is None else "5+ pts: #2"
            self.assertIn(f"Person: 2 candidates | {expected}", lines)
            self.assertTrue(any("nearest room: 0.00 m" in line for line in lines))
            self.assertEqual(len(lines), 5)

    def test_bad_scan_angles_have_their_own_error(self):
        bridge = Mock(spec=["sensor"])
        bridge.sensor.return_value = {"ranges": [1], "angle_min": 0, "angle_increment": 0}
        with self.assertRaisesRegex(ValueError, "Invalid LiDAR scan angles"):
            read_candidates(bridge)

    def test_project_replays_the_frozen_plan_with_real_servo_api(self):
        scan, _ = scan_with_bands((range(5, 10), range(23, 31)))
        clear_scan = dict(scan, ranges=[4.0] * len(scan["ranges"]))
        for sequence in (SAME_LINE, SUCCESSIVE):
            with self.subTest(sequence=sequence):
                bridge = Mock(spec=["sensor", "move_servo"])
                bridge.sensor.side_effect = [scan, clear_scan]
                def arrived(a, b, wait):
                    self.assertTrue(wait)
                    return {axis: {"c": v, "p": v, "ok": True} for axis, v in (("a", a), ("b", b))}

                bridge.move_servo.side_effect = arrived
                with patch("builtins.input", return_value="PROJECT"), patch("builtins.print"), \
                        patch("next_step.laser_aiming.laser_aiming_test.time.sleep") as sleep:
                    run_trial(bridge, sequence, project=True)
                _, targets = plan_steps(analyze_scan(scan), sequence)
                expected = [(8, 140)]
                for _, _, _, angles in targets:
                    pitch, yaw = angles.to_degrees()
                    expected.extend([(round(A_ZERO - pitch), 140 + round(yaw)), (8, 140)])
                self.assertEqual([(c.kwargs["a"], c.kwargs["b"]) for c in bridge.move_servo.call_args_list], expected)
                self.assertEqual([c.args[0] for c in sleep.call_args_list], [HOLD_SECONDS] * (len(expected) - 2))
                self.assertEqual(bridge.sensor.call_count, 2)

    def test_reported_side_pair_is_outside_pan_travel(self):
        result = {"target": (.114, 1.020), "selected_clusters": [1, 2],
                  "clusters": [{"center": (.033, .776)}, {"center": (.195, 1.264)}]}
        bridge = Mock(spec=["sensor", "move_servo"])
        with patch("next_step.laser_aiming.footstep_trial.capture_pair", return_value=result), patch("builtins.print") as log, \
                patch("builtins.input") as prompt, self.assertRaisesRegex(ValueError, "outside servo travel"):
            # The recorded setpoints predate the empirical shin-to-foot correction.
            run_trial(bridge, SAME_LINE, project=True, measurements=replace(DEFAULT_MEASUREMENTS, shin_to_foot_m=0))
        text = " ".join(call.args[0] for call in log.call_args_list)
        self.assertIn("A=25, B=230", text)
        self.assertIn("A=25, B=222", text)
        prompt.assert_not_called()
        bridge.move_servo.assert_not_called()

    def test_no_projection_on_cancel_missing_scan_or_visible_candidates(self):
        scan, _ = scan_with_bands((range(5, 10), range(23, 31)))
        for answer, final_scan in (("", None), ("PROJECT", None), ("PROJECT", scan)):
            bridge = Mock(spec=["sensor", "move_servo"])
            bridge.sensor.side_effect = [scan, final_scan]
            with patch("builtins.input", return_value=answer), patch("builtins.print") as log:
                if answer:
                    with self.assertRaises(ValueError):
                        run_trial(bridge, SAME_LINE, project=True)
                else:
                    run_trial(bridge, SAME_LINE, project=True)
            bridge.move_servo.assert_not_called()
            if final_scan is not None:
                blockers = [c.args[0] for c in log.call_args_list if "to initial L/R" in c.args[0]]
                self.assertEqual(len(blockers), 2)
                self.assertTrue(all("pts" in msg and "cm wide" in msg for msg in blockers))

    def test_off_center_pair_with_unequal_point_counts(self):
        scan, expected_feet = scan_with_bands((range(5, 10), range(23, 31)))
        result = analyze_scan(scan)
        mx, my = result["target"]
        self.assertAlmostEqual(mx, 2)
        self.assertAlmostEqual(my, sum(y for x, y in expected_feet) / 2)
        distance = math.hypot(mx, my)
        for scenario in (SAME_LINE, SUCCESSIVE):
            feet, targets = plan_steps(result, scenario, replace(DEFAULT_MEASUREMENTS, shin_to_foot_m=.25))
            for actual, expected in zip(feet, expected_feet, strict=True):
                self.assertAlmostEqual(actual[0], expected[0])
                self.assertAlmostEqual(actual[1], expected[1])
            for (foot, line), (label, x, y, angles) in zip(scenario, targets, strict=True):
                self.assertEqual(label, foot)
                self.assertAlmostEqual((mx*x + my*y) / distance, distance - .25 - .25 * line)
                fx, fy = expected_feet[0 if foot == "left" else 1]
                self.assertAlmostEqual(my*x - mx*y, my*fx - mx*fy)
                ground = DEFAULT_MEASUREMENTS.laser_height_m / math.tan(-angles.pitch_rad)
                self.assertAlmostEqual(DEFAULT_MEASUREMENTS.laser_forward_of_lidar_m + ground * math.cos(angles.yaw_rad), x)
                self.assertAlmostEqual(DEFAULT_MEASUREMENTS.laser_left_of_lidar_m + ground * math.sin(angles.yaw_rad), y)

    def test_acquisition_retries_missing_and_single_then_freezes_pair(self):
        single, _ = scan_with_bands((range(5, 10),))
        pair, _ = scan_with_bands((range(5, 10), range(23, 31)))
        bridge = Mock(spec=["sensor"])
        bridge.sensor.side_effect = [None, single, pair]
        with patch("next_step.axis.time.sleep"), patch("builtins.print"):
            run(bridge, SUCCESSIVE)
        self.assertEqual(bridge.sensor.call_count, 3)
        bridge.sensor.assert_called_with("scan", max_age=0.5)

    def test_correction_cannot_place_a_step_past_the_robot(self):
        result = {"target": (.50, 0), "selected_clusters": [1, 2],
                  "clusters": [{"center": (.50, -.10)}, {"center": (.50, .10)}]}
        with self.assertRaisesRegex(ValueError, "reaches or passes"):
            plan_steps(result, SAME_LINE, replace(DEFAULT_MEASUREMENTS, shin_to_foot_m=.25))

    def test_ambiguous_pair_and_timeout(self):
        scan, _ = scan_with_bands((range(4, 9), range(14, 19), range(24, 29)))
        result = analyze_scan(scan)
        self.assertEqual(result["reason"], "ambiguous_target")
        with self.assertRaisesRegex(ValueError, "Two leg clusters"):
            plan_steps(result, SAME_LINE)
        self.assertIsNone(capture_pair(Mock(), timeout=0))
