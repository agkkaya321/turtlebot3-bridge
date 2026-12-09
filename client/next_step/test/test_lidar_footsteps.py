"""Exercise the floor plans from LiDAR rays with unequal cluster sizes."""

import math
import unittest
from unittest.mock import Mock, patch

from next_step.axis import capture_pair
from next_step.leg_detection.lidar import analyze_scan
from next_step.lidar_footsteps_same_line import SAME_LINE, plan_steps, run
from next_step.lidar_footsteps_successive import SUCCESSIVE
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
    def test_off_center_pair_with_unequal_point_counts(self):
        scan, expected_feet = scan_with_bands((range(5, 10), range(23, 31)))
        result = analyze_scan(scan)
        mx, my = result["target"]
        self.assertAlmostEqual(mx, 2)
        self.assertAlmostEqual(my, sum(y for x, y in expected_feet) / 2)
        distance = math.hypot(mx, my)
        for scenario in (SAME_LINE, SUCCESSIVE):
            feet, targets = plan_steps(result, scenario)
            for actual, expected in zip(feet, expected_feet, strict=True):
                self.assertAlmostEqual(actual[0], expected[0])
                self.assertAlmostEqual(actual[1], expected[1])
            for (foot, line), (label, x, y, angles) in zip(scenario, targets, strict=True):
                self.assertEqual(label, foot)
                self.assertAlmostEqual((mx*x + my*y) / distance, distance - .25 * line)
                fx, fy = expected_feet[0 if foot == "left" else 1]
                self.assertAlmostEqual(my*x - mx*y, my*fx - mx*fy)
                ground = DEFAULT_MEASUREMENTS.laser_height_m / math.tan(-angles.pitch_rad)
                self.assertAlmostEqual(ground * math.cos(angles.yaw_rad), x)
                self.assertAlmostEqual(ground * math.sin(angles.yaw_rad), y)

    def test_acquisition_retries_missing_and_single_then_freezes_pair(self):
        single, _ = scan_with_bands((range(5, 10),))
        pair, _ = scan_with_bands((range(5, 10), range(23, 31)))
        bridge = Mock(spec=["sensor"])
        bridge.sensor.side_effect = [None, single, pair]
        with patch("next_step.axis.time.sleep"), patch("builtins.print"):
            run(bridge, SUCCESSIVE)
        self.assertEqual(bridge.sensor.call_count, 3)
        bridge.sensor.assert_called_with("scan", max_age=0.5)

    def test_ambiguous_pair_and_timeout(self):
        scan, _ = scan_with_bands((range(4, 9), range(14, 19), range(24, 29)))
        result = analyze_scan(scan)
        self.assertEqual(result["reason"], "ambiguous_target")
        with self.assertRaisesRegex(ValueError, "Two leg clusters"):
            plan_steps(result, SAME_LINE)
        self.assertIsNone(capture_pair(Mock(), timeout=0))
