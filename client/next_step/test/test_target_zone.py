"""Offline occupancy timing, floor intersections and complete read-only trials."""

import math
import unittest
from unittest.mock import Mock, patch

from next_step.laser_aiming.footstep_trial import run_trial
from next_step.leg_detection.target_zone import TargetZoneDetector
from next_step.laser_aiming.lidar_footsteps_same_line import SAME_LINE
from next_step.laser_aiming.lidar_footsteps_successive import SUCCESSIVE
from next_step.measurements import LaserAngles, ground_impact


class TargetZoneTests(unittest.TestCase):
    def setUp(self):
        self.detector = TargetZoneDetector(0.08)
        self.detector.start_target((0, 0))
        self.clear = [(1, .15), (1, -.15)]
        self.inside = [(0.08, 0)]

    def scan(self, ms, centers):
        return self.detector.update(ms * 1_000_000, centers)

    def test_requires_observed_clear_then_full_hold_and_emits_once(self):
        for ms, centers in [(0, self.inside), (150, self.inside), (300, self.inside),
                            (400, self.clear[:1]), (500, []), (600, self.inside)]:
            self.assertFalse(self.scan(ms, centers).just_confirmed)
        self.scan(700, self.clear)
        self.scan(800, self.inside)
        self.scan(950, self.inside)
        self.assertIsNone(self.scan(950, self.inside))
        self.assertFalse(self.scan(1099, self.inside).just_confirmed)
        self.assertTrue(self.scan(1100, self.inside).just_confirmed)
        self.assertFalse(self.scan(1200, self.inside).just_confirmed)
        self.detector.start_target((0, 0))
        self.assertIsNone(self.scan(1200, self.clear))
        self.assertEqual(self.scan(1300, self.inside).state, "waiting_for_clear")

    def test_interrupted_or_brief_occupancy_never_confirms(self):
        for reason in ("outside", "ambiguous", "stale", "out_of_order", "gap"):
            with self.subTest(reason=reason):
                detector = TargetZoneDetector(0.08)
                detector.start_target((0, 0))
                detector.update(0, self.clear)
                detector.update(10_000_000, self.inside)
                detector.update(200_000_000, self.inside)
                if reason == "outside":
                    detector.update(220_000_000, self.clear)
                elif reason == "ambiguous":
                    detector.update(220_000_000, [])
                elif reason == "stale":
                    detector.update(None, [])
                elif reason == "out_of_order":
                    detector.update(150_000_000, self.inside)
                stamp = 500_000_000 if reason == "gap" else 310_000_000
                obs = detector.update(stamp, self.inside)
                self.assertEqual(obs.occupied_s, 0)
                self.assertFalse(obs.just_confirmed)

    def test_floor_intersection_from_an_offset_origin(self):
        origin = (0.2, -0.3, 0.5)
        x, y = ground_impact(origin, LaserAngles(-math.pi / 4, math.pi / 2))
        self.assertAlmostEqual(x, .2)
        self.assertAlmostEqual(y, .2)
        with self.assertRaises(ValueError):
            ground_impact(origin, LaserAngles(0, 0))


def leg_scan(tick, left_x, right_x):
    # Sample two visible shin surfaces at different depths.
    ranges = []
    for angle in range(-20, 21):
        theta = math.radians(angle / 2)
        hits = [x / math.cos(theta) for x, y in ((left_x, -.15), (right_x, .15))
                if abs(x * math.tan(theta) - y) <= .06]
        ranges.append(min(hits) if hits else None)
    return dict(stamp={"sec": 10 + tick // 10, "nanosec": tick % 10 * 100_000_000},
                ranges=ranges, angle_min=math.radians(-10), angle_increment=math.radians(.5))


class TrialTests(unittest.TestCase):
    def test_full_sequences_from_fresh_scans(self):
        for sequence in (SAME_LINE, SUCCESSIVE):
            with self.subTest(sequence=sequence):
                feet = {"left": 2.0, "right": 2.0}
                frames = []
                def append_scan():
                    frames.append(leg_scan(len(frames), feet["left"], feet["right"]))
                append_scan()
                for foot, line in sequence:
                    append_scan()
                    feet[foot] = 2 - .25 * line
                    for _ in range(4):
                        append_scan()
                bridge = Mock(spec=["sensor"])
                bridge.sensor.side_effect = frames
                with patch("next_step.laser_aiming.footstep_trial.time.sleep"), patch("builtins.print") as log:
                    run_trial(bridge, sequence, radius_m=0.09)
                events = [c.args[0] for c in log.call_args_list if "target_zone_occupied" in c.args[0]]
                self.assertEqual(events, [f"step={i} target_zone_occupied" for i in range(1, len(sequence)+1)])
                self.assertEqual(bridge.sensor.call_count, len(frames))

    def test_missing_stamp_explains_upgrade(self):
        scan = leg_scan(0, 2, 2)
        del scan["stamp"]
        bridge = Mock(spec=["sensor"])
        bridge.sensor.return_value = scan
        with patch("builtins.print"), self.assertRaisesRegex(ValueError, "rebuilt bridge"):
            run_trial(bridge, SAME_LINE)
