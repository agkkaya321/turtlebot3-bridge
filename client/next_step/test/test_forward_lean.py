"""Exercise the forward-lean heuristic on static normalized landmarks."""

import unittest

from next_step.posture_analysis.posture_score import forward_lean_score, posture_category


class ForwardLeanTests(unittest.TestCase):
    def test_categories_include_exact_cutoffs(self):
        for score, label in [(0, "Poor"), (50, "Poor"), (51, "Moderate"),
                             (75, "Moderate"), (76, "Good"), (100, "Good")]:
            with self.subTest(score=score):
                self.assertEqual(posture_category(score), label)

    def test_monotonic_shortening_and_clamping(self):
        for shoulder_y, score in [(.2, 100), (.3, 100), (.39, 70), (.48, 40), (.6, 0), (.7, 0)]:
            points = ((.6, shoulder_y), (.4, shoulder_y), (.56, .6), (.44, .6))
            with self.subTest(shoulder_y=shoulder_y):
                self.assertEqual(forward_lean_score(points, 1.8), score)

    def test_only_midpoint_separation_and_manual_height_affect_the_score(self):
        points = ((.65, .39), (.35, .43), (.55, .58), (.45, .60))
        self.assertEqual(forward_lean_score(points, 1.8), 60)
        shifted = ((.50, .46), (.40, .46), (.46, .64), (.44, .64))
        self.assertEqual(forward_lean_score(shifted, 1.8), 60)
        self.assertEqual(forward_lean_score(points, 1.5), 72)

    def test_invalid_inputs(self):
        for points, height in [([(.5, .5)] * 3, 1.8), ([(1.1, .5)] * 4, 1.8),
                               ([(.5, float("nan"))] * 4, 1.8), ([(.5, .5)] * 4, 0)]:
            with self.subTest(points=points, height=height), self.assertRaises(ValueError):
                forward_lean_score(points, height)
