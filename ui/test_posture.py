import base64
import unittest
from unittest.mock import patch

from posture import PostureStore


class PostureStoreTests(unittest.TestCase):
    def packet(self, poses=None):
        return {"timestamp_ms": 100_000, "image": base64.b64encode(b"\xff\xd8jpeg\xff\xd9").decode(),
                "poses": poses or []}

    def test_result_expires_even_when_producer_disappears(self):
        store = PostureStore()
        with patch("posture.time.monotonic", return_value=100):
            store.update(self.packet())
            self.assertTrue(store.snapshot()["active"])
        with patch("posture.time.monotonic", return_value=103):
            self.assertIsNone(store.snapshot()["image"])

    def test_delayed_packet_is_not_shown_as_fresh(self):
        store = PostureStore()
        with patch("posture.time.monotonic", return_value=105):
            store.update(self.packet())
            self.assertFalse(store.snapshot()["active"])

    def test_clear_and_empty_detection_remove_points(self):
        store = PostureStore()
        pose = [{"x": .5, "y": .5, "visibility": .9} for _ in range(33)]
        with patch("posture.time.monotonic", return_value=100):
            store.update(self.packet([pose]))
            self.assertEqual(len(store.snapshot()["poses"][0]), 33)
            store.update(self.packet())
            self.assertEqual(store.snapshot()["poses"], [])
            store.update({"stopped": True})
            self.assertFalse(store.snapshot()["active"])

    def test_invalid_payloads_are_rejected(self):
        for packet in ([], {}, self.packet([[{}]]), {**self.packet(), "image": "invalid"},
                       {**self.packet(), "image": "a" * 700_001},
                       self.packet([[{"x": float("nan"), "y": 0, "visibility": 1}] * 33])):
            with self.subTest(packet=str(packet)[:60]), self.assertRaises(ValueError):
                PostureStore().update(packet)

    def test_calibration_is_visible_without_frames_and_score_expires_independently(self):
        store = PostureStore()
        packet = dict(phase="posture_checking", waiting="tracking", timestamp=100,
                      score=70, score_time=99.9, distance_m=2, simulated_zero=True,
                      reference=[[[.6, .3], [.4, .3]], [[.55, .6], [.45, .6]]], laser_target=[-8.5, 0])
        with patch("posture.time.monotonic", return_value=100):
            store.update_calibration(packet)
            self.assertEqual(store.calibration_snapshot()["score"], 70)
            self.assertEqual(store.calibration_snapshot()["laser_target"], [-8.5, 0])
            with self.assertRaises(ValueError):
                store.update_calibration({**packet, "reference": []})
            for target in ([90.1, 0], [0, 1], [False, 0]):
                with self.assertRaises(ValueError):
                    store.update_calibration({**packet, "laser_target": target})
        with patch("posture.time.monotonic", return_value=101):
            self.assertIsNone(store.calibration_snapshot()["score"])
        with patch("posture.time.monotonic", return_value=103):
            self.assertIsNone(store.calibration_snapshot())
            store.update_calibration({**packet, "timestamp": 103})
            store.update({"stopped": True})
            self.assertIsNone(store.calibration_snapshot())


if __name__ == "__main__":
    unittest.main()
