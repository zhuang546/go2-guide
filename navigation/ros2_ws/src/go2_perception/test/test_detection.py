"""detection.pyの単体テスト。ROSとUltralyticsなしで実行できる。"""

from math import radians
import unittest

import numpy as np

from go2_perception.detection import AnnouncementGate, image_to_bgr, make_event


class DetectionTest(unittest.TestCase):
    def test_rgb_is_converted_to_bgr_and_row_padding_is_ignored(self):
        data = bytes([1, 2, 3, 4, 5, 6, 0, 0])  # 幅2、1行8バイト（末尾2バイトは詰め物）
        image = image_to_bgr("rgb8", 1, 2, 8, data)
        np.testing.assert_array_equal(image, [[[3, 2, 1], [6, 5, 4]]])
        np.testing.assert_array_equal(image_to_bgr("bgr8", 1, 2, 8, data),
                                      [[[1, 2, 3], [4, 5, 6]]])

    def test_unsupported_or_short_image_is_rejected(self):
        self.assertIsNone(image_to_bgr("mono8", 1, 2, 2, bytes(2)))
        self.assertIsNone(image_to_bgr("rgb8", 2, 2, 6, bytes(6)))

    def test_event_side(self):
        self.assertEqual(make_event("chair", 0.9, 1.2, 0.0)["side"], "FRONT")
        self.assertEqual(make_event("chair", 0.9, 1.2, radians(20))["side"], "LEFT")
        self.assertEqual(make_event("chair", 0.9, 1.2, radians(-20))["side"], "RIGHT")
        event = make_event("chair", 0.876, 1.234, radians(10.04))
        self.assertEqual(event, {"label": "chair", "confidence": 0.88,
                                 "distance_m": 1.23, "bearing_deg": 10.0,
                                 "side": "FRONT"})

    def test_gate_suppresses_same_label_during_cooldown(self):
        gate = AnnouncementGate(10.0)
        self.assertTrue(gate.allow("chair", 0.0))
        self.assertFalse(gate.allow("chair", 5.0))
        self.assertTrue(gate.allow("person", 5.0))
        self.assertTrue(gate.allow("chair", 10.0))


if __name__ == "__main__":
    unittest.main()
