"""fusion.pyの単体テスト。ROSなしで実行できる。"""

import unittest

from go2_perception.fusion import CloudHistory, DistanceFilter


class CloudHistoryTest(unittest.TestCase):
    def test_nearest_cloud_to_image_time(self):
        history = CloudHistory(keep_s=1.0)
        for stamp in (10.0, 10.1, 10.2, 10.3):
            history.add(stamp, f"cloud{stamp}")
        self.assertEqual(history.nearest(10.17, 0.15)[1], "cloud10.2")
        self.assertIsNone(history.nearest(12.0, 0.15))          # 時計が合っていない点群は使わない

    def test_old_clouds_are_dropped(self):
        history = CloudHistory(keep_s=1.0)
        history.add(0.0, "old")
        history.add(2.0, "new")
        self.assertEqual([cloud for _, cloud in history.items], ["new"])


class DistanceFilterTest(unittest.TestCase):
    def test_single_outlier_is_removed(self):
        f = DistanceFilter(3)
        self.assertEqual(f.update(2.0), 2.0)
        self.assertEqual(f.update(2.1), 2.05)
        self.assertEqual(f.update(0.4), 2.0)                   # 1フレームだけの近すぎる値
        self.assertEqual(f.update(0.45), 0.45)                 # 続けば採用（実際に近づいた）

    def test_missing_frames(self):
        f = DistanceFilter(3)
        f.update(1.0)
        f.update(1.2)
        self.assertEqual(f.update(None), 1.1)                  # 1フレームの欠けは直前の値で補う
        self.assertIsNone(f.update(None))                      # 欠けが続けば距離なし


if __name__ == "__main__":
    unittest.main()
