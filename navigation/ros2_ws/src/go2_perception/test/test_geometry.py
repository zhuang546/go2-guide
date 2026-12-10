"""geometry.pyの単体テスト。ROSなしで実行できる。"""

from math import atan2, cos, pi, sin, hypot
import unittest

import numpy as np

from go2_perception.geometry import (
    crop_obstacles, locate_box, measure_box, nearest_cluster, pixel_bearing, quaternion_matrix,
    transform_points,
)

# optical frame（x右・y下・z前）からロボット座標系（x前・y左・z上）への回転。
OPTICAL_TO_BASE = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
K = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
SELF_BOX = (-0.40, 0.40, -0.20, 0.20)


class GeometryTest(unittest.TestCase):
    def test_yaw_rotation_and_translation(self):
        rotation = quaternion_matrix(0.0, 0.0, sin(pi / 4), cos(pi / 4))
        moved = transform_points([[1.0, 0.0, 0.0]], rotation, (0.0, 0.0, 0.5))
        np.testing.assert_allclose(moved, [[0.0, 1.0, 0.5]], atol=1e-9)

    def test_zero_quaternion_is_rejected(self):
        with self.assertRaises(ValueError):
            quaternion_matrix(0.0, 0.0, 0.0, 0.0)

    def test_crop_removes_floor_body_and_far_points(self):
        points = np.array([
            [1.0, 0.0, -0.30],  # 床
            [0.2, 0.0, 0.00],   # 自分の体
            [6.0, 0.0, 0.00],   # 遠方
            [1.0, 0.0, 0.00],   # 障害物
        ])
        kept = crop_obstacles(points, -0.20, 0.60, 5.0, SELF_BOX)
        np.testing.assert_allclose(kept, [[1.0, 0.0, 0.0]])

    def test_pixel_left_of_center_has_positive_bearing(self):
        self.assertAlmostEqual(pixel_bearing(320.0, 240.0, K, OPTICAL_TO_BASE), 0.0)
        self.assertAlmostEqual(pixel_bearing(0.0, 240.0, K, OPTICAL_TO_BASE),
                               atan2(320.0, 500.0))
        self.assertLess(pixel_bearing(640.0, 240.0, K, OPTICAL_TO_BASE), 0.0)

    def test_locate_box_uses_nearest_point_inside_sector(self):
        points = np.array([[1.5, 0.1, 0.0], [3.0, 0.0, 0.0], [1.0, 1.0, 0.0]])
        distance, bearing = locate_box((220.0, 100.0, 420.0, 300.0), K,
                                       OPTICAL_TO_BASE, points)
        self.assertAlmostEqual(distance, hypot(1.5, 0.1))
        self.assertAlmostEqual(bearing, atan2(0.1, 1.5))

    def test_projection_uses_vertical_bounds_translation_and_front_of_camera(self):
        # カメラをbaseより左に0.5m、上に0.2m取り付けたケース。
        points = np.array([[2.0, 0.5, 0.2], [1.0, 0.5, 2.0], [-1.0, 0.5, 0.2]])
        distance, bearing = locate_box((300, 220, 340, 260), K, OPTICAL_TO_BASE,
                                       points, (0.0, 0.5, 0.2))
        self.assertAlmostEqual(distance, hypot(2.0, 0.5))
        self.assertAlmostEqual(bearing, atan2(0.5, 2.0))

    def test_locate_box_without_points_or_calibration(self):
        box = (220.0, 100.0, 420.0, 300.0)
        self.assertEqual(locate_box(box, K, OPTICAL_TO_BASE, None), (None, None))
        self.assertEqual(locate_box(box, [0.0] * 9, OPTICAL_TO_BASE,
                                    np.array([[1.0, 0.0, 0.0]])), (None, None))
        self.assertEqual(locate_box(box, K, OPTICAL_TO_BASE,
                                    np.array([[0.0, 2.0, 0.0]])), (None, None))


class FusionGeometryTest(unittest.TestCase):
    """枠内のLiDAR点から人の距離を求める（背景・雑音に引っ張られない）。"""

    BOX = (220.0, 100.0, 420.0, 380.0)

    def test_person_in_front_of_wall_uses_near_cluster_median(self):
        # 人（約2 m）の点4つと、後ろの壁（約5 m）の点4つが同じ枠に入る。平均なら約3.5 mになる。
        person = [[1.98, 0.0, 0.0], [2.01, 0.02, 0.1], [2.03, -0.02, 0.2], [2.05, 0.0, 0.3]]
        wall = [[4.89, 0.0, 0.0], [4.95, 0.0, 0.1], [5.02, 0.0, 0.2], [5.04, 0.0, 0.3]]
        distance, bearing, count = measure_box(self.BOX, K, OPTICAL_TO_BASE, np.array(person + wall),
                                               min_points=3)
        self.assertAlmostEqual(distance, np.median([hypot(x, y) for x, y, _ in person]), places=6)
        self.assertEqual(count, 4)
        self.assertAlmostEqual(bearing, 0.0, places=2)

    def test_single_noise_point_is_ignored(self):
        points = np.array([[0.6, 0.0, 0.0], [2.0, 0.0, 0.0], [2.02, 0.0, 0.1], [2.04, 0.0, 0.2]])
        distance, _, count = measure_box(self.BOX, K, OPTICAL_TO_BASE, points, min_points=3)
        self.assertAlmostEqual(distance, 2.02)
        self.assertEqual(count, 3)

    def test_too_few_points_gives_no_distance(self):
        points = np.array([[2.0, 0.0, 0.0], [2.02, 0.0, 0.1]])
        self.assertEqual(measure_box(self.BOX, K, OPTICAL_TO_BASE, points, min_points=3), (None, None, 0))

    def test_box_edges_are_excluded_by_shrink(self):
        # 枠の右端付近（u≈415）にだけ点がある：枠の中央60%に限ると使わない。
        edge = np.array([[2.0, -0.38, 0.0], [2.0, -0.38, 0.1], [2.0, -0.38, 0.2]])
        self.assertIsNotNone(measure_box(self.BOX, K, OPTICAL_TO_BASE, edge)[0])
        self.assertIsNone(measure_box(self.BOX, K, OPTICAL_TO_BASE, edge, shrink=(0.6, 0.8))[0])

    def test_segmentation_mask_excludes_points_inside_box_but_off_the_person(self):
        # 枠内の手前0.9 mに机の角（u≈370）、2 mに人（u≈320）。枠だけなら机の距離になるが、
        # 人の輪郭（マスク：u 300〜340）上の点だけを使えば人の距離になる。
        desk = np.array([[0.9, -0.09, 0.0], [0.9, -0.09, 0.05], [0.9, -0.09, 0.1]])
        person = np.array([[2.0, 0.0, 0.0], [2.02, 0.0, 0.1], [2.04, 0.0, 0.2]])
        points = np.vstack([desk, person])
        self.assertAlmostEqual(measure_box(self.BOX, K, OPTICAL_TO_BASE, points, min_points=3)[0], hypot(0.9, 0.09))
        mask = np.zeros((480, 640), dtype=bool)
        mask[:, 300:341] = True
        distance, _, count = measure_box(self.BOX, K, OPTICAL_TO_BASE, points, min_points=3, mask=mask)
        self.assertAlmostEqual(distance, 2.02)
        self.assertEqual(count, 3)
        # 画像の外・カメラの後ろの点は無視する。
        behind = np.array([[-1.0, 0.0, 0.0]] * 3)
        self.assertEqual(measure_box(self.BOX, K, OPTICAL_TO_BASE, behind, mask=mask), (None, None, 0))

    def test_nearest_cluster_splits_on_gap(self):
        order = nearest_cluster([5.0, 2.0, 2.1, 0.5, 5.1, 2.2], gap=0.3, min_points=2)
        self.assertEqual(sorted(order.tolist()), [1, 2, 5])
        self.assertEqual(len(nearest_cluster([], 0.3, 1)), 0)

if __name__ == "__main__":
    unittest.main()
