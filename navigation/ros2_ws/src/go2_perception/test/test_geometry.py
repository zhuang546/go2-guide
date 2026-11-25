"""geometry.pyの単体テスト。ROSなしで実行できる。"""

from math import atan2, cos, pi, sin, hypot
import unittest

import numpy as np

from go2_perception.geometry import (
    crop_obstacles, locate_box, pixel_bearing, quaternion_matrix, transform_points,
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


if __name__ == "__main__":
    unittest.main()
