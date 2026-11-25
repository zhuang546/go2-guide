"""guidance.pyの単体テスト。ROSなしで実行できる。"""

from math import cos, pi, radians, sin
import unittest

import numpy as np

from go2_perception.guidance import classify_turn, yaw_from_quaternion

TURN = radians(30.0)


def line(start, end, step=0.1):
    """startからendまでstep間隔の直線経路。"""
    count = int(round(np.hypot(end[0] - start[0], end[1] - start[1]) / step))
    return [(start[0] + (end[0] - start[0]) * i / count,
             start[1] + (end[1] - start[1]) * i / count) for i in range(count + 1)]


class GuidanceTest(unittest.TestCase):
    def classify(self, path, x, y, yaw=0.0):
        return classify_turn(path, x, y, yaw, 1.5, TURN, 0.5)

    def test_straight(self):
        self.assertEqual(self.classify(line((0, 0), (5, 0)), 0.0, 0.0), "STRAIGHT")

    def test_left_and_right_turn(self):
        left = line((0, 0), (1, 0)) + line((1, 0), (1, 3))[1:]
        right = line((0, 0), (1, 0)) + line((1, 0), (1, -3))[1:]
        self.assertEqual(self.classify(left, 0.5, 0.0), "LEFT")
        self.assertEqual(self.classify(right, 0.5, 0.0), "RIGHT")

    def test_robot_heading_is_considered(self):
        # 経路は+x方向だが、ロボットは+y方向を向いているので右へ曲がる必要がある。
        self.assertEqual(self.classify(line((0, 0), (5, 0)), 0.0, 0.0, pi / 2), "RIGHT")

    def test_arriving_and_no_path(self):
        self.assertEqual(self.classify(line((0, 0), (5, 0)), 4.8, 0.0), "ARRIVING")
        self.assertEqual(self.classify([(0.0, 0.0)], 0.0, 0.0), "NO_PATH")
        self.assertEqual(self.classify([], 0.0, 0.0), "NO_PATH")

    def test_yaw_from_quaternion(self):
        self.assertAlmostEqual(
            yaw_from_quaternion(0.0, 0.0, sin(pi / 8), cos(pi / 8)), pi / 4)

    def test_far_from_endpoint_is_not_arriving(self):
        self.assertNotEqual(self.classify(line((0, 0), (5, 0)), 5.0, 5.0), "ARRIVING")
        self.assertEqual(self.classify(line((0, 0), (5, 0)), 5.0, 5.0), "RIGHT")


if __name__ == "__main__":
    unittest.main()
