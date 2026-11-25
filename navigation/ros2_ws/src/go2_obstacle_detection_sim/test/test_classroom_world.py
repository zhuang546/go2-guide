"""テスト専用データ（架空の教室）と仮想LiDARの単体テスト。ROSのノードは起動しない。

確認すること：
- 架空の教室から作った地図で、壁が占有、出発地・目的地が自由になる。
- ロボットの半径分の余裕を取っても、出発地から目的地まで通れる道がある。
- 仮想LiDARが正しい距離・向きで箱を検出する。
"""

from collections import deque
from math import pi
from os.path import dirname, join
import unittest

import numpy as np

from go2_obstacle_detection_sim.classroom import blocked, lidar_points, load_world, scan_points
from go2_perception.map_builder import FREE, OCCUPIED, build_grid

WORLD = join(dirname(__file__), "..", "worlds", "test_classroom.yaml")
RESOLUTION = 0.05
ROBOT_RADIUS = 0.3


def cell(origin, x, y):
    """地図座標(x, y)の格子(行, 列)。"""
    return (int((y - origin[1]) // RESOLUTION), int((x - origin[0]) // RESOLUTION))


def inflate(mask, cells):
    """maskのTrueの格子を半径cells格子だけ広げる。"""
    rows, cols = mask.shape
    padded = np.pad(mask, cells)
    out = np.zeros_like(mask)
    for dy in range(-cells, cells + 1):
        for dx in range(-cells, cells + 1):
            if dx * dx + dy * dy <= cells * cells:
                out |= padded[cells + dy:cells + dy + rows, cells + dx:cells + dx + cols]
    return out


def reachable(passable, start, goal):
    """passableの格子だけを上下左右に進んでstartからgoalへ行けるか（幅優先探索）。"""
    seen = {start}
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        if (row, col) == goal:
            return True
        for next_cell in ((row + 1, col), (row - 1, col), (row, col + 1), (row, col - 1)):
            r, c = next_cell
            if (0 <= r < passable.shape[0] and 0 <= c < passable.shape[1]
                    and passable[r, c] and next_cell not in seen):
                seen.add(next_cell)
                queue.append(next_cell)
    return False


class ClassroomMapTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = load_world(WORLD)
        # build_mapの既定値と同じ条件で地図にする。
        cls.grid, cls.origin = build_grid(scan_points(cls.world), RESOLUTION,
                                          0.0, 0.05, 0.10, 1.0, 2)

    def test_walls_are_occupied(self):
        _, col = cell(self.origin, 4.0, 0.0)
        self.assertTrue((self.grid[:3, col] == OCCUPIED).any())  # 下の壁

    def test_start_and_goal_are_free(self):
        for pose in (self.world.start, self.world.goal):
            self.assertEqual(self.grid[cell(self.origin, pose["x"], pose["y"])], FREE)

    def test_route_from_start_to_goal_exists(self):
        cells = int(np.ceil(ROBOT_RADIUS / RESOLUTION))
        passable = (self.grid == FREE) & ~inflate(self.grid == OCCUPIED, cells)
        start = cell(self.origin, self.world.start["x"], self.world.start["y"])
        goal = cell(self.origin, self.world.goal["x"], self.world.goal["y"])
        self.assertTrue(reachable(passable, start, goal))


class VirtualLidarTest(unittest.TestCase):
    BOX = np.array([[2.0, -1.0, 3.0, 1.0, 1.0]])  # 前方2mにある幅2m・高さ1mの箱

    def nearest(self, points):
        return points[np.argmin(np.hypot(points[:, 0], points[:, 1]))]

    def test_box_ahead(self):
        points = lidar_points(self.BOX, 0.0, 0.0, 0.0, 360, (0.1,), 8.0)
        np.testing.assert_allclose(self.nearest(points), [2.0, 0.0, 0.1], atol=1e-6)

    def test_robot_heading_rotates_points(self):
        # +y向きのロボットからは、+x側の箱は右（ロボット座標の-y）に見える。
        points = lidar_points(self.BOX, 0.0, 0.0, pi / 2, 360, (0.1,), 8.0)
        np.testing.assert_allclose(self.nearest(points), [0.0, -2.0, 0.1], atol=1e-6)

    def test_low_box_and_out_of_range_make_no_points(self):
        self.assertEqual(len(lidar_points(self.BOX, 0.0, 0.0, 0.0, 360, (1.5,), 8.0)), 0)
        self.assertEqual(len(lidar_points(self.BOX, 0.0, 0.0, 0.0, 360, (0.1,), 1.5)), 0)

    def test_blocked(self):
        self.assertTrue(blocked(self.BOX, 1.8, 0.0, 0.25))
        self.assertFalse(blocked(self.BOX, 1.7, 0.0, 0.25))


if __name__ == "__main__":
    unittest.main()
