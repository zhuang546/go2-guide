"""走行エンジン（local_nav.py）と初期位置の対応付けの確認（ROS・実機不要）。教室全体の走行はnavigation/sim/fast.py。"""
import math
from types import SimpleNamespace
import unittest

import numpy as np

from go2_local_nav import PoseBuffer, cloud_xyz, deskew
from initial_pose_anchor import Anchor, apply
from local_nav import FloorEstimator, Follower, LocalNavigator, NavConfig, ObstacleGrid, Planner

W, H, RES = 80, 120, .05     # 4 m × 6 m


def ring(x, y, r=.06, z=(.15, .35, .55), n=8):
    """人の足・机の脚のような細い円柱の表面の点。"""
    return np.array([(x + r * math.cos(a), y + r * math.sin(a), h) for h in z for a in np.linspace(0, 2 * math.pi, n, endpoint=False)])


def blocked(*cells):
    grid = np.zeros((H, W), bool)
    for y0, y1, x0, x1 in cells:
        grid[y0:y1, x0:x1] = True
    return grid


class GridTest(unittest.TestCase):
    def setUp(self):
        self.grid, self.body, self.sensor = ObstacleGrid(W, H, RES), (2., 1., math.pi / 2), (2., 1.3, .36)

    def test_obstacle_survives_frames_without_returns(self):
        """1回の点群はまばらなので、点が来ない回があっても障害物を消さない（上週の経路が揺れた原因）。"""
        leg = ring(2., 3.)
        for i in range(4):
            self.grid.integrate(self.sensor, leg, self.body, i * .07)
        for i in range(4, 60):
            self.grid.integrate(self.sensor, ring(.5, 4.), self.body, i * .07)   # 別の方向だけ見えた
        self.assertTrue(self.grid.occupied()[58:62, 38:42].any())

    def test_ray_passing_through_clears_what_moved_away(self):
        for i in range(4):
            self.grid.integrate(self.sensor, ring(2., 3.), self.body, i * .07)
        wall = np.array([(x, 5., z) for x in np.linspace(1.6, 2.4, 40) for z in np.arange(0., 1.3, .1)])
        floor = np.array([(x, y, 0.) for x in np.linspace(1.6, 2.4, 20) for y in np.linspace(3.2, 4.6, 12)])
        for i in range(4, 40):
            self.grid.integrate(self.sensor, np.vstack([wall, floor]), self.body, i * .07)
        self.assertFalse(self.grid.occupied()[56:64, 36:44].any())

    def test_single_stray_point_and_own_body_are_ignored(self):
        self.grid.integrate(self.sensor, np.array([(2., 3., .4)]), self.body, 0.)
        for i in range(10):
            self.grid.integrate(self.sensor, np.array([(2.27, 1.1, .16)]), self.body, i * .07)     # 右側面のケーブル
        self.assertFalse(self.grid.occupied().any())

    def test_chair_leg_beside_the_body_is_remembered(self):
        for i in range(4):
            self.grid.integrate(self.sensor, ring(1.72, 1.1, r=.013), (2., .2, math.pi / 2), i * .07)      # 手前から見えていた脚
        beyond = np.array([(x, y, z) for x in (.3, .5) for y in np.linspace(.4, 1.4, 30) for z in (.05, .25, .45)])
        for i in range(4, 60):
            points = np.vstack([beyond, ring(1.72, 1.1, r=.013)]) if i % 3 == 0 else beyond                 # 真横に来た。多くの光線は脚の横を抜け、
            self.grid.integrate(self.sensor, points, self.body, i * .07)                                    # ときどき脚に当たる
        self.assertTrue(self.grid.occupied()[20:24, 33:36].any())

    def test_chair_leg_beside_the_robot_at_the_start_is_seen(self):
        """最初から真横にある物は、手前から見る機会がない。左30 cmの脚は、置いたその場で見える。"""
        for i in range(8):
            self.grid.integrate(self.sensor, ring(1.70, 1.1, r=.013), self.body, i * .07)
        self.assertTrue(self.grid.occupied()[20:24, 32:36].any())

    def test_person_who_steps_aside_is_forgotten_but_a_table_top_is_not(self):
        """目の前の人の上半身は、近くではLiDARの視野より高くて光線で消せない。立ち去ったら数秒で上半身も忘れる。天板は残す。"""
        heights = (.15, .25, .35, .45, .55, .65, .75, .85)
        top = np.array([(x, y, .69) for x in np.linspace(2.5, 3.2, 15) for y in np.linspace(1.7, 2.1, 9)])
        for i in range(8):
            self.grid.integrate(self.sensor, np.vstack([ring(2., 1.8, r=.1, z=heights), top]), self.body, i * .07)
        person, table = np.s_[33:39, 37:43], np.s_[34:42, 50:64]
        self.assertTrue(self.grid.occupied()[person].any())
        before = self.grid.occupied()[table].sum()
        floor = np.array([(x, y, 0.) for x in np.linspace(.6, 3.4, 60) for y in np.linspace(1.6, 4.5, 60)])      # 人が去り、床と
        wall = np.array([(x, 5., z) for x in np.linspace(.6, 3.4, 60) for z in np.arange(0., 1.2, .08)])           # 奥の壁が見える
        for i in range(8, 70):
            self.grid.integrate(self.sensor, np.vstack([floor, wall]), self.body, i * .07)
        self.assertFalse(self.grid.occupied()[person].any())
        self.assertGreater(before, 80)
        self.assertEqual(self.grid.occupied()[table].sum(), before)

    def test_floor_is_not_an_obstacle_when_the_body_is_tilted(self):
        rng = np.random.default_rng(0)
        xy = rng.uniform(-3, 3, (800, 2))
        floor = np.column_stack([xy, -.365 + .05 * xy[:, 0] + rng.normal(0, .01, 800)])       # 約3度の傾き
        estimator = FloorEstimator()
        for _ in range(5):
            heights = estimator.heights(floor)
        self.assertLess(np.abs(heights).max(), .08)


class PlannerTest(unittest.TestCase):
    def test_path_always_exists_and_prefers_the_gap(self):
        planner = Planner(W, H, RES)
        planner.update(blocked((58, 62, 0, 50)), (2., 5.))           # 右側だけ空いている
        path = planner.path_from(2., 1.)
        self.assertTrue((path[np.abs(path[:, 1] - 3.) < .1, 0] > 2.7).all())
        planner.update(blocked((58, 62, 0, W)), (2., 5.))            # 完全に塞がっている
        self.assertGreater(len(planner.path_from(2., 1.)), 10)

    def test_occupied_goal_is_replaced_and_does_not_jump(self):
        planner = Planner(W, H, RES)
        planner.update(blocked((98, 102, 38, 42)), (2., 5.))
        first = planner.effective_goal()
        self.assertTrue(planner.goal_blocked() and .2 < math.dist(first, (2., 5.)) < 1.2)
        planner.update(blocked((97, 102, 38, 43)), (2., 5.))         # 足の見え方が少し変わった
        self.assertEqual(planner.effective_goal(), first)
        planner.update(blocked(), (2., 5.))
        self.assertFalse(planner.goal_blocked())

    def test_similar_routes_do_not_alternate(self):
        planner = Planner(W, H, RES)
        planner.update(blocked((58, 62, 30, 50)), (2., 5.))
        path = planner.path_from(2., 1.)
        side = path[len(path) // 2, 0] > 2.
        for shift in (-1, 1, -1, 1):
            planner.update(blocked((58, 62, 30 + shift, 50 + shift)), (2., 5.), path)
            path = planner.path_from(2., 1.)
            self.assertEqual(path[len(path) // 2, 0] > 2., side)


class FollowerTest(unittest.TestCase):
    def drive(self, obstacles, pose=(2., 1., math.pi / 2), goal=(2., 5.), seconds=1.):
        planner, follower = Planner(W, H, RES), Follower()
        grid = np.zeros((H, W), bool)
        for x, y in obstacles:
            grid[int(y / RES), int(x / RES)] = True
        planner.update(grid, goal)
        points = np.array(obstacles, float).reshape(-1, 2)
        for i in range(int(seconds * 10)):
            command = follower.step(i * .1, pose, planner.path_from(*pose[:2]), planner, points)
        return command

    def test_drives_turns_and_arrives(self):
        self.assertGreater(self.drive([]).vx, .3)
        behind = self.drive([], pose=(2., 1., -math.pi / 2))
        self.assertEqual((behind.vx, behind.state), (0., 'rotate'))
        self.assertEqual(self.drive([], goal=(2., 1.1)).state, 'arrived')

    def test_stops_in_front_of_a_wall_of_people(self):
        wall = [((i + .5) * RES, 1.45) for i in range(W)]
        command = self.drive(wall)
        self.assertEqual((command.vx, command.state), (0., 'wait'))
        self.assertIsNotNone(command.blocked_xy)

    def test_does_not_turn_the_long_way_round_for_a_small_correction(self):
        """右へ少し向き直すと尻が椅子に当たるとき、左へ1周せずに横へ動いて抜け出す。"""
        planner, follower = Planner(W, H, RES), Follower()
        grid = np.zeros((H, W), bool)
        chair = [(1.80, .70), (1.80, .75), (2.225, 1.35), (2.225, 1.40)]          # 左後ろと右前の、四隅のすぐ外
        for x, y in chair:
            grid[int(y / RES), int(x / RES)] = True
        planner.update(grid, (3.9, 2.4))
        states = []
        for i in range(40):
            command = follower.step(i * .1, (2., 1., math.pi / 2), np.array([(2., 1.), (2.4, 1.2), (3.9, 2.4)]), planner, np.array(chair))
            states.append((command.state, command.wz > 0))
        self.assertNotIn(('rotate', True), states)
        self.assertIn('escape', [s for s, _ in states])

    def test_goal_occupied_by_a_person_counts_as_arrival_nearby(self):
        feet = [(2. + dx, 5. + dy) for dx in (-.1, 0, .1) for dy in (-.05, .05)]
        self.assertEqual(self.drive(feet, pose=(2., 4.3, math.pi / 2)).state, 'arrived')


class CloudTest(unittest.TestCase):
    def message(self, points, times, names=('x', 'y', 'z', 'intensity', 'time')):
        offsets = dict(x=0, y=4, z=8, intensity=16, time=24)
        data = np.zeros(len(points), dict(names=list(offsets), formats=['<f4'] * 5, offsets=list(offsets.values()), itemsize=32))
        data['x'], data['y'], data['z'] = np.asarray(points, float).T
        data['time'] = times
        fields = [SimpleNamespace(name=n, offset=offsets[n], datatype=7) for n in names]
        return SimpleNamespace(fields=fields, is_bigendian=False, point_step=32, width=len(points), height=1, data=data.tobytes())

    def test_reads_points_and_their_times(self):
        points, times = cloud_xyz(self.message([(1, 2, 3), (0, 0, 0), (math.nan, 1, 1), (4, 5, 6)], [0., .02, .03, .06]))
        np.testing.assert_allclose(points, [(1, 2, 3), (4, 5, 6)])
        np.testing.assert_allclose(times, [0., .06], atol=1e-6)

    def test_ignores_unusable_times(self):
        """時刻が無い・全部同じ・秒でない値なら、点ごとの補正をしない。"""
        cloud = [(1, 2, 3), (4, 5, 6)]
        self.assertIsNone(cloud_xyz(self.message(cloud, [0., .05], names=('x', 'y', 'z')))[1])
        for times in ([0., 0.], [0., 66.], [1.7e9, 1.7e9], [0., math.nan]):
            self.assertIsNone(cloud_xyz(self.message(cloud, times))[1])

    def test_a_post_stays_a_post_while_the_robot_turns(self):
        rate, speed, times = .9, .4, np.linspace(0., .066, 200)
        post = np.array([2., .5, .2])
        pose_at = lambda t: (speed * t, 0., (0., 0., math.sin(rate * t / 2), math.cos(rate * t / 2)))
        def seen(t):
            c, s = math.cos(rate * t), math.sin(rate * t)
            dx, dy = post[0] - speed * t, post[1]
            return c * dx + s * dy, -s * dx + c * dy, post[2]
        raw = np.array([seen(t) for t in times])
        self.assertGreater(np.ptp(raw[:, 1]), .10)
        fixed = deskew(raw, times, pose_at, .033)
        self.assertLess(np.ptp(fixed[:, 1]), .03)
        np.testing.assert_allclose(fixed.mean(axis=0), seen(.033), atol=.01)
        self.assertIs(deskew(raw, None, pose_at, .033), raw)


class NavigatorTest(unittest.TestCase):
    def test_spinning_is_counted_until_the_robot_moves(self):
        nav = LocalNavigator(W, H, RES)
        nav.set_goal((2., 5.))
        for i in range(8):
            nav.step(i * .1, (2., 1., i * .8))
        self.assertGreater(nav.spin, math.radians(200))
        nav.step(1., (2., 1.6, 0.))
        self.assertEqual(nav.spin, 0.)

    def test_kept_route_never_points_back_to_where_the_robot_has_been(self):
        nav = LocalNavigator(W, H, RES)
        nav.path = np.column_stack([np.full(80, 2.), np.linspace(1., 5., 80)])
        for y in np.arange(1.03, 3., .04):
            nav.path = nav._rest((2.02, y, math.pi / 2))
            self.assertGreater(nav.path[1:, 1].min(), y - .03)
        self.assertEqual(tuple(nav.path[-1]), (2., 5.))

    def test_waits_for_people_before_taking_a_long_detour(self):
        """通路が塞がれても、すぐには遠回りせず、しばらく空くのを待つ。"""
        nav, wall = LocalNavigator(W, H, RES), slice(58, 62)
        nav.static[wall, 0:32] = nav.static[wall, 48:66] = True      # 中央0.8 mの隙間と、右端の回り道
        nav.set_goal((2., 5.))
        pose = (2., 2.2, math.pi / 2)
        nav.step(0., pose)
        nav.static[wall, 32:48] = True                              # 人が隙間に入った
        sides = []
        for i in range(1, 400):
            nav.step(i * .1, pose)
            sides.append(nav.path[np.argmin(np.abs(nav.path[:, 1] - 3.)), 0] > 3.)
        self.assertFalse(any(sides[:50]))                           # 5秒後もまだ元の経路
        self.assertTrue(all(sides[-50:]))                           # ずっと塞がったままなら回り道

    def test_does_not_wait_long_for_what_was_already_there(self):
        """前からそこにある物（机・荷物）の前では、遠回りが長くても長く待たない。後から来た人は長めに待つ。"""
        took = {}
        for name, since in (('person', math.inf), ('table', -20.)):
            nav, wall = LocalNavigator(W, H, RES), slice(58, 62)
            nav.static[wall, 0:32] = nav.static[wall, 48:66] = True
            nav.set_goal((2., 5.))
            pose = (2., 2.2, math.pi / 2)
            nav.step(0., pose)
            nav.static[wall, 32:48] = True
            nav.since[wall, 32:48] = since
            for i in range(1, 400):
                nav.step(i * .1, pose)
                if nav.path[np.argmin(np.abs(nav.path[:, 1] - 3.)), 0] > 3.:
                    break
            took[name] = i * .1
        self.assertLess(took['table'], 5.)
        self.assertGreater(took['person'], took['table'] + 2.)

    def test_changes_at_once_to_a_route_of_the_same_length(self):
        """塞がれても、同じくらいの長さの道が横にあれば長く待たない（家具の前で止まり続けた）。"""
        nav, wall = LocalNavigator(W, H, RES), slice(58, 62)
        nav.static[wall, 0:20] = nav.static[wall, 34:48] = nav.static[wall, 62:80] = True      # 左右に同じ幅の隙間
        nav.set_goal((2., 5.))
        pose = (2., 2., math.pi / 2)
        nav.step(0., pose)
        left = nav.path[np.argmin(np.abs(nav.path[:, 1] - 3.)), 0] < 2.
        nav.static[wall, slice(20, 34) if left else slice(48, 62)] = True
        for i in range(1, 25):
            nav.step(i * .1, pose)
        self.assertNotEqual(nav.path[np.argmin(np.abs(nav.path[:, 1] - 3.)), 0] < 2., left)

    def test_backs_off_when_it_does_not_move(self):
        """見えない物に引っかかって進めないときは、少し下がり、その場所を避けた経路にする。"""
        nav, pose = LocalNavigator(W, H, RES), (2., 1., math.pi / 2)
        nav.set_goal((2., 5.))
        states = [nav.step(i * .1, pose) for i in range(80)]
        self.assertEqual(states[30].state, 'drive')
        self.assertTrue(any(s.state == 'escape' and s.vx < 0 for s in states[50:60]))
        self.assertEqual(nav.stuck, 1)
        beside = nav.path[np.argmin(np.abs(nav.path[:, 1] - 1.45)), 0]
        self.assertGreater(abs(beside - 2.), .3)

    def test_moving_slowly_is_not_stuck(self):
        nav = LocalNavigator(W, H, RES)
        nav.set_goal((2., 5.))
        for i in range(200):
            nav.step(i * .1, (2., 1. + .1 * i * .1, math.pi / 2))
        self.assertEqual(nav.stuck, 0)

    def test_moves_are_within_the_bridge_limits(self):
        from motion_guard import MAX_LATERAL_MPS, MAX_LINEAR_MPS, MAX_YAW_RAD_S, MIN_TURN_RAD_S, MIN_WALK_MPS
        c = NavConfig()
        self.assertTrue(MIN_WALK_MPS <= c.min_speed < c.max_speed <= MAX_LINEAR_MPS)
        self.assertTrue(MIN_TURN_RAD_S <= c.min_turn < c.max_turn <= MAX_YAW_RAD_S)
        self.assertLessEqual(c.escape_speed, MAX_LATERAL_MPS)


class PoseBufferTest(unittest.TestCase):
    def test_tells_when_an_old_pose_is_refused(self):
        """PCの時計が戻った間に届く位置は使えない。「届いた」と数えると、止まった位置のまま進み続ける。"""
        poses, level = PoseBuffer(), (0., 0., 0., 1.)
        self.assertTrue(poses.add(10., 0., 0., level))
        self.assertFalse(poses.add(9.5, .1, 0., level))
        self.assertTrue(poses.add(10.01, .1, 0., level))


class AnchorTest(unittest.TestCase):
    def test_gap_in_odometry_keeps_the_position(self):
        anchor = Anchor((1.75, 4.75, 0.))
        first = anchor.update((3., 2., .5), 10.)
        self.assertEqual(anchor.update((3.4, 2.2, .6), 13.), first)     # 3秒途切れて、その間に歩いた
        self.assertEqual(anchor.jumps, 0)

    def test_odometry_reset_continues_from_the_last_position(self):
        anchor = Anchor((1.75, 4.75, 0.))
        anchor.update((3., 2., .5), 10.)
        before = apply(anchor.offset, (3., 2., .5))
        offset = anchor.update((0., 0., 0.), 10.05)
        self.assertEqual(anchor.jumps, 1)
        np.testing.assert_allclose(apply(offset, (0., 0., 0.)), before, atol=1e-9)

    def test_slightly_older_stamp_is_ignored(self):
        anchor = Anchor((1.75, 4.75, 0.))
        anchor.update((0., 0., 0.), 10.)
        self.assertIsNone(anchor.update((0., 0., 0.), 9.95))


if __name__ == '__main__':
    unittest.main()
