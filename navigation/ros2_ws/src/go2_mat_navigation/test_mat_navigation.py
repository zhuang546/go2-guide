"""マットナビの走行上限とCLIの結果通知をROSなしで確認する。"""

import contextlib
import importlib.util
import io
import unittest
from unittest.mock import patch

import mat_navigate
import navigate
import math

from motion_guard import allowed_velocity, final_heading, route_length, scaled_velocity


class TravelLimitsTest(unittest.TestCase):
    def test_turning_path_uses_distance_along_segments(self):
        self.assertEqual(route_length([(0., 0.), (1., 0.), (1., 1.)]), 2.)
        self.assertEqual(route_length([(0., 0.)]), 0.)
        with self.assertRaises(ValueError):
            route_length([(0., 0.), (float('nan'), 0.)])

    def test_goal_heading_follows_last_path_direction(self):
        # 右折してから北へ進む経路なら、到着時の向きも北（旋回して向きを合わせない）。
        self.assertAlmostEqual(final_heading([(0., 0.), (1., 0.), (1., 1.)]), math.pi / 2)
        # 終点の直前に細かい点があっても、min_segment以上離れた点で向きを決める。
        self.assertAlmostEqual(final_heading([(0., 0.), (1., 0.), (1.98, 0.01), (2., 0.)]), 0., places=2)
        self.assertIsNone(final_heading([(0., 0.), (0.01, 0.)]))
        self.assertIsNone(final_heading([(0., 0.)]))

    def test_scan_accepts_go2_base_height_in_both_costmaps(self):
        import start_nav2
        params = {key: {'ros__parameters': {}} for key in (
            'amcl', 'bt_navigator', 'controller_server', 'planner_server', 'velocity_smoother', 'behavior_server')}
        params['controller_server']['ros__parameters'].update(
            progress_checker={}, goal_checker_plugins=[], FollowPath={})
        params['planner_server']['ros__parameters']['planner_plugins'] = []
        maps = ('local_costmap', 'global_costmap')
        for key in maps:
            params[key] = {key: {'ros__parameters': {}}}
        start_nav2.configure(params, '/scan', '/odom', .4)
        for key in maps:
            with self.subTest(costmap=key):
                scan = params[key][key]['ros__parameters']['obstacle_layer']['scan']
                self.assertLessEqual(scan.get('min_obstacle_height', 0.), .32)
                self.assertGreaterEqual(scan.get('max_obstacle_height', 0.), .32)

    def nav2_params(self, **options):
        import start_nav2
        params = {key: {'ros__parameters': {}} for key in (
            'amcl', 'bt_navigator', 'controller_server', 'planner_server', 'velocity_smoother', 'behavior_server')}
        params['controller_server']['ros__parameters'].update(
            progress_checker={}, goal_checker_plugins=[], FollowPath={})
        params['planner_server']['ros__parameters']['planner_plugins'] = []
        for key in ('local_costmap', 'global_costmap'):
            params[key] = {key: {'ros__parameters': {}}}
        return start_nav2.configure(params, '/scan', '/odom', .35, blank_map=True, **options)

    def test_far_points_do_not_enter_the_costmaps(self):
        # 遠い点（床の誤検出や無関係な物）で経路が遠回り・計画失敗にならないよう、近くだけを見る。
        params = self.nav2_params()
        for key in ('local_costmap', 'global_costmap'):
            with self.subTest(costmap=key):
                costmap = params[key][key]['ros__parameters']
                scan = costmap['obstacle_layer']['scan']
                self.assertLessEqual(scan['obstacle_max_range'], 4.)
                self.assertGreater(scan['raytrace_max_range'], scan['obstacle_max_range'])
                self.assertEqual(costmap['plugins'], ['static_layer', 'obstacle_layer', 'inflation_layer'])

    def test_live_obstacles_can_be_left_out_of_the_costmaps(self):
        params = self.nav2_params(live_obstacles=False)
        for key in ('local_costmap', 'global_costmap'):
            with self.subTest(costmap=key):
                self.assertEqual(params[key][key]['ros__parameters']['plugins'], ['static_layer', 'inflation_layer'])

    def test_path_is_kept_until_blocked_and_retries_outlast_a_waiting_person(self):
        import xml.etree.ElementTree as ElementTree
        from pathlib import Path
        tree = ElementTree.parse(Path(__file__).with_name('config') / 'navigate_mat.xml').getroot()
        recovery = tree.find('BehaviorTree/RecoveryNode')
        self.assertGreaterEqual(int(recovery.get('number_of_retries')), 20)
        replanning = recovery.find('PipelineSequence/RateController/Fallback')
        self.assertIsNotNone(replanning.find('ReactiveSequence/IsPathValid'))   # 経路が塞がれるまで計算し直さない
        self.assertIsNotNone(replanning.find('ComputePathToPose'))
        recovering = list(recovery)[1]
        self.assertEqual([node.tag for node in recovering], ['ForceSuccess', 'ForceSuccess', 'Wait'])
        self.assertEqual(len(recovering.findall('ForceSuccess/ClearEntireCostmap')), 2)

    def test_nearest_scan_points_are_reported_for_diagnosis(self):
        from motion_guard import nearest_returns
        ranges = [math.inf] * 8
        ranges[4], ranges[6], ranges[1] = 1.2, .39, .05     # 正面1.2 m、左後ろ寄り0.39 m、range_min未満は無視
        around, front = nearest_returns(ranges, -math.pi, math.pi / 4, .15, 10.)
        self.assertAlmostEqual(around[0], .39)
        self.assertAlmostEqual(around[1], 90.)
        self.assertEqual((round(front[0], 2), round(front[1])), (1.2, 0))
        self.assertEqual(nearest_returns([math.inf, math.nan], 0., .1, .15, 10.), (None, None))

    def test_nav2_arrival_ignores_heading(self):
        import start_nav2
        self.assertGreaterEqual(start_nav2.YAW_GOAL_TOLERANCE, 3.14)

    def test_commands_are_not_capped_but_stale_ones_are_dropped(self):
        command = (1., 0., 0., 0., 0., 1.)
        self.assertEqual(allowed_velocity(1., command, 1., 1., 1., 1., True), (1., 0., 1.))
        self.assertEqual(allowed_velocity(1., (0., .25, 0., 0., 0., 0.), 1., 1., 1., 1., True), (0., .25, 0.))   # 短い横歩き
        self.assertIsNone(allowed_velocity(1., (0., .8, 0., 0., 0., 0.), 1., 1., 1., 1., True))
        self.assertIsNone(allowed_velocity(1., command, 0., 1., 1., 1., True))


class CommandTest(unittest.TestCase):
    def test_single_command_requires_verified_pose(self):
        with contextlib.redirect_stderr(io.StringIO()), patch('navigate.run_ros') as run:
            with self.assertRaises(SystemExit):
                mat_navigate.main(['--initial-mat', 'D10', '--goal', 'F10'])
            run.assert_not_called()

    def test_result_voice_runs_after_navigation_and_keeps_exit_status(self):
        for code, voice in ((0, 'arrived'), (1, 'interrupted'), (130, 'interrupted')):
            with self.subTest(code=code), patch('navigate.run_ros', return_value=code) as run:
                def play(command, **kwargs):
                    args = run.call_args.args[0]
                    self.assertTrue(args.sport_lease)
                    self.assertEqual(command[-2:], ['integration.mat_result_voice', voice])
                    self.assertTrue(kwargs['check'])

                with patch('navigate.subprocess.run', side_effect=play) as player:
                    self.assertEqual(mat_navigate.main([
                        '--initial-mat', 'D10', '--initial-yaw-deg', '0', '--initial-position-verified',
                        '--goal', 'F10', '--live', '--map-verified', '--speak-result',
                    ]), code)
                    player.assert_called_once()



class SpeedAndObstacleTest(unittest.TestCase):
    def test_hold_stops_and_scale_slows_forward_only(self):
        self.assertIsNone(scaled_velocity((.2, 0., .3), True, 1.))
        self.assertIsNone(scaled_velocity(None, False, 1.))
        self.assertEqual(scaled_velocity((.2, 0., .3), False, .5), (.1, 0., .3))
        self.assertEqual(scaled_velocity((.2, 0., .3), False, float('nan')), (0., 0., .3))
        self.assertEqual(scaled_velocity((.2, 0., .3), False, 3.), (.2, 0., .3))


class IntegratedCommandTest(unittest.TestCase):
    BASE = ['--initial-mat', 'D10', '--initial-yaw-deg', '0', '--initial-position-verified', '--goal', 'F03']

    def run_main(self, extra):
        with contextlib.redirect_stderr(io.StringIO()), patch('navigate.run_ros', return_value=0) as run:
            try:
                code = mat_navigate.main(self.BASE + extra)
            except SystemExit as exc:
                return exc.code, None
            return code, run.call_args.args[0] if run.called else None

    def test_voice_and_rviz_require_perception(self):
        self.assertEqual(self.run_main(['--voice', 'go2'])[0], 2)
        self.assertEqual(self.run_main(['--rviz'])[0], 2)

    def test_voice_cannot_share_webrtc_with_result_voice(self):
        code, _ = self.run_main(['--live', '--map-verified', '--with-perception', '--network-interface', 'eth0',
                                 '--voice', 'go2', '--speak-result'])
        self.assertEqual(code, 2)

    def test_camera_needs_interface(self):
        with patch.dict('os.environ', {'GO2_NETWORK_INTERFACE': ''}):
            self.assertEqual(self.run_main(['--with-perception', '--network-interface', ''])[0], 2)

    def test_integrated_arguments_reach_ros(self):
        code, args = self.run_main(['--live', '--map-verified', '--with-perception', '--network-interface', 'eth0',
                                    '--rviz', '--voice', 'go2'])
        self.assertEqual(code, 0)
        self.assertEqual((args.voice, args.rviz, args.sport_lease), ('go2', True, True))
        self.assertFalse(hasattr(args, 'max_speed'))  # 速度はCLIで指定しない

    def test_dialogue_waits_without_goal_and_needs_voice(self):
        standby = ['--initial-mat', 'D10', '--initial-yaw-deg', '0', '--initial-position-verified',
                   '--with-perception', '--network-interface', 'eth0']

        def run_main(extra):
            with contextlib.redirect_stderr(io.StringIO()), patch('navigate.run_ros', return_value=0) as run:
                try:
                    code = mat_navigate.main(standby + extra)
                except SystemExit as exc:
                    return exc.code, None
                return code, run.call_args.args if run.called else None

        code, called = run_main(['--voice', 'go2', '--dialogue', '--dialogue-port', '9000'])
        self.assertEqual(code, 0)
        self.assertEqual((called[0].dialogue, called[0].dialogue_port, called[3]), (True, 9000, None))  # 目的地なしで待機
        self.assertEqual(run_main(['--dialogue'])[0], 2)                                  # 音声なし
        self.assertEqual(run_main(['--voice', 'go2', '--dialogue', '--goal', 'F03'])[0], 2)  # 目的地は対話で決める

    def test_perception_launch_uses_mat_inputs(self):
        args = navigate.parser().parse_args(['--live', '--with-perception', '--network-interface', 'eth0', '--rviz'])
        command = navigate.perception_command(args, setup_mat=True)
        self.assertEqual(command[:4], ['ros2', 'launch', 'go2_perception', 'go2_field.launch.py'])
        for item in ('publish_lidar_tf:=false', 'enable_detector:=true', 'odom_topic:=/go2_nav/odom', 'cloud_topic:=/go2_nav/cloud',
                     'rviz:=true', 'disable_builtin_avoid:=false', 'network_interface:=eth0', 'camera:=gst'):
            self.assertIn(item, command)
        args.use_existing_inputs = True
        command = navigate.perception_command(args, setup_mat=True)
        self.assertIn('odom_topic:=/odom', command)


class CameraStallTest(unittest.TestCase):
    """カメラ・YOLOの短い途切れは停止して待ち、長く続いたときだけ走行を中止する。"""

    def monitor(self):
        import perception_monitor

        class Node:
            def create_subscription(self, *args, **kwargs):
                pass
        return perception_monitor, perception_monitor.PerceptionMonitor(Node(), require_guard=True)

    def feed(self, monitor, clock, status):
        class Message:
            data = '{"status": "' + status + '", "hold": true}'
        with patch('perception_monitor.time.monotonic', return_value=clock):
            monitor.receive('proximity', type('M', (), {'data': '{"status": "OK"}'})())
            monitor.receive('obstacle_guard', Message())
            return monitor.ready_reason()

    def test_short_stall_waits_and_long_stall_stops(self):
        module, monitor = self.monitor()
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertIsNone(self.feed(monitor, 100., 'OK'))
            self.assertIsNone(self.feed(monitor, 101., 'CAMERA_STALE'))
            self.assertIsNone(self.feed(monitor, 101. + module.CAMERA_STALE_GRACE - .1, 'CAMERA_STALE'))
            self.assertIn('途切れ', self.feed(monitor, 101. + module.CAMERA_STALE_GRACE + .1, 'CAMERA_STALE'))
            self.assertIsNone(self.feed(monitor, 110., 'OK'))          # 再開で計測をやり直す
            self.assertIsNone(self.feed(monitor, 111., 'CAMERA_STALE'))
            self.assertIn('NO_DATA', self.feed(monitor, 112., 'NO_DATA'))  # 一度も検出がない場合は待たない

    def test_stall_is_ignored_when_people_do_not_stop_the_robot(self):
        _, monitor = self.monitor()

        with contextlib.redirect_stdout(io.StringIO()):
            for clock, status in ((100., 'NO_DATA'), (101., 'CAMERA_STALE'), (120., 'CAMERA_STALE')):
                message = type('M', (), {'data': '{"status": "%s", "hold": false, "person_stop": false}' % status})()
                with patch('perception_monitor.time.monotonic', return_value=clock):
                    monitor.receive('proximity', type('M', (), {'data': '{"status": "OK"}'})())
                    monitor.receive('obstacle_guard', message)
                    self.assertIsNone(monitor.ready_reason())



class WalkFloorTest(unittest.TestCase):
    """GO2が歩き出さない遅い前進指令は、歩ける速度まで持ち上げる。"""

    def test_slow_forward_is_raised_to_walking_speed(self):
        from motion_guard import MIN_WALK_MPS, walk_floor
        self.assertEqual(walk_floor((0.134, 0., 0.02)), (MIN_WALK_MPS, 0., 0.02))
        self.assertEqual(walk_floor((0.3, 0., 0.0)), (0.3, 0., 0.0))              # 速い指令はそのまま
        self.assertEqual(walk_floor((1.5, 0., 2.0)), (1.5, 0., 2.0))              # 上限では切らない
        self.assertEqual(walk_floor((0.016, 0., -0.4)), (0.016, 0., -0.4))       # 旋回中のごく小さい前進
        self.assertEqual(walk_floor((0.0, 0., 0.4)), (0.0, 0., 0.4))
        self.assertIsNone(walk_floor(None))                               # 停止（hold等）はそのまま

    def test_slow_turn_in_place_is_raised(self):
        from motion_guard import MIN_TURN_RAD_S, walk_floor
        self.assertEqual(walk_floor((0.0, 0., 0.147)), (0.0, 0., MIN_TURN_RAD_S))   # 実機で回らなかった指令
        self.assertEqual(walk_floor((0.0, 0., -0.1)), (0.0, 0., -MIN_TURN_RAD_S))   # 向きは保つ
        self.assertEqual(walk_floor((0.0, 0., 0.02)), (0.0, 0., 0.02))              # ごく小さい値は止める扱い
        self.assertEqual(walk_floor((0.3, 0., 0.1)), (0.3, 0., 0.1))                # 前進中の修正は変えない

    def test_default_speed_matches_remote_control(self):
        from motion_guard import MAX_LINEAR_MPS, MAX_YAW_RAD_S
        self.assertEqual((MAX_LINEAR_MPS, MAX_YAW_RAD_S), (.6, 1.5))



class MeasuredMotionTest(unittest.TestCase):
    """診断ログの実測値は位置・向きの変化から求める（速度欄の座標系に依存しない）。"""

    def test_speed_and_turn_rate_from_pose_change(self):
        from motion_guard import measured_motion
        speed, turn = measured_motion((10., 0., 0., 0.), (11., 0., -0.3, -0.5))   # 右を向いて南へ0.3 m
        self.assertAlmostEqual(speed, 0.3)
        self.assertAlmostEqual(turn, -0.5)
        _, turn = measured_motion((0., 0., 0., 3.1), (1., 0., 0., -3.1))           # ±πをまたぐ旋回
        self.assertAlmostEqual(turn, 2 * math.pi - 6.2)
        self.assertIsNone(measured_motion((1., 0., 0., 0.), (1., 1., 0., 0.)))


class ClockOffsetTest(unittest.TestCase):
    """GO2の時刻をPCの時計へ直す（sudo dateで時計を合わせなくても走れるように）。"""

    def test_offset_is_clock_difference_plus_minimum_delay(self):
        from go2_restamp import ClockOffset
        clock = ClockOffset()
        # GO2の時計がPCより12.9秒進み、伝送遅延は20〜200 msで揺れる。
        for i, delay in enumerate((.2, .05, .02, .15, .08)):
            go2 = 1000. + i * .1
            offset = clock.update(go2, go2 - 12.9 + delay)
        self.assertAlmostEqual(offset, -12.9 + .02)
        # 直した時刻は受信時刻より未来にならない。
        self.assertLessEqual(1000.4 + offset, 1000.4 - 12.9 + .08)

    def test_clock_jump_is_measured_again(self):
        from go2_restamp import ClockOffset
        clock = ClockOffset()
        clock.update(100., 100.05)
        late = [clock.update(100.1 + i * .01, 103.15 + i * .01) for i in range(25)]      # PCの時計が3秒進んだ
        self.assertAlmostEqual(late[0], .05)                        # 1件だけでは時計の飛びとみなさない
        self.assertAlmostEqual(late[-1], 3.05)
        self.assertAlmostEqual(clock.update(100.4, 97.45), -2.95)   # 戻った場合は最小値ですぐ反映
        self.assertIsNone(ClockOffset().update(float('nan'), 1.))

    def test_messages_delayed_by_a_busy_pc_do_not_move_the_clock(self):
        """PCが2秒止まった後に古い分がまとめて届いても、時計の差は変わらない（変わると地図上の位置がずれる）。"""
        from go2_restamp import ClockOffset
        clock = ClockOffset()
        for i in range(100):
            clock.update(i * .01, i * .01 + .05)
        for stamp in (1., 1.4, 1.8, 2.2, 2.6):
            self.assertAlmostEqual(clock.update(stamp, 3.), .05)
        self.assertAlmostEqual(clock.update(3., 3.05), .05)

    def test_old_samples_leave_the_window(self):
        from go2_restamp import ClockOffset
        clock = ClockOffset(window_s=5.)
        clock.update(0., .01)
        clock.update(10., 10.3)                                     # 5秒より前の小さい値は捨てる
        self.assertAlmostEqual(clock.offset(), .3)


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'ROS 2が必要')
class RestampNodeTest(unittest.TestCase):
    def test_go2_clock_ahead_is_restamped_to_pc_clock(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.time import Time
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        import go2_restamp

        rclpy.init()
        try:
            node = go2_restamp.make_node('/test_go2/cloud', '/test_go2/odom', '/test_go2/cloud_pc', '/test_go2/odom_pc')
            peer = rclpy.create_node('restamp_test_peer')
            received = {}
            for kind, topic in ((PointCloud2, '/test_go2/cloud_pc'), (Odometry, '/test_go2/odom_pc')):
                peer.create_subscription(kind, topic, lambda m, t=topic: received.setdefault(t, m), qos_profile_sensor_data)
            publishers = [(peer.create_publisher(kind, topic, qos_profile_sensor_data), kind)
                          for kind, topic in ((PointCloud2, '/test_go2/cloud'), (Odometry, '/test_go2/odom'))]
            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(node)
            executor.add_node(peer)
            for _ in range(200):
                if len(received) == 2:
                    break
                for publisher, kind in publishers:
                    msg = kind()
                    msg.header.stamp = Time(nanoseconds=peer.get_clock().now().nanoseconds + 12_000_000_000).to_msg()
                    publisher.publish(msg)
                executor.spin_once(timeout_sec=.02)
            self.assertEqual(len(received), 2)
            # Nav2のcontroller_server（reliableで購読）にもodomが届くこと。
            from rclpy.qos import QoSProfile
            reliable = []
            peer.create_subscription(Odometry, '/test_go2/odom_pc', reliable.append, QoSProfile(depth=10))
            for _ in range(200):
                if reliable:
                    break
                msg = Odometry()
                msg.header.stamp = peer.get_clock().now().to_msg()
                publishers[1][0].publish(msg)
                executor.spin_once(timeout_sec=.02)
            self.assertTrue(reliable)
            now = peer.get_clock().now().nanoseconds / 1e9
            for msg in received.values():
                age = now - Time.from_msg(msg.header.stamp).nanoseconds / 1e9
                self.assertGreaterEqual(age, 0.)
                self.assertLess(age, 1.)        # 12秒のずれが消えている
            executor.shutdown()
            node.destroy_node()
            peer.destroy_node()
        finally:
            rclpy.try_shutdown()

if __name__ == '__main__':
    unittest.main()
