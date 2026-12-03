"""マットナビの走行上限とCLIの結果通知をROSなしで確認する。"""

import contextlib
import io
import unittest
from unittest.mock import patch

import mat_navigate
import navigate
from motion_guard import allowed_velocity, checked_speed, route_budget, scaled_velocity


class TravelLimitsTest(unittest.TestCase):
    def test_turning_path_uses_distance_along_segments(self):
        length, seconds = route_budget([(0., 0.), (1., 0.), (1., 1.)], 180.)
        self.assertEqual(length, 2.)
        self.assertGreater(seconds, 60.)
        self.assertLess(seconds, 75.)

    def test_budget_floor_ceiling_and_invalid_path(self):
        self.assertEqual(route_budget([(0., 0.)], 180.)[1], 45.)
        self.assertEqual(route_budget([(0., 0.), (100., 0.)], 180.)[1], 180.)
        with self.assertRaises(ValueError):
            route_budget([(0., 0.), (float('nan'), 0.)], 180.)

    def test_speed_cap_does_not_allow_stale_commands(self):
        command = (1., 0., 0., 0., 0., 1.)
        self.assertEqual(allowed_velocity(1., command, 1., 1., 1., 1., True), (.23, .4))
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
    def test_speed_parameter_range(self):
        self.assertEqual(checked_speed(.15), .15)
        for bad in (0., .01, .6, float('nan'), float('inf')):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                checked_speed(bad)

    def test_slower_speed_extends_travel_limit(self):
        points = [(0., 0.), (3., 0.)]
        self.assertGreater(route_budget(points, 180., .1)[1], route_budget(points, 180.)[1])

    def test_custom_speed_cap(self):
        command = (1., 0., 0., 0., 0., 0.)
        self.assertEqual(allowed_velocity(1., command, 1., 1., 1., 1., True, max_linear=.15)[0], .15)

    def test_hold_stops_and_scale_slows_forward_only(self):
        self.assertIsNone(scaled_velocity((.2, .3), True, 1.))
        self.assertIsNone(scaled_velocity(None, False, 1.))
        self.assertEqual(scaled_velocity((.2, .3), False, .5), (.1, .3))
        self.assertEqual(scaled_velocity((.2, .3), False, float('nan')), (0., .3))
        self.assertEqual(scaled_velocity((.2, .3), False, 3.), (.2, .3))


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

    def test_camera_needs_interface_and_speed_is_checked(self):
        with patch.dict('os.environ', {'GO2_NETWORK_INTERFACE': ''}):
            self.assertEqual(self.run_main(['--with-perception', '--network-interface', ''])[0], 2)
        self.assertEqual(self.run_main(['--max-speed', '0.9'])[0], 2)

    def test_integrated_arguments_reach_ros(self):
        code, args = self.run_main(['--live', '--map-verified', '--with-perception', '--network-interface', 'eth0',
                                    '--rviz', '--voice', 'go2', '--max-speed', '0.18'])
        self.assertEqual(code, 0)
        self.assertEqual((args.max_speed, args.voice, args.rviz, args.sport_lease), (.18, 'go2', True, True))

    def test_perception_launch_uses_mat_inputs(self):
        args = navigate.parser().parse_args(['--live', '--with-perception', '--network-interface', 'eth0', '--rviz'])
        command = navigate.perception_command(args, setup_mat=True)
        self.assertEqual(command[:4], ['ros2', 'launch', 'go2_perception', 'go2_field.launch.py'])
        for item in ('publish_lidar_tf:=false', 'enable_detector:=true', 'odom_topic:=/utlidar/robot_odom',
                     'rviz:=true', 'disable_builtin_avoid:=true', 'network_interface:=eth0', 'camera:=gst'):
            self.assertIn(item, command)
        args.keep_builtin_avoid, args.use_existing_inputs = True, True
        command = navigate.perception_command(args, setup_mat=True)
        self.assertIn('disable_builtin_avoid:=false', command)
        self.assertIn('odom_topic:=/odom', command)


if __name__ == '__main__':
    unittest.main()
