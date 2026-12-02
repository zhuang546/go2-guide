"""マットナビの走行上限とCLIの結果通知をROSなしで確認する。"""

import contextlib
import io
import unittest
from unittest.mock import patch

import mat_navigate
from motion_guard import allowed_velocity, route_budget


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


if __name__ == '__main__':
    unittest.main()
