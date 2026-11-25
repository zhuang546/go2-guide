import contextlib
import io
import json
from pathlib import Path
import shutil
import tempfile
import types
import unittest
from unittest.mock import patch

import navigate
from map_model import DestinationRegistry, parse_request
from navigation_config import import_editor_config

ROOT = Path(__file__).parent


class CommandTests(unittest.TestCase):
    def run_cli(self, arguments):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = navigate.main(arguments)
        return code, out.getvalue(), err.getvalue()

    def test_goal_resolve_without_ros(self):
        code, out, err = self.run_cli(['--goal', 'C03', '--resolve-only'])
        self.assertEqual(code, 0)
        self.assertFalse(json.loads(out)['robot_commands_sent'])

    def test_offline_path(self):
        registry = DestinationRegistry(ROOT / 'config' / 'destinations.json')
        start = registry.resolve('C03')
        code, out, err = self.run_cli(['--goal', 'D03', '--offline-start', str(start['x']), str(start['y'])])
        self.assertEqual(code, 0)
        self.assertGreater(json.loads(out)['length_m'], 0)

    def test_direct_xy(self):
        point = DestinationRegistry(ROOT / 'config' / 'destinations.json').resolve('D03')
        code, out, err = self.run_cli(['--xy', str(point['x']), str(point['y']), '--resolve-only'])
        self.assertEqual(code, 0)
        self.assertEqual(json.loads(out)['destination']['id'], 'coordinate')

    def test_invalid_goal_rejected(self):
        code, out, err = self.run_cli(['--goal', 'Z999', '--resolve-only'])
        self.assertEqual(code, 2)
        self.assertIn('未登録', err)

    def test_negative_instruction_rejected(self):
        code, out, err = self.run_cli(['--goal', 'C03へ行かないで', '--resolve-only'])
        self.assertEqual(code, 2)

    def test_live_requires_map_confirmation(self):
        code, out, err = self.run_cli(['--goal', 'C03', '--live'])
        self.assertEqual(code, 2)
        self.assertIn('--map-verified', err)

    def test_unknown_coordinate_rejected(self):
        code, out, err = self.run_cli(['--xy', '999', '999', '--resolve-only'])
        self.assertEqual(code, 2)

    def test_speech_name_suffix_resolves_only_registered_names(self):
        registry = DestinationRegistry(ROOT / 'config' / 'destinations.json')
        registry.lookup['入口'] = 'C03'
        self.assertEqual(registry.resolve('入口へ移動して')['id'], 'C03')
        with self.assertRaises(ValueError):
            registry.resolve('入口へ行かないで')

    def test_coordinate_json_boundary(self):
        target, request_id = parse_request('{"x":1,"y":2,"request_id":"one"}')
        self.assertEqual(target, dict(x=1, y=2))
        self.assertEqual(request_id, 'one')


class ImportTests(unittest.TestCase):
    def test_downloaded_config_is_validated_and_imported(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / 'maps').mkdir()
            (root / 'config').mkdir()
            shutil.copy2(ROOT / 'maps' / 'map.pgm', root / 'maps' / 'map.pgm')
            config = json.loads((ROOT / 'config' / 'destinations.json').read_text(encoding='utf8'))
            target = root / 'config' / 'destinations.json'
            target.write_text(json.dumps(config), encoding='utf8')
            source = root / 'download.json'
            config['destinations']['C03']['aliases'] = ['入口']
            source.write_text(json.dumps(config), encoding='utf8')
            import_editor_config(source, target)
            self.assertEqual(DestinationRegistry(target).resolve('入口')['id'], 'C03')
            self.assertTrue(target.with_name('destinations_before_import.json').exists())

    def test_wrong_map_never_overwrites_current_config(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / 'maps').mkdir()
            (root / 'config').mkdir()
            shutil.copy2(ROOT / 'maps' / 'map.pgm', root / 'maps' / 'map.pgm')
            target = root / 'config' / 'destinations.json'
            original = (ROOT / 'config' / 'destinations.json').read_bytes()
            target.write_bytes(original)
            config = json.loads(original)
            config['map']['sha256'] = 'wrong'
            source = root / 'download.json'
            source.write_text(json.dumps(config), encoding='utf8')
            with self.assertRaises(ValueError):
                import_editor_config(source, target)
            self.assertEqual(target.read_bytes(), original)


class RosLoopTests(unittest.TestCase):
    def test_one_goal_plan_only_does_not_start_motion_bridge(self):
        self.exercise(False)

    def test_live_starts_bridge_and_reports_arrival(self):
        self.exercise(True)

    def exercise(self, live):
        from test_navigation import Message
        clock = [0.]
        class FakeNode:
            phase = 'idle'
            planner = types.SimpleNamespace(server_is_ready=lambda: True)
            navigator = planner
            last_status = dict(state='ready')
            def count_publishers(self, topic): return 0
            def ready_reason(self): return None
            def on_request(self, msg):
                self.last_status = dict(state='arrived' if live else 'plan_complete')
            def cancel(self, reason): self.phase = 'idle'
            def destroy_node(self): pass
        fake = types.ModuleType('rclpy')
        fake.init = lambda **kwargs: None
        fake.ok = lambda: True
        fake.try_shutdown = lambda: None
        fake.spin_once = lambda *args, **kwargs: clock.__setitem__(0, clock[0] + .2)
        modules = {'rclpy': fake, 'rclpy.signals': types.SimpleNamespace(SignalHandlerOptions=types.SimpleNamespace(NO=0)),
                   'std_msgs.msg': types.SimpleNamespace(String=Message)}
        registry = DestinationRegistry(ROOT / 'config' / 'destinations.json')
        args = navigate.parser().parse_args((['--live'] if live else []) + ['--goal', 'C03'])
        with patch.dict(navigate.sys.modules, modules), patch('destination_node.create_node_class', return_value=lambda *args: FakeNode()), \
             patch.object(navigate.time, 'monotonic', side_effect=lambda: clock[0]), \
             patch.object(navigate.Children, 'start') as start, patch.object(navigate.Children, 'close'), \
             patch.object(navigate.signal, 'signal'), contextlib.redirect_stdout(io.StringIO()):
            code = navigate.run_ros(args, [], registry, 'C03')
        self.assertEqual(code, 0)
        self.assertEqual(start.call_count, 1 if live else 0)
        if live:
            self.assertEqual(start.call_args.args[0], 'go2_velocity_bridge.py')


if __name__ == '__main__':
    unittest.main()
