"""実機を動かさず、統合起動・監視断の取消・終了処理を確認する。"""

import contextlib
import io
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

import navigate
from map_model import DestinationRegistry
from perception_monitor import PerceptionMonitor
import start_scan


def test_monitor_requires_fresh_valid_lidar_and_receives_all_notifications(capsys):
    callbacks = {}
    node = SimpleNamespace(create_subscription=lambda kind, topic, callback, depth:
                           callbacks.update({topic: callback}))
    with patch.dict(sys.modules, {'std_msgs.msg': SimpleNamespace(String=SimpleNamespace)}), \
            patch('perception_monitor.time.monotonic', return_value=10.) as clock:
        monitor = PerceptionMonitor(node)
        assert monitor.ready_reason() is not None
        callbacks['/navigation/proximity'](SimpleNamespace(data='{"status":"OK"}'))
        assert monitor.ready_reason() is None
        callbacks['/navigation/navigation_state'](SimpleNamespace(data='{"guidance":"LEFT"}'))
        callbacks['/navigation/obstacle_event'](SimpleNamespace(data='{"label":"chair"}'))
        callbacks['/navigation/proximity'](SimpleNamespace(data='broken JSON'))
        clock.return_value = 11.1
        assert monitor.ready_reason() is not None
        callbacks['/navigation/proximity'](SimpleNamespace(data='{"status":"TF_UNAVAILABLE"}'))
        assert 'TF_UNAVAILABLE' in monitor.ready_reason()
    output = capsys.readouterr().out
    assert 'LEFT' in output and 'chair' in output


def test_monitor_with_detector_requires_fresh_guard_and_prints_guide_events(capsys):
    callbacks = {}
    node = SimpleNamespace(create_subscription=lambda kind, topic, callback, depth:
                           callbacks.update({topic: callback}))
    with patch.dict(sys.modules, {'std_msgs.msg': SimpleNamespace(String=SimpleNamespace)}), \
            patch('perception_monitor.time.monotonic', return_value=10.):
        monitor = PerceptionMonitor(node, require_guard=True)
        callbacks['/navigation/proximity'](SimpleNamespace(data='{"status":"OK"}'))
        assert 'obstacle_guard' in monitor.ready_reason()
        callbacks['/navigation/obstacle_guard'](SimpleNamespace(data='{"status":"CAMERA_STALE"}'))
        assert 'CAMERA_STALE' in monitor.ready_reason()
        callbacks['/navigation/obstacle_guard'](SimpleNamespace(data='{"status":"OK","hold":true}'))
        assert monitor.ready_reason() is None
        callbacks['/navigation/guide_event'](SimpleNamespace(data='MOVING_OBSTACLE'))
    assert '[guide_event] MOVING_OBSTACLE' in capsys.readouterr().out


def test_children_launch_ros2_without_changing_python_script_invocation(tmp_path):
    process = Mock()
    process.poll.return_value = 0
    with patch.object(navigate, 'ROOT', tmp_path), patch.object(navigate.subprocess, 'Popen', return_value=process) as popen:
        children = navigate.Children()
        try:
            children.start('perception', ['launch', 'go2_perception', 'go2_field.launch.py'], command=['ros2'])
            assert popen.call_args.args[0] == ['ros2', 'launch', 'go2_perception', 'go2_field.launch.py']
            children.start('start_scan.py', ['--cloud-topic', '/cloud'])
            assert popen.call_args.args[0] == [sys.executable, '-u', str(tmp_path / 'start_scan.py'), '--cloud-topic', '/cloud']
        finally:
            children.close()
        assert all(stream.closed for stream in children.logs)


@pytest.fixture
def exercise():
    def run(arguments, *, reasons=None, publishers=None, child_failure=False):
        clock, events = [0.], []

        class FakeNode:
            phase = 'idle'
            planner = SimpleNamespace(server_is_ready=lambda: True)
            navigator = planner
            last_status = dict(state='ready')

            def count_publishers(self, topic):
                return (publishers or {}).get(topic, 0)

            def ready_reason(self):
                check = getattr(self, 'perception_ready_reason', None)
                return check() if check else None

            def on_request(self, message):
                reason = self.ready_reason()
                if reason:
                    self.last_status = dict(state='rejected', reason=reason)
                    return
                events.append('request')
                if reasons:
                    self.phase, self.last_status = 'navigating', dict(state='planned')
                else:
                    self.last_status = dict(state='plan_complete')

            def cancel(self, reason):
                events.append('cancel:' + reason)
                self.phase, self.last_status = 'idle', dict(state='canceled')

            def destroy_node(self):
                events.append('destroy')

        def spin_once(node, **kwargs):
            clock[0] += .2
            if node.phase in ('planning', 'navigating'):
                reason = node.ready_reason()
                if reason:
                    node.cancel(reason)

        fake = SimpleNamespace(init=lambda **kw: None, ok=lambda: True, try_shutdown=lambda: None,
                               spin_once=spin_once)
        modules = {'rclpy': fake, 'rclpy.signals': SimpleNamespace(SignalHandlerOptions=SimpleNamespace(NO=0)),
                   'std_msgs.msg': SimpleNamespace(String=SimpleNamespace)}
        args = navigate.parser().parse_args(['--with-perception', '--goal', 'C03'] + arguments)
        registry = DestinationRegistry(Path(__file__).parent / 'config/destinations.json')
        monitor = Mock()
        monitor.ready_reason.side_effect = reasons
        monitor.ready_reason.return_value = None
        with patch.dict(sys.modules, modules), patch('destination_node.create_node_class', return_value=lambda *a: FakeNode()), \
                patch('perception_monitor.PerceptionMonitor', return_value=monitor), \
                patch.object(navigate.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(navigate.Children, 'start') as start, \
                patch.object(navigate.Children, 'check', side_effect=[None, RuntimeError('child exited')] if child_failure else None), \
                patch.object(navigate.Children, 'close', side_effect=lambda: events.append('close')), \
                patch.object(navigate.signal, 'signal'), contextlib.redirect_stdout(io.StringIO()):
            try:
                code = navigate.run_ros(args, [], registry, 'C03')
            except RuntimeError as error:
                code = str(error)
        return code, start.call_args_list, events
    return run


def test_integrated_plan_only_shares_topics_and_never_starts_bridge(exercise):
    code, started, events = exercise(['--cloud-topic', '/test/cloud', '--odom-topic', '/test/odom',
                                     '--cmd-topic', '/test/cmd', '--state-topic', '/test/state'])
    assert code == 0
    assert len(started) == 1
    arguments = started[0].args[1]
    for value in ['cloud_topic:=/test/cloud', 'odom_topic:=/test/odom', 'cmd_vel_topic:=/test/cmd',
                  'state_topic:=/test/state', 'publish_lidar_tf:=false', 'enable_detector:=false']:
        assert value in arguments
    assert 'calibration_file:=' not in arguments
    # 実機を動かさない経路計画だけでは、Go2内蔵の障害物回避を変更しない。
    for value in ['camera:=none', 'rviz:=false', 'disable_builtin_avoid:=false']:
        assert value in arguments
    assert not any(value.startswith('network_interface:=') for value in arguments)
    assert events.index('cancel:shutdown') < events.index('close')


def test_camera_rviz_and_builtin_avoid_options_are_forwarded(exercise):
    code, started, _ = exercise(['--enable-detector', '--camera', 'gst', '--network-interface', 'enx0',
                                '--rviz', '--keep-builtin-avoid'])
    assert code == 0
    arguments = started[0].args[1]
    for value in ['camera:=gst', 'network_interface:=enx0', 'rviz:=true', 'disable_builtin_avoid:=false']:
        assert value in arguments


@pytest.mark.parametrize('arguments, disabled', [
    (['--live', '--enable-detector'], True),
    (['--live', '--enable-detector', '--keep-builtin-avoid'], False),
    (['--live'], False),
    (['--enable-detector'], False),
])
def test_builtin_avoid_is_disabled_only_for_live_motion_with_person_guard(exercise, arguments, disabled):
    _, started, _ = exercise(arguments)
    perception = next(call.args[1] for call in started if call.args[0] == 'perception')
    assert 'disable_builtin_avoid:=' + str(disabled).lower() in perception


def test_optional_camera_configuration_is_forwarded(exercise):
    code, started, _ = exercise(['--enable-detector', '--calibration-file', '/tmp/camera.yaml',
                                '--image-topic', '/test/image', '--camera-info-topic', '/test/info'])
    assert code == 0
    arguments = started[0].args[1]
    for value in ['enable_detector:=true', 'calibration_file:=/tmp/camera.yaml',
                  'image_topic:=/test/image', 'camera_info_topic:=/test/info']:
        assert value in arguments


def test_live_monitor_loss_cancels_active_navigation(exercise):
    code, started, events = exercise(['--live'], reasons=[None, None, 'LiDAR stale'])
    assert code == 1
    assert any(call.args[0] == 'go2_velocity_bridge.py' for call in started)
    assert 'cancel:LiDAR stale' in events
    assert events.index('cancel:LiDAR stale') < events.index('close')


def test_monitor_loss_before_request_does_not_send_goal(exercise):
    code, _, events = exercise(['--live'], reasons=[None, 'LiDAR stale'])
    assert code == 1
    assert 'request' not in events


def test_perception_process_failure_cancels_before_children_stop(exercise):
    code, _, events = exercise(['--live'], child_failure=True)
    assert code == 'child exited'
    assert events.index('cancel:shutdown') < events.index('close')


def test_external_destination_request_is_blocked_and_active_goal_is_canceled_on_sensor_loss():
    from test_navigation import Message, fake_ros_modules
    from destination_node import create_node_class
    registry = DestinationRegistry(Path(__file__).parent / 'config/destinations.json')
    registry.config['map_coordinates_verified'] = True
    with patch.dict(sys.modules, fake_ros_modules()):
        node = create_node_class()(registry, True)
        node.perception_ready_reason = lambda: 'LiDAR stale'
        node.on_request(Message(data='C03'))
        assert node.last_status['state'] == 'rejected'
        assert node.last_status['reason'] == 'LiDAR stale'
        assert not node.planner.requests and not node.navigator.requests
        node.current_pose = lambda: None
        node.phase = 'navigating'
        node.tick()
        assert node.phase == 'canceling'
        assert node.last_status['reason'] == 'LiDAR stale'
        assert node.active_pub.messages[-1].data is False


def test_startup_discovery_cannot_dispatch_live_goal_before_lidar_is_ready():
    from test_navigation import Handle, Message, fake_ros_modules, ns
    from destination_node import create_node_class
    registry = DestinationRegistry(Path(__file__).parent / 'config/destinations.json')
    registry.config['map_coordinates_verified'] = True
    modules = fake_ros_modules()
    modules['rclpy.signals'] = SimpleNamespace(SignalHandlerOptions=SimpleNamespace(NO=0))
    clock, observed = [10.], []
    with patch.dict(sys.modules, modules):
        node = create_node_class()(registry, True)
        point = registry.resolve('D03')
        node.current_pose = lambda: ns(transform=ns(translation=ns(x=point['x'], y=point['y']),
                                                   rotation=ns(x=0., y=0., z=0., w=1.)))
        node.count_publishers = lambda topic: 0
        node.destroy_node = lambda: None

        def spin_once(current, **kwargs):
            clock[0] += .2
            if observed:
                current.phase = 'idle'  # 模擬Nav2の取消完了。
                return
            current.bridge_status = dict(mode='live', ready=True)
            current.bridge_status_time = clock[0]
            current.on_request(Message(data='C03'))
            if current.planner.requests:
                planned = Handle()
                current.planner.requests[-1][1].complete(planned)
                planned.future.complete(ns(status=4, result=ns(path=ns(poses=[1]))))
            if current.navigator.requests:
                current.navigator.requests[-1][1].complete(Handle())
            current.tick()
            observed.append((len(current.planner.requests), len(current.navigator.requests),
                             current.active_pub.messages[-1].data))
            raise KeyboardInterrupt

        modules['rclpy'].init = lambda **kwargs: None
        modules['rclpy'].ok = lambda: True
        modules['rclpy'].try_shutdown = lambda: None
        modules['rclpy'].spin_once = spin_once
        args = navigate.parser().parse_args(['--with-perception', '--live', '--external-bridge'])
        with patch('destination_node.create_node_class', return_value=lambda *a: node), \
                patch.object(navigate.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(navigate.Children, 'close'), patch.object(navigate.signal, 'signal'), \
                contextlib.redirect_stdout(io.StringIO()):
            assert navigate.run_ros(args, [], registry, None) == 130
    assert observed == [(0, 0, False)]


def test_duplicate_perception_is_not_started(exercise):
    code, started, _ = exercise([], publishers={'/navigation/proximity': 1})
    assert isinstance(code, str)
    assert '既に起動' in code
    assert not started


def test_optional_scan_uses_same_cloud_and_output_topic(exercise):
    code, started, _ = exercise(['--start-scan', '--cloud-topic', '/test/cloud', '--scan-topic', '/test/scan',
                                '--scan-min-height', '-.26', '--scan-max-height', '.6'])
    assert code == 0
    scan = next(call.args[1] for call in started if call.args[0] == 'start_scan.py')
    assert scan == ['--cloud-topic', '/test/cloud', '--scan-topic', '/test/scan', '--min-height', '-0.26', '--max-height', '0.6']
    with patch.object(start_scan.os, 'execvp') as execute:
        start_scan.main(scan)
    assert 'scan:=/test/scan' in execute.call_args.args[1]


def test_existing_scan_is_not_replaced(exercise):
    code, started, _ = exercise(['--start-scan', '--scan-min-height', '0.1', '--scan-max-height', '0.5'],
                                publishers={'/scan': 1})
    assert isinstance(code, str) and '--start-scan' in code
    assert all(call.args[0] != 'start_scan.py' for call in started)


@pytest.mark.parametrize('arguments', [
    ['--start-scan'], ['--start-scan', '--scan-min-height', 'nan', '--scan-max-height', '1'],
    ['--start-scan', '--scan-min-height', '1', '--scan-max-height', '0'], ['--enable-detector'],
    ['--camera', 'gst'], ['--with-perception', '--camera', 'gst'], ['--rviz'],
])
def test_invalid_integration_options_fail_before_ros_start(arguments):
    with pytest.raises(SystemExit) as error:
        navigate.main(arguments)
    assert error.value.code == 2
