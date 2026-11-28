import copy
import json
import math
from pathlib import Path
import sys
import types
import time
import unittest
from unittest.mock import patch

from map_model import DestinationRegistry, normalize_destination, parse_request
from motion_guard import allowed_velocity
from start_nav2 import configure
from grid_geometry import grid_to_world, world_to_grid

ROOT = Path(__file__).parent


class MapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry = DestinationRegistry(ROOT / 'config' / 'destinations.json')

    def test_every_registered_destination_is_traversable(self):
        self.assertGreater(len(self.registry.destinations), 0)
        for name in self.registry.destinations:
            self.registry.resolve(name)

    def test_grid_normalization(self):
        for word in ('b3', 'B-03', 'Ｂ０３', '区画 B3', 'B03へ移動して'):
            self.assertEqual(normalize_destination(word), 'B03')

    def test_unknown_or_negative_intent_rejected(self):
        for word in ('入口', 'B03へ行かないで', 'Z99', '前に進んで'):
            with self.assertRaises(ValueError):
                self.registry.resolve(word)

    def test_json_boundary(self):
        self.assertEqual(parse_request('{"destination":"B03","request_id":"test"}'), ('B03', 'test'))
        with self.assertRaises(ValueError):
            parse_request('{"destination":5}')

    def test_world_roundtrip(self):
        m = self.registry.map
        for y in range(0, m.height, 11):
            for x in range(0, m.width, 11):
                self.assertEqual(m.cell(m.world((x, y))), (x, y))

    def test_grid_uses_configured_rotation(self):
        grid = self.registry.config['grid']
        a, b = grid_to_world((0, 0), grid), grid_to_world((1, 0), grid)
        self.assertAlmostEqual(math.atan2(b[1] - a[1], b[0] - a[0]), grid.get('yaw_rad', 0))
        for point in ((0, 0), (1, 2), (7, 12)):
            self.assertLess(math.dist(point, world_to_grid(grid_to_world(point, grid), grid)), 1e-10)

    def test_destinations_stay_inside_their_rotated_cells(self):
        grid = self.registry.config['grid']
        for entry in self.registry.destinations.values():
            if entry.get('kind') == 'named_place':
                continue
            x, y = world_to_grid((entry['x'], entry['y']), grid)
            left, bottom, right, top = entry['grid_bounds_local']
            self.assertTrue(left - 1e-6 <= x < right + 1e-6)
            self.assertTrue(bottom - 1e-6 <= y < top + 1e-6)
            corners = entry['grid_polygon_world']
            for i in range(4):
                self.assertAlmostEqual(math.dist(corners[i], corners[(i + 1) % 4]), grid['cell_size_m'])

    def test_underlying_map_configuration_is_unchanged(self):
        before = json.loads((ROOT / 'config' / 'destinations_before_grid_rotation.json').read_text(encoding='utf8'))
        self.assertEqual(before['map'], self.registry.config['map'])

    def test_valid_static_route(self):
        a, b = self.registry.resolve('C03'), self.registry.resolve('D03')
        route = self.registry.map.plan((a['x'], a['y']), (b['x'], b['y']))
        self.assertGreater(len(route), 1)
        for point in route:
            self.assertTrue(self.registry.map.traversable(self.registry.map.cell(point)))

    def test_out_of_map_route_rejected(self):
        with self.assertRaises(ValueError):
            self.registry.map.plan((999, 999), (0, 0))


class GuardTests(unittest.TestCase):
    def command(self, command=(.1, 0, 0, 0, 0, .2), **changes):
        fields = dict(now=10., command=command, command_time=9.9, state_time=9.9, scan_time=9.9, active_time=9.9, active=True)
        fields.update(changes)
        return allowed_velocity(**fields)

    def test_limits(self):
        self.assertEqual(self.command((10, 0, 0, 0, 0, -10)), (.2, -.4))

    def test_each_stale_input_stops(self):
        for key in ('command_time', 'state_time', 'scan_time', 'active_time'):
            with self.subTest(key=key):
                self.assertIsNone(self.command(**{key: 9.0}))

    def test_future_input_rejected(self):
        self.assertIsNone(self.command(command_time=11.))

    def test_no_goal_no_movement(self):
        self.assertIsNone(self.command(active=False))

    def test_nonfinite_rejected(self):
        for v in (math.nan, math.inf, -math.inf):
            self.assertIsNone(self.command((v, 0, 0, 0, 0, 0)))

    def test_unsupported_motion_rejected(self):
        self.assertIsNone(self.command((.1, .1, 0, 0, 0, 0)))


class Nav2ConfigTests(unittest.TestCase):
    def test_go2_limits_and_sensor_topics(self):
        params = {
            'amcl': {'ros__parameters': {}}, 'bt_navigator': {'ros__parameters': {'plugin_lib_names': ['installed_plugin']}},
            'controller_server': {'ros__parameters': {'progress_checker': {}, 'goal_checker_plugins': ['general_goal_checker'],
                'general_goal_checker': {}, 'FollowPath': {}}},
            'local_costmap': {'local_costmap': {'ros__parameters': {'inflation_layer': {}, 'footprint': 'old'}}},
            'global_costmap': {'global_costmap': {'ros__parameters': {'inflation_layer': {}, 'static_layer': {}}}},
            'planner_server': {'ros__parameters': {'planner_plugins': ['GridBased'], 'GridBased': {'allow_unknown': True}}},
            'velocity_smoother': {'ros__parameters': {}}, 'behavior_server': {'ros__parameters': {}},
        }
        output = configure(params, '/actual_scan', '/actual_odom', .4)
        self.assertEqual(output['bt_navigator']['ros__parameters']['plugin_lib_names'], ['installed_plugin'])
        self.assertEqual(output['controller_server']['ros__parameters']['FollowPath']['max_vel_x'], .2)
        progress = output['controller_server']['ros__parameters']['progress_checker']
        self.assertEqual(progress['movement_time_allowance'], 30.0)
        self.assertFalse(output['planner_server']['ros__parameters']['GridBased']['allow_unknown'])
        local = output['local_costmap']['local_costmap']['ros__parameters']
        self.assertNotIn('footprint', local)
        self.assertEqual(local['robot_radius'], .4)
        self.assertEqual(local['obstacle_layer']['scan']['topic'], '/actual_scan')
        self.assertEqual(output['velocity_smoother']['ros__parameters']['odom_topic'], '/actual_odom')


class Future:
    def __init__(self):
        self.callbacks, self.value = [], None
    def add_done_callback(self, callback):
        self.callbacks.append(callback)
    def result(self):
        return self.value
    def complete(self, value):
        self.value = value
        for callback in self.callbacks:
            callback(self)


class Handle:
    accepted = True
    def __init__(self):
        self.future, self.cancel_count = Future(), 0
    def get_result_async(self):
        return self.future
    def cancel_goal_async(self):
        self.cancel_count += 1


def ns(**kwargs):
    return types.SimpleNamespace(**kwargs)


class Message:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class Pose:
    def __init__(self):
        self.header = ns(frame_id='', stamp=None)
        self.pose = ns(position=ns(x=0., y=0., z=0.), orientation=ns(x=0., y=0., z=0., w=1.))


class FakeClient:
    def __init__(self, *args):
        self.requests, self.ready = [], True
    def server_is_ready(self):
        return self.ready
    def send_goal_async(self, request, **kwargs):
        future = Future()
        self.requests.append((request, future))
        return future


class Publisher:
    def __init__(self):
        self.messages = []
    def publish(self, msg):
        self.messages.append(msg)


class FakeNode:
    def __init__(self, *args):
        pass
    def create_publisher(self, *args):
        return Publisher()
    def create_subscription(self, *args):
        pass
    def create_timer(self, *args):
        pass
    def get_logger(self):
        return ns(info=lambda *args: None)
    def get_clock(self):
        return ns(now=lambda: ns(nanoseconds=10000000000, to_msg=lambda: None))


def fake_ros_modules():
    def module(**kwargs):
        m = types.ModuleType('mock_ros')
        m.__dict__.update(kwargs)
        return m
    return {
        'rclpy': module(), 'rclpy.node': module(Node=FakeNode), 'rclpy.action': module(ActionClient=FakeClient),
        'rclpy.qos': module(QoSProfile=lambda **kw: None, DurabilityPolicy=ns(TRANSIENT_LOCAL=1), ReliabilityPolicy=ns(RELIABLE=1)),
        'rclpy.duration': module(Duration=lambda **kw: None), 'rclpy.time': module(Time=lambda: None),
        'geometry_msgs.msg': module(PoseStamped=Pose), 'nav_msgs.msg': module(OccupancyGrid=Message, Path=Message),
        'nav2_msgs.action': module(ComputePathToPose=ns(Goal=Message), NavigateToPose=ns(Goal=Message)),
        'std_msgs.msg': module(String=Message, Bool=Message), 'action_msgs.msg': module(GoalStatus=ns(STATUS_SUCCEEDED=4)),
        'tf2_ros': module(Buffer=lambda: ns(), TransformListener=lambda *args: None),
    }


class NodeContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry = DestinationRegistry(ROOT / 'config' / 'destinations.json')

    def setUp(self):
        from destination_node import create_node_class
        with patch.dict(sys.modules, fake_ros_modules()):
            cls = create_node_class()
        registry = copy.copy(self.registry)
        registry.config = copy.deepcopy(self.registry.config)
        registry.config['map_coordinates_verified'] = True
        self.node = cls(registry, False)
        self.node.bridge_status = dict(mode='live', ready=True)
        self.node.bridge_status_time = time.monotonic()
        self.tf = ns(transform=ns(translation=ns(x=-.5, y=-.5), rotation=ns(x=0., y=0., z=0., w=1.)))
        point = registry.resolve('D03')
        self.tf.transform.translation.x, self.tf.transform.translation.y = point['x'], point['y']
        self.node.current_pose = lambda: self.tf

    def request(self):
        self.node.on_request(Message(data='C03'))
        handle = Handle()
        self.node.planner.requests[-1][1].complete(handle)
        return handle

    def test_plan_uses_current_pose(self):
        self.request()
        request = self.node.planner.requests[-1][0]
        self.assertTrue(request.use_start)
        self.assertEqual(request.start.pose.position.x, self.tf.transform.translation.x)
        self.assertEqual(self.node.phase, 'planning')

    def test_plan_only_never_navigates(self):
        handle = self.request()
        handle.future.complete(ns(status=4, result=ns(path=ns(poses=[1, 2]))))
        self.assertEqual(len(self.node.navigator.requests), 0)
        self.assertEqual(self.node.phase, 'idle')

    def test_live_dispatches_navigation_after_plan(self):
        self.node.live = True
        handle = self.request()
        handle.future.complete(ns(status=4, result=ns(path=ns(poses=[1, 2]))))
        self.assertEqual(len(self.node.navigator.requests), 1)
        self.assertEqual(self.node.phase, 'navigating')
        self.assertFalse(self.node.active_pub.messages[-1].data if self.node.active_pub.messages else False)

    def test_busy_does_not_replace_goal(self):
        self.request()
        self.node.on_request(Message(data='D03'))
        self.assertEqual(len(self.node.planner.requests), 1)

    def test_unverified_map_blocks_live_goal(self):
        self.node.live = True
        self.node.config['map_coordinates_verified'] = False
        self.node.on_request(Message(data='C03'))
        self.assertEqual(self.node.planner.requests, [])

    def test_live_goal_requires_ready_bridge(self):
        self.node.live = True
        self.node.bridge_status = dict(mode='live', ready=False, reason='no scan')
        self.node.on_request(Message(data='C03'))
        self.assertEqual(self.node.planner.requests, [])
        self.assertIn('no scan', self.node.last_status['reason'])

    def test_live_goal_requires_recent_bridge_status(self):
        self.node.live = True
        self.node.bridge_status_time = -math.inf
        self.node.on_request(Message(data='C03'))
        self.assertEqual(self.node.planner.requests, [])

    def test_direct_coordinate_goal(self):
        point = self.node.registry.resolve('C03')
        self.node.on_request(Message(data=json.dumps(dict(x=point['x'], y=point['y']))))
        self.assertEqual(len(self.node.planner.requests), 1)
        self.assertEqual(self.node.goal['id'], 'coordinate')

    def test_unavailable_nav2_rejected(self):
        self.node.planner.ready = False
        self.node.on_request(Message(data='C03'))
        self.assertEqual(self.node.phase, 'idle')
        self.assertEqual(self.node.planner.requests, [])

    def test_cancel_before_goal_acceptance(self):
        self.node.on_request(Message(data='C03'))
        self.node.cancel()
        handle = Handle()
        self.node.planner.requests[-1][1].complete(handle)
        self.assertEqual(handle.cancel_count, 1)
        handle.future.complete(ns(status=5, result=None))
        self.assertEqual(self.node.phase, 'idle')

    def test_planning_failure_never_moves(self):
        handle = self.request()
        handle.future.complete(ns(status=6, result=None))
        self.assertEqual(self.node.navigator.requests, [])
        self.assertEqual(self.node.phase, 'idle')

    def test_empty_path_fails_without_leaving_cancel_pending(self):
        handle = self.request()
        handle.future.complete(ns(status=4, result=ns(path=ns(poses=[]))))
        self.assertEqual(self.node.phase, 'idle')
        self.assertEqual(self.node.last_status['state'], 'failed')
        self.assertEqual(self.node.navigator.requests, [])

    def test_arrival_requires_matching_measured_position(self):
        self.node.live = True
        handle = self.request()
        handle.future.complete(ns(status=4, result=ns(path=ns(poses=[1, 2]))))
        navigation = Handle()
        self.node.navigator.requests[-1][1].complete(navigation)
        self.tf.transform.translation.x = self.node.goal['x']
        self.tf.transform.translation.y = self.node.goal['y']
        navigation.future.complete(ns(status=4, result=None))
        self.assertEqual(self.node.last_status['state'], 'arrived')
        self.assertFalse(self.node.active_pub.messages[-1].data)

    def test_incorrect_arrival_response_is_failure(self):
        self.node.live = True
        handle = self.request()
        handle.future.complete(ns(status=4, result=ns(path=ns(poses=[1, 2]))))
        navigation = Handle()
        self.node.navigator.requests[-1][1].complete(navigation)
        self.tf.transform.translation.x = self.node.goal['x'] + 1.
        navigation.future.complete(ns(status=4, result=None))
        self.assertEqual(self.node.last_status['state'], 'failed')
        self.assertEqual(self.node.phase, 'idle')
        self.assertFalse(self.node.active_pub.messages[-1].data)

    def test_pose_loss_cancels(self):
        handle = self.request()
        def unavailable():
            raise ValueError('no TF')
        self.node.current_pose = unavailable
        self.node.tick()
        self.assertEqual(handle.cancel_count, 1)
        self.assertEqual(self.node.phase, 'canceling')
        self.assertFalse(self.node.active_pub.messages[-1].data)

    def test_map_mismatch(self):
        m = self.node.registry.map
        data = [v for y in reversed(range(m.height)) for v in m.occupancy[y * m.width:(y + 1) * m.width]]
        msg = ns(header=ns(frame_id='map'), info=ns(width=m.width, height=m.height, resolution=m.resolution,
            origin=ns(position=ns(x=m.origin[0], y=m.origin[1]), orientation=ns(x=0., y=0., z=0., w=1.))), data=data)
        self.node.on_map(msg)
        self.assertTrue(self.node.map_ok)
        msg.data = list(data)
        msg.data[0] = 0 if data[0] != 0 else 100
        self.node.on_map(msg)
        self.assertFalse(self.node.map_ok)


if __name__ == '__main__':
    unittest.main()
