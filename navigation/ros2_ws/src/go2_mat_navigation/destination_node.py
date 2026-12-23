#!/usr/bin/env python3
"""② named destination -> map coordinates, ③ Nav2 planning, ④ NavigateToPose."""
import argparse
import json
import math
from pathlib import Path
import signal
import time

from map_model import DestinationRegistry, parse_request
from motion_guard import MAX_LINEAR_MPS, final_heading, route_length

PLANNING_TIMEOUT_S = 15.
# 走行中に入力（点群・TF・リースなど）が途切れても、この秒数までは止まって待ち、戻れば続ける。
# 途切れている間はGO2移動変換が機体を止めている。以前は一瞬の途切れで案内全体を中止していた。
UNREADY_GRACE_S = 12.
# 目的地が人や物で塞がっているとき、走行エンジンは近くの空いた所で到着とする（local_nav.pyのgoal_search）。
ARRIVAL_CHECK_M = 1.6


def create_node_class():
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path as RosPath
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from std_msgs.msg import String, Bool
    from action_msgs.msg import GoalStatus
    import tf2_ros

    class DestinationNode(Node):
        def __init__(self, registry, live, max_linear=MAX_LINEAR_MPS, hold_topic=''):
            super().__init__('go2_destination_navigation')
            self.registry, self.live = registry, live
            self.max_linear = max_linear
            # 障害物担当の監視（perception_monitor）。Noneなら確認しない。
            self.perception_ready_reason = None
            # 人の通過待ち（hold）の間は走行の制限時間を進めない。
            self.hold, self.hold_time, self.last_tick = False, -math.inf, time.monotonic()
            self.config = registry.config
            self.frame = self.config.get('frame_id', 'map')
            self.base = self.config.get('base_frame', 'base_link')
            self.phase, self.token, self._goal_handle = 'idle', 0, None
            self.goal = None
            self.map_ok = False
            self.lifecycle_ready = True
            self.request_id = ''
            self.bridge_status = None
            self.bridge_status_time = -math.inf
            self.started = self.cancel_started = 0.0
            self.unready_since = None
            self.cancel_reason = ''
            self.buffer = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buffer, self)
            self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
            self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.status_pub = self.create_publisher(String, '/go2_nav/status', 10)
            self.active_pub = self.create_publisher(Bool, '/go2_nav/active', 10)
            self.path_pub = self.create_publisher(RosPath, '/go2_nav/planned_path',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(String, '/go2_nav/destination', self.on_request, 10)
            self.create_subscription(Bool, '/go2_nav/cancel', lambda m: self.cancel('user_cancel') if m.data else None, 10)
            self.create_subscription(String, '/go2_nav/bridge_status', self.on_bridge_status, 10)
            if hold_topic:
                self.create_subscription(Bool, hold_topic, self.on_hold, 10)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
            self.create_timer(.1, self.tick)
            self.publish_status('ready', mode='live' if live else 'plan_only')

        def publish_status(self, state, **fields):
            data = dict(state=state, phase=self.phase, request_id=self.request_id, **fields)
            self.last_status = data
            self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))
            self.get_logger().info(json.dumps(data, ensure_ascii=False))

        def on_bridge_status(self, msg):
            try:
                value = json.loads(msg.data)
                if isinstance(value, dict):
                    self.bridge_status, self.bridge_status_time = value, time.monotonic()
            except (ValueError, TypeError):
                pass

        def on_hold(self, msg):
            self.hold, self.hold_time = bool(msg.data), time.monotonic()

        def ready_reason(self, check_bridge=True):
            try:
                if self.perception_ready_reason is not None:
                    reason = self.perception_ready_reason()
                    if reason:
                        return reason
                if not self.lifecycle_ready:
                    return '走行エンジンの準備を待っています'
                self.current_pose()
                if not self.planner.server_is_ready():
                    return 'Nav2の経路計画アクションが起動していません'
                if self.live:
                    if not self.config.get('map_coordinates_verified', False):
                        return '地図と実機の座標確認が未設定です（確認後に--map-verifiedを指定）'
                    if not self.navigator.server_is_ready():
                        return 'Nav2の移動アクションが起動していません'
                    if check_bridge:
                        if time.monotonic() - self.bridge_status_time > 1.5 or not self.bridge_status:
                            return 'GO2移動変換プログラムの状態が受信できません'
                        if self.bridge_status.get('mode') != 'live' or not self.bridge_status.get('ready', False):
                            return str(self.bridge_status.get('reason', 'GO2移動変換の準備が完了していません'))
                return None
            except Exception as exc:
                return str(exc)

        def on_map(self, msg):
            model = self.registry.map
            q = msg.info.origin.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            diff = lambda a, b: abs(a - b) < 1e-5
            # OccupancyGrid is bottom-up; PGM is top-down.
            expected = [v for y in reversed(range(model.height)) for v in model.occupancy[y * model.width:(y + 1) * model.width]]
            self.map_ok = (msg.header.frame_id == self.frame and msg.info.width == model.width and msg.info.height == model.height
                           and diff(msg.info.resolution, model.resolution)
                           and diff(msg.info.origin.position.x, model.origin[0]) and diff(msg.info.origin.position.y, model.origin[1])
                           and abs((yaw - model.origin[2] + math.pi) % (2 * math.pi) - math.pi) < 1e-5
                           and list(msg.data) == expected)
            if not self.map_ok:
                self.publish_status('map_mismatch', reason='Nav2の/mapと目的地設定の地図が一致しません')

        def current_pose(self):
            if not self.map_ok:
                raise ValueError('一致する/mapが未受信です')
            tf = self.buffer.lookup_transform(self.frame, self.base, Time(), timeout=Duration(seconds=0.0))
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
            now = self.get_clock().now().nanoseconds / 1e9
            if not -.5 <= now - stamp <= .75:
                raise ValueError('地図上の現在位置TFが古い、または時刻が一致しません')
            p, q = tf.transform.translation, tf.transform.rotation
            values = [p.x, p.y, q.x, q.y, q.z, q.w]
            if not all(math.isfinite(v) for v in values) or abs(sum(v * v for v in values[2:]) - 1) > .05:
                raise ValueError('現在位置が不正です')
            return tf

        def make_pose(self, x, y, yaw):
            pose = PoseStamped()
            pose.header.frame_id = self.frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            return pose

        def on_request(self, msg):
            # 断る場合は、断った指示のIDをrejected_request_idに入れる（request_idは進行中・前回の指示のまま）。
            # 音声対話（integration/guide_session.py）が、自分の指示への返事かどうかを見分けるのに使う。
            try:
                asked = parse_request(msg.data)[1]
            except Exception:
                asked = ''
            if self.phase != 'idle':
                self.publish_status('rejected_busy', reason='移動・計画・取消処理中です。新しい指示は予約しません',
                                    rejected_request_id=asked)
                return
            try:
                destination, request_id = parse_request(msg.data)
                goal = self.registry.resolve(destination)
                if self.live and not self.config.get('map_coordinates_verified', False):
                    raise ValueError('地図と実機の座標整合を確認し、設定のmap_coordinates_verifiedをtrueにしてください')
                reason = self.ready_reason()
                if reason:
                    raise ValueError(reason)
                tf = self.current_pose()
                if not self.planner.server_is_ready():
                    raise ValueError('Nav2の/compute_path_to_poseアクションが起動していません')
                if self.live and not self.navigator.server_is_ready():
                    raise ValueError('Nav2の/navigate_to_poseアクションが起動していません')
                if not self.registry.map.traversable(self.registry.map.cell((tf.transform.translation.x, tf.transform.translation.y))):
                    raise ValueError('現在位置が地図の走行可能領域外です。自己位置推定を確認してください')
                self.request_id, self.goal = request_id, goal
                self.phase, self.started, self._goal_handle = 'planning', time.monotonic(), None
                self.unready_since = None
                self.token += 1
                token = self.token
                request = ComputePathToPose.Goal()
                request.goal = self.make_pose(goal['x'], goal['y'], goal['yaw'])
                request.start = self.make_pose(tf.transform.translation.x, tf.transform.translation.y, 0)
                request.start.pose.orientation = tf.transform.rotation
                request.use_start = True
                self.publish_status('planning', destination=goal)
                self.planner.send_goal_async(request).add_done_callback(lambda f: self.accepted(f, token, 'planning'))
            except Exception as exc:
                if self.phase == 'planning':
                    self.phase = 'idle'
                self.publish_status('rejected', reason=str(exc), rejected_request_id=asked)

        def accepted(self, future, token, expected):
            try:
                handle = future.result()
                if not handle.accepted:
                    if token == self.token:
                        self.finish('rejected_by_server')
                    return
                if token != self.token:
                    handle.cancel_goal_async()
                    return
                self._goal_handle = handle
                handle.get_result_async().add_done_callback(lambda f: self.result(f, token, expected))
                if self.phase != expected:
                    handle.cancel_goal_async()
                elif expected == 'navigating':
                    self.publish_status('navigating', destination=self.goal)
            except Exception as exc:
                self.cancel('action_error: ' + str(exc))

        def result(self, future, token, expected):
            if token != self.token:
                return
            try:
                result = future.result()
                if self.phase == 'canceling':
                    self.finish('canceled', reason=self.cancel_reason)
                    return
                if self.phase != expected:
                    return
                if result.status != GoalStatus.STATUS_SUCCEEDED:
                    self.finish('failed', action_status=result.status)
                    return
                if expected == 'planning':
                    path = result.result.path
                    if not path.poses:
                        raise ValueError('計画結果の経路が空です')
                    points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
                    length = route_length(points)
                    # 到着時の向きは経路の最後の進行方向にする（マットの向きに合わせる旋回をさせない）。
                    heading = final_heading(points)
                    if heading is not None:
                        self.goal = dict(self.goal, yaw=heading)
                    self.path_pub.publish(path)
                    self.publish_status('planned', pose_count=len(path.poses), destination=self.goal,
                                        path_length_m=length)
                    if not self.live:
                        self.finish('plan_complete')
                        return
                    self.current_pose()
                    request = NavigateToPose.Goal()
                    request.pose = self.make_pose(self.goal['x'], self.goal['y'], self.goal['yaw'])
                    self.phase, self.started, self._goal_handle = 'navigating', time.monotonic(), None
                    self.navigator.send_goal_async(request, feedback_callback=self.feedback).add_done_callback(lambda f: self.accepted(f, token, 'navigating'))
                else:
                    tf = self.current_pose()
                    p = tf.transform.translation
                    # 到着は位置だけで確かめる（向きはNav2側でも判定しない）。
                    distance = math.hypot(p.x - self.goal['x'], p.y - self.goal['y'])
                    if distance > ARRIVAL_CHECK_M:
                        raise ValueError('到着応答と実測位置が一致しません')
                    self.finish('arrived', destination=self.goal, distance_m=round(distance, 2))
            except Exception as exc:
                if self.phase == expected:
                    # This action has already returned; drop motion permission immediately.
                    self.finish('failed', reason=str(exc))
                else:
                    self.cancel(str(exc))

        def feedback(self, msg):
            # High-rate feedback is not logged; state is published on transitions.
            pass

        def finish(self, state, **fields):
            self.phase, self._goal_handle = 'idle', None
            self.active_pub.publish(Bool(data=False))
            self.publish_status(state, **fields)

        def cancel(self, reason='canceled'):
            self.active_pub.publish(Bool(data=False))
            if self.phase in ('idle', 'canceling', 'fault'):
                return
            self.phase, self.cancel_started = 'canceling', time.monotonic()
            self.cancel_reason = reason
            self.publish_status('canceling', reason=reason)
            if self._goal_handle is not None:
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception as exc:
                    self.publish_status('cancel_error', reason=str(exc))

        def tick(self):
            if self.phase in ('planning', 'navigating'):
                try:
                    reason = self.ready_reason()
                    if reason is None:
                        if self.unready_since is not None:
                            self.get_logger().info('走行の条件が戻ったので続けます')
                        self.unready_since = None
                    elif self.unready_since is None:
                        self.unready_since = time.monotonic()
                        self.get_logger().warning(f'止まって待ちます（最長{UNREADY_GRACE_S:.0f}秒）: {reason}')
                    elif time.monotonic() - self.unready_since > UNREADY_GRACE_S:
                        raise ValueError(reason)
                    # 走行には制限時間を設けない（進まなければNav2の進捗確認・再試行の後に失敗が返る）。
                    if self.phase == 'planning' and time.monotonic() - self.started > PLANNING_TIMEOUT_S:
                        raise ValueError(f'経路計画の制限時間（{PLANNING_TIMEOUT_S:.0f}秒）を超えました')
                except Exception as exc:
                    self.cancel(str(exc))
            if self.phase == 'canceling' and time.monotonic() - self.cancel_started > 5:
                # Do not accept a new goal after an unconfirmed cancellation.
                self.phase = 'fault'
                self.publish_status('cancel_unconfirmed', reason='停止を確認し、このノードを再起動してください')
            self.active_pub.publish(Bool(data=self.live and self.phase == 'navigating' and self._goal_handle is not None))

    return DestinationNode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(Path(__file__).parent / 'config' / 'destinations.json'))
    parser.add_argument('--resolve', help='ROS不要。目的地を座標に変換して終了')
    parser.add_argument('--offline-start', nargs=2, type=float, metavar=('X', 'Y'), help='--resolveと組み合わせ、静的地図で経路を計算')
    parser.add_argument('--live', action='store_true', help='Nav2へ移動目標を送信する（省略時は経路計画のみ）')
    args, ros_args = parser.parse_known_args()
    try:
        registry = DestinationRegistry(args.config)
    except (ValueError, OSError, KeyError) as exc:
        parser.error(str(exc))
    if args.resolve:
        try:
            destination, request_id = parse_request(args.resolve)
            goal = registry.resolve(destination)
            result = dict(destination=goal, frame_id=registry.config.get('frame_id', 'map'), robot_commands_sent=False)
            if args.offline_start:
                result['path_xy'] = registry.map.plan(args.offline_start, (goal['x'], goal['y']))
        except (ValueError, OSError, KeyError) as exc:
            parser.error(str(exc))
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Bool
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = create_node_class()(registry, args.live)
    def stop(signum, frame):
        raise KeyboardInterrupt
    for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.cancel('shutdown')
        end = time.monotonic() + 1
        while time.monotonic() < end and node.phase == 'canceling' and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.02)
    finally:
        node.active_pub.publish(Bool(data=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
