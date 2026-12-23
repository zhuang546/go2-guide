#!/usr/bin/env python3
"""LiDARとオドメトリから障害物を避けて目的地へ進む走行エンジン（Nav2のplanner・controllerの代わり）。

判断の本体はlocal_nav.py。このノードはROSとの受け渡しだけを行う。Nav2と同じ名前のAction・Topicを出すので、
目的地プログラム・GO2移動変換・案内・画面はそのまま使える。
  Action    /compute_path_to_pose, /navigate_to_pose
  Service   /lifecycle_manager_navigation/is_active（準備ができたか）
  配信      /cmd_vel, /plan, /global_costmap/costmap, /map, /go2_nav/local_nav（状態のJSON）
記録は1秒ごとの1行と、logs/nav_record_*.pkl（navigation/sim/replay.pyで再生。GO2_NAV_RECORD=0で無効）。
"""
import argparse
import array
import bisect
import json
import math
import os
from pathlib import Path
import pickle
import time

import numpy as np

from go2_restamp import RESTAMPED_CLOUD, RESTAMPED_ODOM
from local_nav import LocalNavigator, NavConfig, wrap
from map_model import DestinationRegistry

ROOT = Path(__file__).resolve().parent
FIELD_PROFILE = ROOT.parent / 'go2_perception' / 'config' / 'go2_field.yaml'
STATUS_TOPIC = '/go2_nav/local_nav'
# 点群の時刻は走査（約1/15秒）の始まり（2026-11-18の記録：受信までの遅れがオドメトリより約68 ms長い）。
# 回転中のずれを減らすため、走査の中央の時刻の姿勢を使う。
CLOUD_MIDDLE_S = .033
CLOUD_TIMEOUT_S = 1.0     # 点群がこれより古ければ止まって待つ
ODOM_TIMEOUT_S = .4       # オドメトリがこれより古ければ止まって待つ


def quat_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def cloud_xyz(msg):
    """PointCloud2 → 点（N×3。非数と原点の点を除く）と、点ごとの時刻（ヘッダーの時刻からの秒数。使えなければNone）。"""
    offsets = {f.name: f.offset for f in msg.fields if f.name in ('x', 'y', 'z') or (f.name == 'time' and f.datatype == 7)}
    order = '>' if msg.is_bigendian else '<'
    names = [n for n in ('x', 'y', 'z', 'time') if n in offsets]
    dtype = np.dtype(dict(names=names, formats=[order + 'f4'] * len(names),
                          offsets=[offsets[n] for n in names], itemsize=msg.point_step))
    raw = np.frombuffer(msg.data, dtype, count=msg.width * msg.height)
    points = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float32)
    keep = np.isfinite(points).all(axis=1) & (np.abs(np.nan_to_num(points)).sum(axis=1) > .05)
    times = raw['time'][keep].astype(float) if 'time' in names else None
    if times is not None and not (len(times) and np.isfinite(times).all() and -.2 <= times.min()
                                  and times.max() <= .2 and .01 < np.ptp(times)):
        times = None
    return points[keep], times


def deskew(points, times, pose_at, middle, slices=6):
    """機体座標の点を、点ごとの時刻の姿勢を使って、時刻middleの機体座標へそろえる。

    1回の点群の走査には約66 msかかり、その間に機体が回る（0.9 rad/sで約3.4度。2 m先で12 cm）。まとめて1つの姿勢で
    扱うと、旋回中に障害物が横へ広がって見える。pose_at(秒)は(x, y, 四元数)かNone。
    """
    if times is None or pose_at(middle) is None:
        return points
    x0, y0, q0 = pose_at(middle)
    back, out = quat_matrix(*q0).T, np.array(points, float)
    edges = np.linspace(times.min(), times.max(), slices + 1)
    index = np.clip(np.searchsorted(edges, times, side='right') - 1, 0, slices - 1)
    for i in range(slices):
        pick, pose = index == i, pose_at((edges[i] + edges[i + 1]) / 2)
        if pose is not None and pick.any():
            shift = np.array([pose[0] - x0, pose[1] - y0, 0.])
            out[pick] = (out[pick] @ quat_matrix(*pose[2]).T + shift) @ back.T
    return out


class PoseBuffer:
    """オドメトリの履歴。点群の時刻の姿勢を取り出す。"""

    def __init__(self, seconds=3.):
        self.times, self.items, self.seconds = [], [], seconds

    def add(self, stamp, x, y, quaternion):
        """履歴に加える。前の時刻より古ければ使わず、Falseを返す。"""
        if self.times and stamp <= self.times[-1]:
            if self.times[-1] - stamp > 1.:      # 時計が大きく戻ったら測り直す
                self.times, self.items = [], []
            else:
                return False
        self.times.append(stamp)
        self.items.append((x, y, quaternion))
        if len(self.times) > 700 or stamp - self.times[0] > 2 * self.seconds:
            cut = bisect.bisect_left(self.times, stamp - self.seconds)
            self.times, self.items = self.times[cut:], self.items[cut:]
        return True

    def at(self, stamp, tolerance=.15):
        """stampに最も近い(x, y, 四元数)。離れすぎていればNone。"""
        if not self.times:
            return None
        i = bisect.bisect_left(self.times, stamp)
        near = min((j for j in (i - 1, i) if 0 <= j < len(self.times)), key=lambda j: abs(self.times[j] - stamp))
        return self.items[near] if abs(self.times[near] - stamp) <= tolerance else None


def quaternion_yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def static_cells(model):
    """地図（occupancyは行0が上端）→ 行0が下端のbool格子。未知も通れない扱い。"""
    grid = np.asarray(model.occupancy).reshape(model.height, model.width)[::-1]
    return grid != 0


def make_node(registry, cloud_topic, odom_topic, cmd_topic, record=True):
    from action_msgs.msg import GoalStatus  # noqa: F401  （型の読み込み確認を起動時に行う）
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.task import Future
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformException, TransformListener
    import yaml

    profile = yaml.safe_load(FIELD_PROFILE.read_text(encoding='utf-8'))
    model = registry.map
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

    class LocalNavNode(Node):
        def __init__(self):
            super().__init__('go2_local_nav')
            self.nav = LocalNavigator(model.width, model.height, model.resolution, model.origin[:2], static_cells(model))
            self.lidar_frame = profile['lidar_frame']
            self.lidar_r = quat_matrix(*profile['quaternion_xyzw'])
            self.lidar_t = np.asarray(profile['translation_m'], float)
            self.odom = PoseBuffer()
            self.odom_seen = self.cloud_seen = -math.inf    # 受信時刻（単調増加）
            self.pending = None
            self.offset = None                              # map→odomの(x, y, yaw)
            self.clouds = self.dropped = 0
            self.sending = True                             # 速度指令がGo2へ送られているか
            self.goal_handle = self.done = None
            self.command, self.slowest = None, 0.
            self.logged_at, self.logged_state, self.shown_at = -math.inf, None, -math.inf
            self.recorder = open_record() if record else None
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.cmd_pub = self.create_publisher(Twist, cmd_topic, 1)
            self.plan_pub = self.create_publisher(RosPath, '/plan', 1)
            self.costmap_pub = self.create_publisher(OccupancyGrid, '/global_costmap/costmap', latched)
            self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
            self.status_pub = self.create_publisher(String, STATUS_TOPIC, 10)
            self.create_subscription(Odometry, odom_topic, self.on_odom, QoSProfile(depth=50))
            self.create_subscription(PointCloud2, cloud_topic, self.on_cloud, qos_profile_sensor_data)
            self.create_subscription(String, '/go2_nav/bridge_status', self.on_bridge, 10)
            self.create_service(Trigger, '/lifecycle_manager_navigation/is_active', self.on_ready)
            self.plan_server = ActionServer(self, ComputePathToPose, '/compute_path_to_pose', self.compute_path)
            self.nav_server = ActionServer(self, NavigateToPose, '/navigate_to_pose', self.navigate,
                                           goal_callback=lambda _: GoalResponse.ACCEPT if self.goal_handle is None else GoalResponse.REJECT,
                                           cancel_callback=lambda _: CancelResponse.ACCEPT)
            self.map_pub.publish(self.grid_message(np.asarray(model.occupancy).reshape(model.height, model.width)[::-1]))
            self.create_timer(.1, self.control)
            self.create_timer(.05, self.update_offset)
            self.get_logger().info(f'走行エンジンを開始しました（地図 {model.width}×{model.height}、{NavConfig()}）')

        # --- 入力 ---
        def update_offset(self):
            try:
                tf = self.buffer.lookup_transform('map', 'odom', Time()).transform
            except TransformException:
                return
            q = tf.rotation
            self.offset = (tf.translation.x, tf.translation.y, quaternion_yaw((q.x, q.y, q.z, q.w)))

        def on_odom(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            values = (p.x, p.y, q.x, q.y, q.z, q.w)
            if not all(map(math.isfinite, values)) or abs(sum(v * v for v in values[2:]) - 1) > .05:
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            if not self.odom.add(stamp, p.x, p.y, values[2:]):
                return          # PCの時計が戻った間は位置が更新されない。古い位置のまま進まない
            self.odom_seen = time.monotonic()
            if self.pending is not None and stamp >= self.pending[0]:
                self.integrate(*self.pending[1:])
                self.pending = None

        def on_bridge(self, msg):
            try:
                self.sending = json.loads(msg.data).get('moving') is not False
            except (ValueError, AttributeError):
                pass

        def on_cloud(self, msg):
            if msg.header.frame_id != self.lidar_frame:
                self.get_logger().warning(f'点群の座標系が{self.lidar_frame}ではありません: {msg.header.frame_id}', once=True)
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            points, times = cloud_xyz(msg)
            if times is None and self.clouds == 0:
                self.get_logger().warning('点群に点ごとの時刻（time）がないため、旋回中の補正なしで使います', once=True)
            needed = stamp + (CLOUD_MIDDLE_S if times is None else float(times.max()))
            if self.odom.times and self.odom.times[-1] >= needed:
                self.integrate(stamp, points, times)
            else:
                self.pending = (needed, stamp, points, times)      # その時刻のオドメトリが届いてから使う

        def integrate(self, stamp, points, times):
            middle = CLOUD_MIDDLE_S if times is None else float(times.min() + times.max()) / 2
            odom = self.odom.at(stamp + middle)
            if odom is None or self.offset is None or not len(points):
                self.dropped += 1
                return
            now = time.monotonic()
            pose = self.to_map(odom[0], odom[1], quaternion_yaw(odom[2]))
            rotation = yaw_matrix(self.offset[2]) @ quat_matrix(*odom[2])
            points = deskew(points @ self.lidar_r.T + self.lidar_t, times, lambda t: self.odom.at(stamp + t), middle)
            self.nav.on_cloud(points, rotation, pose, self.lidar_t, now)
            self.cloud_seen = now
            self.clouds += 1
            self.slowest = max(self.slowest, time.monotonic() - now)
            if self.recorder:
                raw = (points - self.lidar_t) @ self.lidar_r           # 記録はLiDAR座標（補正済み）
                pickle.dump(('cloud', now, raw.astype(np.float16), odom, self.offset), self.recorder)

        def to_map(self, x, y, yaw):
            ox, oy, angle = self.offset
            c, s = math.cos(angle), math.sin(angle)
            return ox + c * x - s * y, oy + s * x + c * y, wrap(angle + yaw)

        def pose(self):
            """今の地図上の(x, y, yaw)。オドメトリが古ければNone。"""
            if self.offset is None or not self.odom.items or time.monotonic() - self.odom_seen > ODOM_TIMEOUT_S:
                return None
            x, y, q = self.odom.items[-1]
            return self.to_map(x, y, quaternion_yaw(q))

        def problem(self):
            """進めない理由。なければNone。"""
            if self.offset is None:
                return '初期位置の対応付け（map→odom）を待っています'
            if self.pose() is None:
                return 'オドメトリが届いていません'
            if time.monotonic() - self.cloud_seen > CLOUD_TIMEOUT_S:
                return 'LiDARの点群が届いていません'
            return None

        def on_ready(self, _, response):
            response.message = self.problem() or ('' if self.clouds >= 15 else '周囲の障害物を記憶しています')
            response.success = not response.message
            return response

        # --- Action ---
        def compute_path(self, handle):
            pose, result = self.pose(), ComputePathToPose.Result()
            if pose is None:
                handle.abort()
                return result
            goal = handle.request.goal.pose.position
            points = self.nav.replan(pose, (goal.x, goal.y), time.monotonic())
            result.path = self.path_message(points)
            handle.succeed()
            return result

        async def navigate(self, handle):
            goal = handle.request.pose.pose.position
            self.goal_handle, self.done = handle, Future()
            self.nav.set_goal((goal.x, goal.y))
            self.get_logger().info(f'走行開始 目的地=({goal.x:.2f}, {goal.y:.2f})')
            if self.recorder:
                pickle.dump(('goal', time.monotonic(), (goal.x, goal.y)), self.recorder)
            outcome = await self.done
            self.goal_handle = None
            self.nav.cancel()
            self.get_logger().info(f'走行終了: {outcome} 位置={self.pose()}')
            if self.recorder:
                pickle.dump(('end', time.monotonic(), outcome), self.recorder)
                self.recorder.flush()
            {'arrived': handle.succeed, 'canceled': handle.canceled}.get(outcome, handle.abort)()
            return NavigateToPose.Result()

        # --- 走行 ---
        def control(self):
            started = time.monotonic()
            handle, twist = self.goal_handle, Twist()
            pose, problem = self.pose(), self.problem()
            if handle is None or self.done.done():
                self.command = None
                self.show(started, pose, idle=True)
                if started - self.logged_at >= 5. and pose is not None:
                    self.logged_at, self.logged_state = started, 'idle'
                    self.get_logger().info(f'待機 位置=({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):+.0f}度) 点群={self.clouds}(破棄{self.dropped})'
                                           f'{self.nearest_text(pose)}' + (f' 未準備: {problem}' if problem else ''))
                return
            if handle.is_cancel_requested or not handle.is_active:
                self.cmd_pub.publish(twist)
                self.done.set_result('canceled' if handle.is_cancel_requested else 'aborted')
                return
            if problem is not None or not self.sending:
                self.nav.pushed = None          # 指令がGo2に届いていない間は「指令しても動かない」と数えない
            if problem is not None:
                self.cmd_pub.publish(twist)
                self.log(started, pose, problem)
                return
            command = self.command = self.nav.step(started, pose)
            twist.linear.x, twist.linear.y, twist.angular.z = float(command.vx), float(command.vy), float(command.wz)
            self.cmd_pub.publish(twist)
            self.slowest = max(self.slowest, time.monotonic() - started)
            if self.recorder:
                pickle.dump(('step', started, pose, (command.vx, command.vy, command.wz, command.state)), self.recorder)
            self.log(started, pose)
            if command.state in ('arrived', 'failed'):
                self.done.set_result(command.state)
                return
            self.show(started, pose)

        def log(self, now, pose, problem=None):
            """1秒ごとと状態が変わったときに、判断の根拠を1行残す。"""
            state = problem or self.command.state
            if state == self.logged_state and now - self.logged_at < 1.:
                return
            self.logged_at, self.logged_state = now, state
            if problem is not None:
                self.get_logger().warning('停止して待っています: ' + problem)
                return
            c, nav = self.command, self.nav
            ix, iy = nav.planner.cell(pose[0], pose[1])
            text = (f'{c.state:7s} 位置=({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):+.0f}度) '
                    f'指令=({c.vx:.2f},{c.vy:+.2f},{c.wz:+.2f}) 前方の空き={c.free:.2f} 周囲の空き={nav.planner.clearance[iy, ix]:.2f} '
                    f'残りコスト={nav.planner.cost_to_go(pose[0], pose[1]):.1f} 回転={math.degrees(nav.spin):.0f}度')
            if c.blocked_xy is not None:
                text += f' 妨げ=({c.blocked_xy[0]:.2f},{c.blocked_xy[1]:.2f})'
            if nav.planner.goal_blocked():
                text += ' 目的地が塞がっている'
            if nav.stuck:
                text += f' 動けず下がった={nav.stuck}回'
            if nav.keeping:
                text += ' 今の経路が空くのを待っている' if nav.follower.patient else ' 別の道の様子を見ている'
            text += self.nearest_text(pose)
            a, b, height = nav.floor.plane
            self.get_logger().info(f'{text} | 点群={self.clouds}(破棄{self.dropped}) 床=({a:+.3f},{b:+.3f},{height:+.3f}) 最長処理={self.slowest * 1e3:.0f}ms')
            self.slowest = 0.

        def nearest_text(self, pose):
            """最も近い障害物の、機体から見た位置（前x・左y）。何も無いのに出ていれば、機体やケーブルの点を疑う。"""
            points = self.nav.near_obstacles(pose) - np.asarray(pose[:2])
            if not len(points):
                return ' 近い障害物=なし'
            x, y = points[np.argmin(np.hypot(points[:, 0], points[:, 1]))]
            c, s = math.cos(pose[2]), math.sin(pose[2])
            return f' 近い障害物=(前{c * x + s * y:+.2f},左{-s * x + c * y:+.2f})'

        def show(self, now, pose, idle=False):
            """案内・画面用に、経路・障害物・状態を0.5秒ごとに出す。"""
            if now - self.shown_at < .5:
                return
            self.shown_at = now
            nav = self.nav
            clearance = nav.planner.distances(nav.grid.occupied() | nav.static) if idle else nav.planner.clearance
            cost = np.where(clearance <= 0., 100, np.where(clearance < nav.cfg.hard_clearance, 99,
                            np.clip(98 * (nav.cfg.soft_clearance - clearance) / nav.cfg.soft_clearance, 0, 98)))
            self.costmap_pub.publish(self.grid_message(cost))
            status = dict(state='idle')
            if not idle:
                self.plan_pub.publish(self.path_message(nav.path))
                steps = np.diff(nav.path, axis=0)
                distance = float(np.hypot(steps[:, 0], steps[:, 1]).sum())
                c = self.command
                status = dict(state=c.state, x=round(pose[0], 2), y=round(pose[1], 2), yaw_deg=round(math.degrees(pose[2])),
                              free_m=round(c.free, 2), remaining_m=round(distance, 2),
                              blocked_xy=None if c.blocked_xy is None else [round(float(v), 2) for v in c.blocked_xy])
                feedback = NavigateToPose.Feedback()
                feedback.current_pose = self.pose_message(*pose)
                feedback.distance_remaining = distance
                self.goal_handle.publish_feedback(feedback)
            self.status_pub.publish(String(data=json.dumps(status)))

        # --- メッセージ ---
        def pose_message(self, x, y, yaw):
            msg = PoseStamped()
            msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = float(x), float(y)
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            return msg

        def path_message(self, points):
            msg = RosPath()
            msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
            points = np.asarray(points)[::2] if len(points) > 4 else np.asarray(points)
            for i, (x, y) in enumerate(points):
                a, b = points[max(0, i - 1)], points[min(len(points) - 1, i + 1)]
                msg.poses.append(self.pose_message(x, y, math.atan2(b[1] - a[1], b[0] - a[0])))
            return msg

        def grid_message(self, values):
            msg = OccupancyGrid()
            msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
            msg.info.width, msg.info.height, msg.info.resolution = model.width, model.height, float(model.resolution)
            msg.info.origin.position.x, msg.info.origin.position.y = map(float, model.origin[:2])
            msg.info.origin.orientation.w = 1.
            msg.data = array.array('b', np.asarray(values).astype(np.int8).tobytes())
            return msg

    return LocalNavNode()


def open_record():
    """走行の生データ（点群・姿勢・指令）の記録先。実機でうまくいかなかった走行を後から再生して調べる。"""
    if os.environ.get('GO2_NAV_RECORD', '1') == '0':
        return None
    folder = Path(os.environ.get('GO2_NAV_LOG_DIR') or ROOT / 'logs')     # シミュレーションの記録は別の場所に置く
    folder.mkdir(parents=True, exist_ok=True)
    return (folder / f'nav_record_{time.strftime("%Y%m%d_%H%M%S")}_{os.getpid()}.pkl').open('wb', buffering=1 << 20)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--cloud-topic', default=RESTAMPED_CLOUD)
    parser.add_argument('--odom-topic', default=RESTAMPED_ODOM)
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    args, ros_args = parser.parse_known_args()
    import cv2
    cv2.setNumThreads(1)
    import rclpy
    from geometry_msgs.msg import Twist
    rclpy.init(args=ros_args)
    node = make_node(DestinationRegistry(args.config), args.cloud_topic, args.odom_topic, args.cmd_topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        if node.recorder:
            node.recorder.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
