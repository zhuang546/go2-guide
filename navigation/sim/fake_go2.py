#!/usr/bin/env python3
"""実機のGo2の代わりに、教室モデルの点群・オドメトリ・状態を配信し、Sport指令で動くROSノード（オフライン確認用）。

実機と同じTopicを使うので、必ずrun_ros_sim.sh（ROS_LOCALHOST_ONLY=1・専用のROS_DOMAIN_ID）か
run_live_sim.sh（隔離したネットワーク）から起動する。
終了時にSUMMARYの1行（到着位置・最小の隙間・旋回量など）を出す。
"""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from world import ODOM_Z, Go2Motion, RollingScanner, body_gap, classroom, rpy_quat  # noqa: E402

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image, PointCloud2, PointField  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from unitree_api.msg import Request, Response  # noqa: E402
from unitree_go.msg import SportModeState  # noqa: E402

DTYPE = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring', 'time'], 'formats': ['<f4', '<f4', '<f4', '<f4', '<u2', '<f4'],
                  'offsets': [0, 4, 8, 16, 20, 24], 'itemsize': 32})


class FakeGo2(Node):
    def __init__(self, args):
        super().__init__('fake_go2')
        self.args = args
        self.world, start, goal = classroom(args.kind, args.seed, crossing=args.crossing)
        self.goal = tuple(args.goal) if args.goal else goal
        self.start = tuple(args.start[:2]) + (math.radians(args.start[2]),) if args.start else start
        for x, y, on, off in args.person:
            self.world.standing(x, y, on, off)
        rng = np.random.default_rng(args.seed)
        self.robot = Go2Motion(*self.start, rng=rng)
        self.scanner = RollingScanner(rng=rng)
        self.poses = []      # 直近の(時刻, x, y, yaw, roll, pitch)
        self.skew = args.clock_skew
        self.t0 = self.last = time.monotonic()
        self.cloud_pub = self.create_publisher(PointCloud2, '/utlidar/cloud', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, '/utlidar/robot_odom', qos_profile_sensor_data)
        self.state_pub = self.create_publisher(SportModeState, '/sportmodestate', qos_profile_sensor_data)
        self.lease_pub = self.create_publisher(Response, '/api/sport_lease/response', 10)
        self.detect_pub = self.create_publisher(String, '/navigation/detections', 10)
        self.create_subscription(Request, '/api/sport/request', self.on_request, 10)
        self.create_subscription(Request, '/api/sport_lease/request', self.on_lease, 10)
        self.create_timer(1 / 100., self.physics)
        self.create_timer(1 / self.scanner.rate, self.cloud)
        if args.image:
            self.image = self.load_image(args.image)
            self.image_pub = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
            self.create_timer(1 / 10., self.camera)
        else:
            self.create_timer(1 / 5., self.detections)
        self.create_timer(1., self.trace)
        self.moving_since = None
        self.min_gap, self.contact = math.inf, 0.
        self.stopped_time = 0.
        self.lease_id = 4242

    def now(self):
        return time.monotonic() - self.t0

    def stamp(self, shift=0.):
        n = self.get_clock().now().nanoseconds + int((self.skew + shift) * 1e9)
        from builtin_interfaces.msg import Time
        return Time(sec=n // 10**9, nanosec=n % 10**9)

    def on_request(self, msg):
        api = msg.header.identity.api_id
        if api == 1008:
            p = json.loads(msg.parameter)
            self.robot.move(float(p.get('x', 0)), float(p.get('y', 0)), float(p.get('z', 0)))
            if self.moving_since is None and any(abs(float(p.get(k, 0))) > .01 for k in 'xyz'):
                self.moving_since = self.now()
        elif api == 1003:
            self.robot.move(0., 0., 0.)

    def frozen(self):
        """--freeze：走り始めてT秒後から、DUR秒の間すべての配信が途切れる（LANやPCの負荷による中断の再現）。"""
        t = None if self.moving_since is None else self.now() - self.moving_since
        return t is not None and any(a <= t < a + d for a, d in self.args.freeze)

    def on_lease(self, msg):
        if self.frozen():
            return
        out = Response()
        out.header.identity = msg.header.identity
        out.header.status.code = 0
        if msg.header.identity.api_id == 101:
            out.data = json.dumps({'id': 4242, 'term': 1000000})
        self.lease_pub.publish(out)

    def physics(self):
        now = time.monotonic()
        dt, self.last = min(.1, now - self.last), now
        self.robot.step(dt)
        r, stamp = self.robot, self.stamp()
        self.poses = [p for p in self.poses if now - p[0] < .2] + [(now, r.x, r.y, r.yaw, r.roll, r.pitch)]
        q = rpy_quat(r.roll, r.pitch, r.oyaw)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = r.ox, r.oy, ODOM_Z
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = r.vx, r.w
        frozen = self.frozen()
        if not frozen:
            self.odom_pub.publish(odom)
        state = SportModeState()
        state.position = [float(r.ox), float(r.oy), ODOM_Z]
        state.imu_state.rpy = [float(r.roll), float(r.pitch), float(math.atan2(math.sin(r.oyaw), math.cos(r.oyaw)))]
        if not frozen:
            self.state_pub.publish(state)
        if self.moving_since is not None:
            gap = body_gap(self.world, self.now(), r.x, r.y, r.yaw)
            self.min_gap = min(self.min_gap, gap)
            self.contact += dt if gap <= 0 else 0.
            self.stopped_time += dt if abs(r.vx) + abs(r.vy) < .05 else 0.

    def cloud(self):
        if self.frozen():
            return
        if not self.poses:
            return
        # 実機と同じ：時刻印は走査の開始、点ごとのtimeはそこからの秒数、届くのは走査が終わった後。
        span, now = 1 / self.scanner.rate, time.monotonic()
        poses = [min(self.poses, key=lambda p: abs(p[0] - (now - span * (1 - (i + .5) / 4))))[1:] for i in range(4)]
        points, times = self.scanner.rolling(self.world, self.now(), poses)
        data = np.zeros(len(points), DTYPE)
        data['x'], data['y'], data['z'] = points.T
        data['time'] = times
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = self.stamp(-span), 'utlidar_lidar'
        msg.height, msg.width, msg.point_step, msg.row_step = 1, len(points), 32, 32 * len(points)
        msg.is_dense, msg.is_bigendian = True, False
        msg.fields = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in
                      (('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 16, 7), ('ring', 20, 4), ('time', 24, 7))]
        msg.data = data.tobytes()
        self.cloud_pub.publish(msg)

    @staticmethod
    def load_image(path):
        import cv2
        image = cv2.imread(path)
        if image is None:
            sys.exit(f'画像を読めません: {path}')
        image = cv2.resize(image, (640, 360))
        return Image(height=360, width=640, encoding='bgr8', step=640 * 3, data=image.tobytes())

    def camera(self):
        """--image：同じ画像を10回/秒で配信し、本物のYOLOを動かす（PCの負荷を実機と同じにして確かめる）。"""
        if self.frozen():
            return
        self.image.header.stamp, self.image.header.frame_id = self.stamp(), 'go2_camera_optical_frame'
        self.image_pub.publish(self.image)

    def detections(self):
        """カメラ（水平約100度）に入る人を、object_detectorと同じJSONで出す。"""
        if self.args.no_detections:
            return
        r, objects = self.robot, []
        cyl, _ = self.world.primitives(self.now())
        for x, y, radius, z0, z1 in cyl:
            if radius < .16:
                continue
            dx, dy = x - r.x, y - r.y
            ahead, left = math.cos(r.yaw) * dx + math.sin(r.yaw) * dy, -math.sin(r.yaw) * dx + math.cos(r.yaw) * dy
            if ahead < .4 or ahead > 5 or abs(left) > ahead:
                continue
            u, half = 320 - 300 * left / ahead, 300 * .25 / ahead
            distance = math.hypot(ahead, left) - radius
            objects.append(dict(label='person', confidence=.9, bbox=[u - half, 60., u + half, 340.], distance_valid=True,
                                distance_m=round(distance, 2), bearing_deg=round(math.degrees(math.atan2(left, ahead)), 1)))
        self.detect_pub.publish(String(data=json.dumps(dict(stamp_sec=time.time(), frame_id='go2_camera_optical_frame', width=640, height=360,
                                                            distance_available=True, objects=objects))))

    def trace(self):
        r = self.robot
        if self.moving_since is not None:
            print(f'[{self.now():6.1f}] pos=({r.x:.2f},{r.y:.2f}) yaw={math.degrees(r.yaw) % 360:5.0f} v={r.vx:+.2f},{r.vy:+.2f} w={r.w:+.2f} '
                  f'turned={math.degrees(r.turned):5.0f} gap={self.min_gap:.2f}', flush=True)

    def summary(self):
        r = self.robot
        return dict(kind=self.args.kind, seed=self.args.seed, to_goal=round(math.hypot(r.x - self.goal[0], r.y - self.goal[1]), 2),
                    travelled=round(r.travelled, 1), turned_deg=round(math.degrees(r.turned)), min_gap=round(self.min_gap, 2),
                    contact_s=round(self.contact, 1), stopped_s=round(self.stopped_time, 1),
                    seconds=round(self.now() - (self.moving_since or self.now()), 1))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--kind', default='aisle')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--crossing', action='store_true')
    p.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    p.add_argument('--goal', nargs=2, type=float)
    p.add_argument('--person', nargs=4, type=float, action='append', default=[], metavar=('X', 'Y', 'ON', 'OFF'))
    p.add_argument('--clock-skew', type=float, default=.3)
    p.add_argument('--freeze', nargs=2, type=float, action='append', default=[], metavar=('T', 'DUR'),
                   help='走り始めてT秒後からDUR秒、配信を途切れさせる')
    p.add_argument('--no-detections', action='store_true')
    p.add_argument('--image', help='この画像をカメラの映像として配信し、本物のYOLOを動かす（人の検出の模擬はしない）')
    p.add_argument('--print-scene', action='store_true', help='出発点と目的地を表示するだけ')
    args = p.parse_args()
    if args.print_scene:
        _, start, goal = classroom(args.kind, args.seed)
        start = args.start or (start[0], start[1], math.degrees(start[2]))
        goal = args.goal or goal
        print(f'{start[0]:.3f} {start[1]:.3f} {start[2]:.1f} {goal[0]:.3f} {goal[1]:.3f}')
        return
    isolated = 'go2nic' in [name for _, name in socket.if_nameindex()]      # run_live_sim.shが作る隔離したネットワークの中
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' and not isolated:
        sys.exit('中止: 実機のTopicと混ざらないよう、run_ros_sim.shかrun_live_sim.shから起動してください')
    rclpy.init()
    node = FakeGo2(args)
    import signal
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print('SUMMARY ' + json.dumps(node.summary()), flush=True)


if __name__ == '__main__':
    main()
