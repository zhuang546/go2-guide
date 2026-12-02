#!/usr/bin/env python3
"""Nav2 Twist -> Go2 Sport Request, bounded and gated by fresh data/goal heartbeat."""
import argparse
import json
import math
import signal
import time

from motion_guard import allowed_velocity
from sport_lease import SportLease


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--sport-lease', action='store_true')
    parser.add_argument('--state-topic', default='/sportmodestate')
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    args, ros_args = parser.parse_known_args()
    if args.sport_lease and not args.live:
        parser.error('--sport-leaseには--liveが必要です')
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from unitree_go.msg import SportModeState
    from unitree_api.msg import Request, Response
    from std_msgs.msg import Bool, String

    class Bridge(Node):
        def __init__(self):
            super().__init__('go2_nav_velocity_bridge')
            self.command = (0.,) * 6
            self.cmd_time = self.state_time = self.scan_time = self.active_time = -math.inf
            self.active = self.moving = False
            self.pub = self.create_publisher(Request, '/api/sport/request', 10) if args.live else None
            self.lease = SportLease(self, Request, Response) if args.sport_lease else None
            self.status_pub = self.create_publisher(String, '/go2_nav/bridge_status', 10)
            self.create_subscription(Twist, args.cmd_topic, self.on_cmd, 1)
            self.create_subscription(SportModeState, args.state_topic, self.on_state, qos_profile_sensor_data)
            self.create_subscription(LaserScan, args.scan_topic, self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Bool, '/go2_nav/active', self.on_active, 1)
            self.create_timer(.05, self.tick)
            self.create_timer(.25, self.report)
            self.get_logger().info('LIVE: bounded Move bridge' if args.live else 'DRY RUN: no Sport Request publisher')

        def on_cmd(self, msg):
            self.command = (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z)
            self.cmd_time = time.monotonic()

        def on_state(self, msg):
            values = list(msg.position) + list(msg.imu_state.rpy)
            self.state_time = time.monotonic() if all(math.isfinite(v) for v in values) else -math.inf

        def on_scan(self, msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            age = self.get_clock().now().nanoseconds / 1e9 - stamp
            usable = (bool(msg.ranges) and -.5 <= age <= .75 and 0 <= msg.range_min < msg.range_max
                      and any((math.isfinite(v) and msg.range_min <= v <= msg.range_max) or v == math.inf for v in msg.ranges))
            self.scan_time = time.monotonic() if usable else -math.inf

        def on_active(self, msg):
            self.active, self.active_time = bool(msg.data), time.monotonic()
            if not self.active:
                self.cmd_time = -math.inf
                self.stop()

        def send(self, api, parameter=None):
            if self.pub is None:
                return
            msg = Request()
            msg.header.identity.api_id = api
            if self.lease is not None:
                if not self.lease.lease_id or time.monotonic() >= self.lease.expires:
                    return
                if api != 1003 and not self.lease.valid():
                    return
                msg.header.identity.id = time.monotonic_ns()
                msg.header.lease.id = self.lease.lease_id
                msg.header.policy.noreply = True
            if parameter is not None:
                msg.parameter = json.dumps(parameter, allow_nan=False)
            self.pub.publish(msg)

        def stop(self, force=False):
            if self.moving or force:
                self.send(1003)
            self.moving = False

        def readiness(self, check_lease=True):
            now = time.monotonic()
            if not 0 <= now - self.state_time <= .5:
                return 'GO2の状態情報が未受信または古いです: ' + args.state_topic
            if not 0 <= now - self.scan_time <= .5:
                return 'LiDARスキャンが未受信または古いです: ' + args.scan_topic
            if self.count_publishers(args.cmd_topic) != 1:
                return 'Nav2の速度指令送信元が1つではありません: ' + args.cmd_topic
            if self.count_publishers('/go2_nav/active') != 1:
                return '目的地プログラムが重複起動または未起動です'
            if self.pub is not None and self.pub.get_subscription_count() == 0:
                return 'GO2のSport指令受信先が見つかりません'
            if self.lease is not None:
                if check_lease and not self.lease.valid():
                    return self.lease.failure or 'Sportリースの取得を待っています'
            elif self.pub is not None and self.count_publishers('/api/sport/request') != 1:
                return '他のプログラムもGO2に動作指令を送信しています'
            return None

        def report(self):
            reason = self.readiness()
            self.status_pub.publish(String(data=json.dumps(dict(mode='live' if args.live else 'dry_run',
                ready=reason is None, reason=reason, moving=self.moving), ensure_ascii=False)))

        def tick(self):
            if self.lease is not None and self.readiness(check_lease=False) is None:
                self.lease.tick()
            cmd = allowed_velocity(time.monotonic(), self.command, self.cmd_time, self.state_time, self.scan_time, self.active_time, self.active)
            # Multiple cmd_vel sources require operator correction, not arbitration here.
            if self.readiness() is not None:
                cmd = None
            if cmd is None or (abs(cmd[0]) < 1e-5 and abs(cmd[1]) < 1e-5):
                self.stop()
            else:
                self.send(1008, {'x': cmd[0], 'y': 0.0, 'z': cmd[1]})
                self.moving = True

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Bridge()
    def stop(signum, frame):
        raise KeyboardInterrupt
    for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.stop(force=True)
            rclpy.spin_once(node, timeout_sec=.02)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
