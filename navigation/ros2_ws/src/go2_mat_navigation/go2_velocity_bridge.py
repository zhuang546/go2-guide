#!/usr/bin/env python3
"""Nav2 Twist -> Go2 Sport Request, gated by fresh data/goal heartbeat (no speed cap; slow commands are raised)."""
import argparse
import collections
import json
import math
import signal
import time

from motion_guard import allowed_velocity, measured_motion, nearest_returns, scaled_velocity, walk_floor
from sport_lease import SportLease


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--sport-lease', action='store_true')
    parser.add_argument('--state-topic', default='/sportmodestate')
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    parser.add_argument('--hold-topic', default='', help='trueの間は停止（人の通過待ち）。未受信・途絶時も停止')
    parser.add_argument('--speed-scale-topic', default='', help='前進速度の倍率（人以外の障害物の手前で減速）')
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
    from std_msgs.msg import Bool, Float32, String
    GUARD_TIMEOUT, STALE_SCALE = 1.0, .5

    class Bridge(Node):
        def __init__(self):
            super().__init__('go2_nav_velocity_bridge')
            self.command = (0.,) * 6
            self.last_trace = -math.inf
            self.robot_state = None
            self.last_scan = None   # 診断用：直近のLaserScan（近い点をログに出す）
            self.poses = collections.deque(maxlen=40)   # 診断用：直近約2秒の(時刻, x, y, yaw)
            self.cmd_time = self.state_time = self.scan_time = self.active_time = -math.inf
            self.active = self.moving = False
            self.pub = self.create_publisher(Request, '/api/sport/request', 10) if args.live else None
            self.lease = SportLease(self, Request, Response) if args.sport_lease else None
            self.lease_failed_at = None
            self.lease_logged = 0
            self.last_reason = None
            self.status_pub = self.create_publisher(String, '/go2_nav/bridge_status', 10)
            self.create_subscription(Twist, args.cmd_topic, self.on_cmd, 1)
            self.create_subscription(SportModeState, args.state_topic, self.on_state, qos_profile_sensor_data)
            self.create_subscription(LaserScan, args.scan_topic, self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Bool, '/go2_nav/active', self.on_active, 1)
            # 障害物担当のobstacle_arbiterが5Hzで配信する。人の通過待ち中はNav2のgoalを残したまま止める。
            self.hold, self.hold_time = True, -math.inf
            self.speed_scale, self.scale_time = 1., -math.inf
            if args.hold_topic:
                self.create_subscription(Bool, args.hold_topic, self.on_hold, 1)
            if args.speed_scale_topic:
                self.create_subscription(Float32, args.speed_scale_topic, self.on_speed_scale, 1)
            self.create_timer(.05, self.tick)
            self.create_timer(.25, self.report)
            self.get_logger().info('LIVE: bounded Move bridge' if args.live else 'DRY RUN: no Sport Request publisher')

        def on_cmd(self, msg):
            self.command = (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z)
            self.cmd_time = time.monotonic()

        def on_state(self, msg):
            values = list(msg.position) + list(msg.imu_state.rpy)
            self.state_time = time.monotonic() if all(math.isfinite(v) for v in values) else -math.inf
            # 診断用：GO2の位置・向きの変化から実際の移動・旋回の速さを求める（指令どおり動いたかの確認）。
            # velocity欄は座標系の解釈を誤りやすい（2026-12-09の前進=-0.22は誤り）ので使わない。
            # 状態は高頻度で届くので、0.05秒ごとに間引いて直近約2秒分を保つ。
            if self.state_time > -math.inf and (not self.poses or self.state_time - self.poses[-1][0] >= .05):
                self.poses.append((self.state_time, msg.position[0], msg.position[1], msg.imu_state.rpy[2]))
            self.robot_state = (msg.mode, msg.gait_type)

        def on_scan(self, msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            age = self.get_clock().now().nanoseconds / 1e9 - stamp
            usable = (bool(msg.ranges) and -.5 <= age <= .75 and 0 <= msg.range_min < msg.range_max
                      and any((math.isfinite(v) and msg.range_min <= v <= msg.range_max) or v == math.inf for v in msg.ranges))
            self.scan_time = time.monotonic() if usable else -math.inf
            self.last_scan = msg if usable else None

        def on_hold(self, msg):
            self.hold, self.hold_time = bool(msg.data), time.monotonic()
            if self.hold:
                self.stop()

        def on_speed_scale(self, msg):
            self.speed_scale, self.scale_time = float(msg.data), time.monotonic()

        def holding(self):
            if not args.hold_topic:
                return False
            return self.hold or not 0 <= time.monotonic() - self.hold_time <= GUARD_TIMEOUT

        def current_scale(self):
            if not args.speed_scale_topic:
                return 1.
            # 途絶したら減速側に倒す（停止判定はholdが別に行う）。
            if not 0 <= time.monotonic() - self.scale_time <= GUARD_TIMEOUT:
                return STALE_SCALE
            return self.speed_scale

        def on_active(self, msg):
            was_active = self.active
            self.active, self.active_time = bool(msg.data), time.monotonic()
            if self.active and not was_active:
                # 出発前（静止中）に近くに点があれば、機体自身・ケーブル・床の点の疑いがある。
                self.get_logger().info('走行開始' + (self.near_points() or ' | スキャンなし'))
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
            if args.hold_topic and not 0 <= now - self.hold_time <= GUARD_TIMEOUT:
                return '人の検出による停止判定が未受信または古いです: ' + args.hold_topic
            return None

        def report(self):
            reason = self.readiness()
            self.status_pub.publish(String(data=json.dumps(dict(mode='live' if args.live else 'dry_run',
                ready=reason is None, reason=reason, moving=self.moving,
                hold=self.holding() if args.hold_topic else None,
                speed_scale=self.current_scale()), ensure_ascii=False)))

        def trace(self, allowed, cmd, reason):
            """走行中（goal実行中）は1秒ごとに、Nav2の指令・Go2へ送った速度・止めた理由をログに残す。"""
            now = time.monotonic()
            if not self.active or now - self.last_trace < 1.:
                return
            self.last_trace = now
            if reason is not None:
                why = reason
            elif allowed is None:
                why = '指令が古い・未対応の成分あり（cmd_vel/状態/スキャン/active）'
            elif cmd is None:
                why = 'hold（停止判定）'
            else:
                why = ''
            sent = f'x={cmd[0]:.3f} z={cmd[1]:.3f}' if cmd is not None else '停止'
            if self.robot_state is not None:
                mode, gait = self.robot_state
                older = next((pose for pose in self.poses if self.poses[-1][0] - pose[0] <= 1.), None)
                motion = measured_motion(older, self.poses[-1]) if older is not None else None
                moved = (f'実測 移動={motion[0]:.3f}m/s 旋回={motion[1]:+.3f}rad/s' if motion is not None
                         else '実測 なし')
                actual = f' | {moved} mode(生値)={mode} gait(生値)={gait} 状態の経過={now - self.state_time:.2f}s'
                # 位置・向きはGO2のオドメトリ座標（地図の座標ではない）。走った軌跡の形を後から追うために残す。
                pose = self.poses[-1] if self.poses else None
                if pose is not None:
                    actual += f' | 位置=({pose[1]:.2f},{pose[2]:.2f}) 向き={math.degrees(pose[3]):+.0f}度'
            else:
                actual = ' | GO2報告なし'
            # Nav2のcostmapに入るスキャンで最も近い点。機体自身・ケーブル・床の点が入っていないかを確かめる。
            actual += self.near_points()
            self.get_logger().info(f'nav2 x={self.command[0]:.3f} z={self.command[5]:.3f} → GO2 {sent}'
                                   f' scale={self.current_scale():.2f}{actual} {why}'.rstrip())

        def near_points(self):
            """スキャンで最も近い点（全周・正面）をログ用の文字列にする。スキャンがなければ空文字。"""
            scan = self.last_scan
            if scan is None:
                return ''
            texts = ['なし' if hit is None else f'{hit[0]:.2f}m({hit[1]:+.0f}度)'
                     for hit in nearest_returns(scan.ranges, scan.angle_min, scan.angle_increment,
                                                scan.range_min, scan.range_max)]
            return f' | 近い点 全周={texts[0]} 正面={texts[1]}'

        def keep_lease(self):
            """リースを更新する。待機中（goalなし）に失効したら取り直す。走行中の失効は止めたままにする。"""
            inputs = self.readiness(check_lease=False)
            if inputs != self.last_reason:
                # 入力が途切れる間はリースを更新できず、長引くと失効する。原因を追えるよう変化を記録する。
                self.get_logger().info('入力: ' + (inputs or '正常' + self.near_points()))
                self.last_reason = inputs
            now = time.monotonic()
            if self.lease.failure is None:
                self.lease_failed_at = None
            elif self.lease_failed_at is None:
                self.lease_failed_at = now
                self.get_logger().warning(f'{self.lease.failure}（goal実行中={self.active}）')
            elif not self.active and not self.moving and now - self.lease_failed_at >= 1.:
                self.get_logger().info('待機中のため、Sportリースを取り直します。')
                self.lease.restart()
                self.lease_failed_at = None
            if inputs is None:
                self.lease.tick()
            if self.lease.lease_id != self.lease_logged:
                self.lease_logged = self.lease.lease_id
                if self.lease.lease_id:
                    self.get_logger().info(f'Sportリースを取得しました（期限 {self.lease.term:.2f} s）。')
                    # 走行中に失効すると停止指令を送れないまま「停止済み」になる。取り直したら必ず一度止める。
                    self.stop(force=True)

        def tick(self):
            if self.lease is not None:
                self.keep_lease()
            allowed = allowed_velocity(time.monotonic(), self.command, self.cmd_time, self.state_time, self.scan_time,
                                       self.active_time, self.active)
            cmd = walk_floor(scaled_velocity(allowed, self.holding(), self.current_scale()))
            # Multiple cmd_vel sources require operator correction, not arbitration here.
            reason = self.readiness()
            if reason is not None:
                cmd = None
            self.trace(allowed, cmd, reason)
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
