#!/usr/bin/env python3
"""GO2の点群・オドメトリの時刻を、PCの時計へ直して配信し直す。

GO2のメッセージはGO2本体の時計で時刻が付いている。PCと時計がずれていると、
Nav2のTF・LaserScanの鮮度確認・カメラ画像との対応付けが合わず、走行が始まらない・止まる
（以前は sudo date でPCの時計をGO2に合わせていた）。

新しい時刻 = GO2の時刻 + オフセット。オフセットは直近の「PCの受信時刻 − GO2の時刻」の最小値
（時計の差 + 最小の伝送遅延）。点群とオドメトリは同じオフセットを使うので両者の前後関係は保たれ、
受信時刻より未来の時刻にはならない。
"""
import argparse
import collections
import math

RESTAMPED_CLOUD = '/go2_nav/cloud'
RESTAMPED_ODOM = '/go2_nav/odom'


class ClockOffset:
    """GO2の時刻をPCの時計へ直すオフセット[s]を、直近window_s秒の最小値で推定する。"""

    def __init__(self, window_s=5.0, jump_s=1.0, confirm=20):
        self.window_s, self.jump_s, self.confirm, self.late = window_s, jump_s, confirm, 0
        self.samples = collections.deque()   # (受信時刻, 受信時刻 − 送信元の時刻)

    def update(self, source_stamp, receive_time):
        """1件の受信からオフセットを更新して返す。時刻が非数ならNone。"""
        if not (math.isfinite(source_stamp) and math.isfinite(receive_time)):
            return None
        delta = receive_time - source_stamp
        current = self.offset()
        # 差が1秒以上増えた状態がconfirm件続いたら、時計が進んだとみなして測り直す。減る方向の飛びは最小値にすぐ反映される。
        # 1件だけなら、PCが一瞬止まって遅れて届いただけ。時計の飛びと誤ると、古い位置に今の時刻が付いて地図上の位置がずれる。
        if current is not None and delta - current > self.jump_s:
            self.late += 1
            if self.late < self.confirm:
                return current
            self.samples.clear()
        self.late = 0
        self.samples.append((receive_time, delta))
        while self.samples and receive_time - self.samples[0][0] > self.window_s:
            self.samples.popleft()
        return self.offset()

    def offset(self):
        return min(delta for _, delta in self.samples) if self.samples else None


def make_node(cloud_topic, odom_topic, out_cloud=RESTAMPED_CLOUD, out_odom=RESTAMPED_ODOM):
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2

    class Restamp(Node):
        def __init__(self):
            super().__init__('go2_restamp')
            self.clock_offset = ClockOffset()
            self.logged = None
            # Nav2のcontroller_serverはodomをreliableで購読する（best effortの配信は届かない）。
            # reliableの配信はbest effortの購読者にも届くので、odomはreliable、点群は従来どおりsensor data。
            outputs = ((PointCloud2, cloud_topic, out_cloud, qos_profile_sensor_data),
                       (Odometry, odom_topic, out_odom, QoSProfile(depth=10)))
            for message_type, source, target, qos in outputs:
                publisher = self.create_publisher(message_type, target, qos)
                self.create_subscription(message_type, source,
                                         lambda msg, pub=publisher: self.relay(msg, pub), qos_profile_sensor_data)
            self.create_timer(10.0, self.report)

        def relay(self, msg, publisher):
            stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
            offset = self.clock_offset.update(stamp, self.get_clock().now().nanoseconds / 1e9)
            if offset is None:
                return
            msg.header.stamp = Time(nanoseconds=round((stamp + offset) * 1e9)).to_msg()
            publisher.publish(msg)

        def report(self):
            offset = self.clock_offset.offset()
            if offset is not None and (self.logged is None or abs(offset - self.logged) > .05):
                self.logged = offset
                self.get_logger().info(f'GO2の時刻をPCの時計へ補正しています（差 {offset:+.3f} 秒、伝送遅延を含む）')

    return Restamp()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cloud-topic', required=True)
    parser.add_argument('--odom-topic', required=True)
    args, ros_args = parser.parse_known_args()
    import rclpy
    rclpy.init(args=ros_args)
    node = make_node(args.cloud_topic, args.odom_topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
