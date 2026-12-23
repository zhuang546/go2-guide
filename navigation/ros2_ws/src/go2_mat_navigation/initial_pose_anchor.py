"""Anchor a measured odom pose to the user-specified physical starting pose."""
import argparse
import math
import signal
import time


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def anchor_transform(initial, odom):
    if len(initial) != 3 or len(odom) != 3 or not all(math.isfinite(v) for v in (*initial, *odom)):
        raise ValueError('初期位置とオドメトリは有限のx,y,yawが必要です')
    angle = wrap(initial[2] - odom[2])
    c, s = math.cos(angle), math.sin(angle)
    return initial[0] - c * odom[0] + s * odom[1], initial[1] - s * odom[0] - c * odom[1], angle


def apply(offset, pose):
    c, s = math.cos(offset[2]), math.sin(offset[2])
    return offset[0] + c * pose[0] - s * pose[1], offset[1] + s * pose[0] + c * pose[1], wrap(offset[2] + pose[2])


class Anchor:
    """初期位置とオドメトリの対応。受信が途切れてもオドメトリはGO2の中で続いているので、対応は変えない。

    オドメトリの値そのものが飛んだとき（リセットなど）は、飛ぶ直前の地図上の位置から続ける。
    以前はどちらでも終了し、PCの負荷で0.75秒途切れただけで走行全体が止まっていた。
    """

    def __init__(self, initial):
        self.initial, self.offset, self.previous, self.jumps = initial, None, None, 0

    def update(self, odom, stamp):
        if not math.isfinite(stamp) or not all(math.isfinite(v) for v in odom):
            raise ValueError('オドメトリが不正です')
        if self.previous:
            previous, last_stamp = self.previous
            dt = stamp - last_stamp
            if -1. < dt <= 0:
                return None
            moving = min(max(dt, 0.), 5.)       # この間に歩いて動ける範囲を超えたら、値が飛んだとみなす
            if math.dist(odom[:2], previous[:2]) > .2 + 1. * moving or abs(wrap(odom[2] - previous[2])) > .3 + 2. * moving:
                self.offset = anchor_transform(apply(self.offset, previous), odom)
                self.jumps += 1
        if self.offset is None:
            self.offset = anchor_transform(self.initial, odom)
        self.previous = (odom, stamp)
        return self.offset


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--initial', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW_RAD'))
    args = p.parse_args()
    anchor_transform(args.initial, (0., 0., 0.))
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException

    class AnchorNode(Node):
        def __init__(self):
            super().__init__('go2_initial_pose_anchor')
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.broadcaster = TransformBroadcaster(self)
            self.anchor, self.started = Anchor(tuple(args.initial)), time.monotonic()
            self.last_warning = 0.
            self.create_timer(.05, self.tick)

        def tick(self):
            elapsed = time.monotonic() - self.started
            # Discover existing map->odom before this node publishes any transform.
            if self.anchor.offset is None:
                names = [name for name, _ in self.get_node_names_and_namespaces()]
                if 'amcl' in names or 'slam_toolbox' in names or names.count('go2_initial_pose_anchor') > 1:
                    raise RuntimeError('他の自己位置推定または初期位置プログラムが重複しています')
                if self.buffer.can_transform('map', 'odom', Time()):
                    raise RuntimeError('既存のmap→odomがあります。終了してから初期位置を設定してください')
                if elapsed < 1.:
                    return
            try:
                tf = self.buffer.lookup_transform('odom', 'base_link', Time())
            except TransformException:
                if elapsed > 15:
                    raise RuntimeError('odom→base_linkを受信できません。オドメトリを準備してください')
                return
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
            age = self.get_clock().now().nanoseconds / 1e9 - stamp
            if not -.1 <= age <= .5:
                # 一度対応付けた後は、受信が戻るまで待つ（その間は走行側が止まっている）。
                if self.anchor.offset is None and elapsed > 15:
                    raise RuntimeError('オドメトリの時刻が古いか、PCと機体の時刻が合っていません')
                return
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            jumps = self.anchor.jumps
            offset = self.anchor.update((t.x, t.y, yaw), stamp)
            if self.anchor.jumps != jumps:
                self.get_logger().warning(f'オドメトリの値が飛びました（{self.anchor.jumps}回目）。直前の位置から続けます: '
                                          f'今=({t.x:.2f}, {t.y:.2f}, {math.degrees(yaw):.0f}度)')
            if offset is None:
                return
            output = TransformStamped()
            # Use the odom timestamp. Stale odometry must never look like a fresh robot pose.
            output.header.stamp, output.header.frame_id, output.child_frame_id = tf.header.stamp, 'map', 'odom'
            output.transform.translation.x, output.transform.translation.y = offset[:2]
            output.transform.rotation.z, output.transform.rotation.w = math.sin(offset[2]/2), math.cos(offset[2]/2)
            self.broadcaster.sendTransform(output)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = AnchorNode()
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), interrupt)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
