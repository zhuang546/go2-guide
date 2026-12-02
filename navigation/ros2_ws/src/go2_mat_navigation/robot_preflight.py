"""Read-only checks before starting a new mat navigation session."""
import math
import time


def check_navigation_start(scan_topic='/scan', timeout=8.):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener, TransformException
    rclpy.init()
    node = Node('go2_mat_preflight')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    latest = [None, 0.]
    def receive(msg):
        latest[:] = [msg, time.monotonic()]
    subscription = node.create_subscription(LaserScan, scan_topic, receive, qos_profile_sensor_data)
    start = time.monotonic()
    reason = 'LaserScanとodom→base_link、base_link→LiDARのTFが必要です'
    try:
        while time.monotonic() - start < timeout:
            rclpy.spin_once(node, timeout_sec=.05)
            names = {name for name, _ in node.get_node_names_and_namespaces()}
            if names.intersection({'amcl', 'slam_toolbox', 'controller_server', 'go2_initial_pose_anchor'}) or node.count_publishers('/map'):
                raise RuntimeError('既存のNav2・SLAM・地図配信・初期位置プログラムを終了してください')
            if buffer.can_transform('map', 'odom', Time()):
                raise RuntimeError('既存のmap→odomがあります。自己位置推定を重複させないでください')
            msg, received = latest
            if msg is None or time.monotonic() - received > .5 or time.monotonic() - start < 1.:
                continue
            now = node.get_clock().now().nanoseconds / 1e9
            age = now - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
            if not -.1 <= age <= .5 or not msg.header.frame_id:
                reason = 'LaserScanの時刻・座標系が不正です。PCとGO2の時刻同期を確認してください'
                continue
            if not 0 <= msg.range_min < msg.range_max or not any((math.isfinite(v) and msg.range_min <= v <= msg.range_max) or v == math.inf for v in msg.ranges):
                reason = 'LaserScanに使用可能な距離データがありません'
                continue
            try:
                tf = buffer.lookup_transform('odom', 'base_link', Time.from_msg(msg.header.stamp))
                buffer.lookup_transform('base_link', msg.header.frame_id, Time.from_msg(msg.header.stamp))
            except TransformException:
                continue
            values = [tf.transform.translation.x, tf.transform.translation.y,
                      tf.transform.rotation.z, tf.transform.rotation.w]
            if not all(math.isfinite(v) for v in values):
                reason = 'オドメトリに不正な値があります'
                continue
            return
        raise RuntimeError(reason)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
