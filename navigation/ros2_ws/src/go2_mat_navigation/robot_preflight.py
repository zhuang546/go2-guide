"""Read-only checks before starting a new mat navigation session."""
import math
import time


def scan_problem(msg, now, buffer):
    """このScanとその時刻のTFで走行を始められない理由。使えればNone。"""
    from rclpy.time import Time
    from tf2_ros import TransformException
    age = now - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
    if not -.1 <= age <= .7 or not msg.header.frame_id:
        return (f'LaserScanの時刻・座標系が不正です（時刻印の遅れ {age:+.2f}秒、frame "{msg.header.frame_id}"）。'
                'GO2の時刻はgo2_restamp.pyがPCの時計へ直します。/scanの配信元が/go2_nav/cloud由来か、'
                'PCの時計が走行中に変わっていないか確認してください')
    if not 0 <= msg.range_min < msg.range_max or not any(
            (math.isfinite(v) and msg.range_min <= v <= msg.range_max) or v == math.inf for v in msg.ranges):
        return 'LaserScanに使用可能な距離データがありません'
    try:
        tf = buffer.lookup_transform('odom', 'base_link', Time.from_msg(msg.header.stamp))
        buffer.lookup_transform('base_link', msg.header.frame_id, Time.from_msg(msg.header.stamp))
    except TransformException as exc:
        return f'LaserScanとodom→base_link、base_link→LiDARのTFが必要です（{exc}）'
    values = [tf.transform.translation.x, tf.transform.translation.y, tf.transform.rotation.z, tf.transform.rotation.w]
    return None if all(math.isfinite(v) for v in values) else 'オドメトリに不正な値があります'


def check_navigation_start(scan_topic='/scan', timeout=30., before_inputs_lidar_frame=None):
    import collections
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = Node('go2_mat_preflight')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    # TFは100 Hz以上で届く。PCが忙しいとScanの時刻のTFがまだ届いていないことがあるので、直近の数件のどれかで確かめる。
    scans = collections.deque(maxlen=8)
    def receive(msg):
        scans.append((msg, time.monotonic()))
    subscription = node.create_subscription(LaserScan, scan_topic, receive, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    start = time.monotonic()
    reason = 'LaserScanとodom→base_link、base_link→LiDARのTFが必要です'
    try:
        while time.monotonic() - start < timeout:
            # 届いている分をまとめて処理する。1周に1件ずつだと、YOLOの読み込み中などPCが忙しいときにTFが遅れ続ける。
            until = time.monotonic() + .1
            while time.monotonic() < until:
                executor.spin_once(timeout_sec=max(0., until - time.monotonic()))
            names = {name for name, _ in node.get_node_names_and_namespaces()}
            if names.intersection({'amcl', 'slam_toolbox', 'controller_server', 'go2_initial_pose_anchor'}) or node.count_publishers('/map'):
                raise RuntimeError('既存のNav2・SLAM・地図配信・初期位置プログラムを終了してください')
            if buffer.can_transform('map', 'odom', Time()):
                raise RuntimeError('既存のmap→odomがあります。自己位置推定を重複させないでください')
            if before_inputs_lidar_frame is not None:
                if (node.count_publishers(scan_topic) or buffer.can_transform('odom', 'base_link', Time())
                        or buffer.can_transform('base_link', before_inputs_lidar_frame, Time())):
                    raise RuntimeError('既存のScanまたはセンサーのTFがあります。再利用する場合は--use-existing-inputsを指定してください')
                if time.monotonic() - start >= 1.:
                    return
                continue
            if time.monotonic() - start < 1.:
                continue
            problem = reason
            for msg, received in reversed(scans):
                if time.monotonic() - received > .7:
                    break
                problem = scan_problem(msg, node.get_clock().now().nanoseconds / 1e9, buffer)
                if problem is None:
                    return
            reason = problem
        raise RuntimeError(reason)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
