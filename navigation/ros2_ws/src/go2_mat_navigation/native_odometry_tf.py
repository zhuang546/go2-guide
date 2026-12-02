"""Go2のOdometryから、元の時刻と姿勢でodom→base_linkを配信する。"""

import argparse
import math


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--odom-topic', required=True)
    args = parser.parse_args()
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import TransformBroadcaster

    rclpy.init()
    node = rclpy.create_node('go2_native_odometry_tf')
    broadcaster = TransformBroadcaster(node)

    def receive(msg):
        if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_link'):
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        if abs(q.x**2 + q.y**2 + q.z**2 + q.w**2 - 1.) > .05:
            return
        tf = TransformStamped()
        tf.header, tf.child_frame_id = msg.header, msg.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p.x, p.y, p.z
        tf.transform.rotation = q
        broadcaster.sendTransform(tf)

    node.create_subscription(Odometry, args.odom_topic, receive, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
