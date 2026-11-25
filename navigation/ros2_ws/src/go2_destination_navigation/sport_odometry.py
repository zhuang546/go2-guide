#!/usr/bin/env python3
"""Optional SportModeState -> /odom and odom->base_link. Do not duplicate existing TF."""
import argparse
import math


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state-topic', default='/sportmodestate')
    parser.add_argument('--velocity-frame', choices=('world', 'body'), required=True,
                        help='機体仕様で確認したvelocityの座標系を指定する')
    args, ros_args = parser.parse_known_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from unitree_go.msg import SportModeState
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    class SportOdom(Node):
        def __init__(self):
            super().__init__('go2_sport_odometry')
            self.pub = self.create_publisher(Odometry, '/odom', 10)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(SportModeState, args.state_topic, self.on_state, qos_profile_sensor_data)

        def on_state(self, msg):
            x, y, z = msg.position
            yaw = msg.imu_state.rpy[2]
            vx, vy, vz = msg.velocity
            if not all(math.isfinite(v) for v in (x, y, yaw, vx, vy, msg.yaw_speed)):
                return
            result = Odometry()
            result.header.stamp = self.get_clock().now().to_msg()
            result.header.frame_id, result.child_frame_id = 'odom', 'base_link'
            result.pose.pose.position.x, result.pose.pose.position.y = float(x), float(y)
            result.pose.pose.orientation.z, result.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            # nav_msgs/Odometry expects velocity in the child/body frame.
            result.twist.twist.linear.x = math.cos(yaw) * vx + math.sin(yaw) * vy if args.velocity_frame == 'world' else float(vx)
            result.twist.twist.linear.y = -math.sin(yaw) * vx + math.cos(yaw) * vy if args.velocity_frame == 'world' else float(vy)
            result.twist.twist.angular.z = float(msg.yaw_speed)
            for i, value in enumerate((.05, .05, 1e6, 1e6, 1e6, .1)):
                result.pose.covariance[i * 7] = value
                result.twist.covariance[i * 7] = value
            self.pub.publish(result)
            tf = TransformStamped()
            tf.header, tf.child_frame_id = result.header, result.child_frame_id
            tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
            tf.transform.rotation = result.pose.pose.orientation
            self.tf.sendTransform(tf)
    rclpy.init(args=ros_args)
    node = SportOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
