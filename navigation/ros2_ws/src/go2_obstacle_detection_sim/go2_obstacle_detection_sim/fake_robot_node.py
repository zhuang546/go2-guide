"""テスト専用：/cmd_velで動く物理演算なしの仮想ロボット。実機では使用しない。

- /cmd_velの速度をそのまま積分して位置を更新し、TF（map→odom→base_link）と/odomを配信する。
- 教室データの壁・机・椅子に向けて仮想LiDARの光線を飛ばし、点群（cloud）を配信する。
- RVizの「Publish Point」でクリックした位置に椅子を追加する。追加した椅子の近くを
  もう一度クリックすると削除する。
"""

from math import cos, hypot, sin
from time import monotonic

from geometry_msgs.msg import PointStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import ColorRGBA, Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from go2_obstacle_detection_sim.classroom import (
    CHAIR_SIZE, blocked, chair_box, lidar_points, load_world,
)
from go2_obstacle_detection_sim.make_test_map import default_world

STEP = 0.05                      # 位置を更新する周期[s]（20 Hz）
COMMAND_TIMEOUT = 0.5            # これより古い速度指令は0とみなす[s]
LIDAR_BEAMS = 360                # 仮想LiDARの水平方向の光線数（1度間隔）
LIDAR_HEIGHTS = (0.1, 0.3, 0.5)  # 仮想LiDARの光線の床からの高さ[m]
LIDAR_RANGE = 8.0


def make_transform(stamp, parent, child, x, y, yaw):
    """平面上の位置・向きをTransformStampedにする。"""
    message = TransformStamped()
    message.header.stamp = stamp
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x = x
    message.transform.translation.y = y
    message.transform.rotation.z = sin(yaw / 2.0)
    message.transform.rotation.w = cos(yaw / 2.0)
    return message


class FakeRobot(Node):
    def __init__(self):
        super().__init__("fake_robot")
        world = load_world(self.declare_parameter("world", default_world()).value)
        # 接触判定の半径。Nav2のrobot_radius（0.3）より小さくし、本当に触れたときだけ止める。
        self._radius = self.declare_parameter("collision_radius", 0.25).value
        self._static_boxes = world.boxes
        self._chairs = []  # クリックで追加した椅子（地図には含まれない＝動的な障害物）
        self._x, self._y, self._yaw = world.start["x"], world.start["y"], world.start["yaw"]
        self._command = (0.0, 0.0, 0.0)
        self._command_time = float("-inf")
        self._last = monotonic()
        self._count = 0

        self._tf = TransformBroadcaster(self)
        self._static_tf = StaticTransformBroadcaster(self)
        # localizationの代わりにmapとodomの原点を一致させ、位置の真値をそのまま使う。
        self._static_tf.sendTransform(make_transform(
            self.get_clock().now().to_msg(), "map", "odom", 0.0, 0.0, 0.0))
        self._odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self._cloud_pub = self.create_publisher(PointCloud2, "cloud", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "markers", 1)
        self.create_subscription(Twist, "/cmd_vel", self._on_command, 10)
        self.create_subscription(PointStamped, "/clicked_point", self._on_click, 10)
        self.create_timer(STEP, self._step)
        self.get_logger().info(
            f"仮想ロボットを({self._x:.2f}, {self._y:.2f})に置きました。"
            "RVizのPublish Pointで椅子を追加・削除できます。")

    def _boxes(self):
        if not self._chairs:
            return self._static_boxes
        return np.vstack([self._static_boxes, np.array(self._chairs)])

    def _on_command(self, message):
        self._command = (message.linear.x, message.linear.y, message.angular.z)
        self._command_time = monotonic()

    def _on_click(self, message):
        if message.header.frame_id != "map":
            self.get_logger().warn(
                f"map座標の点だけを受け付けます（frame_id={message.header.frame_id}）。")
            return
        x, y = message.point.x, message.point.y
        for index, box in enumerate(self._chairs):
            if hypot((box[0] + box[2]) / 2.0 - x, (box[1] + box[3]) / 2.0 - y) < CHAIR_SIZE:
                del self._chairs[index]
                self.get_logger().info(f"椅子を削除しました：({x:.2f}, {y:.2f})")
                return
        box = chair_box(x, y)
        if blocked(np.array([box]), self._x, self._y, self._radius):
            self.get_logger().warn("ロボットと重なる位置には椅子を置けません。")
            return
        self._chairs.append(box)
        self.get_logger().info(f"椅子を追加しました：({x:.2f}, {y:.2f})")

    def _step(self):
        now = monotonic()
        dt, self._last = now - self._last, now
        fresh = now - self._command_time <= COMMAND_TIMEOUT
        vx, vy, wz = self._command if fresh else (0.0, 0.0, 0.0)
        x = self._x + (vx * cos(self._yaw) - vy * sin(self._yaw)) * dt
        y = self._y + (vx * sin(self._yaw) + vy * cos(self._yaw)) * dt
        if blocked(self._boxes(), x, y, self._radius):
            # 物理演算の代わりに、障害物にめり込む移動だけを止める（回転は許す）。
            self.get_logger().warn("障害物に接触するため、その方向には進めません。",
                                   throttle_duration_sec=2.0)
            x, y, vx, vy = self._x, self._y, 0.0, 0.0
        self._x, self._y, self._yaw = x, y, self._yaw + wz * dt

        stamp = self.get_clock().now().to_msg()
        transform = make_transform(stamp, "odom", "base_link", self._x, self._y, self._yaw)
        self._tf.sendTransform(transform)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = transform.transform.rotation
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self._odom_pub.publish(odom)

        self._count += 1
        if self._count % 2 == 0:  # 点群は10 Hz。TFと同じ時刻を付ける。
            points = lidar_points(self._boxes(), self._x, self._y, self._yaw,
                                  LIDAR_BEAMS, LIDAR_HEIGHTS, LIDAR_RANGE)
            header = Header(stamp=stamp, frame_id="base_link")
            self._cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
        if self._count % 10 == 0:  # 表示用マーカーは2 Hz
            self._marker_pub.publish(self._markers(stamp))

    def _markers(self, stamp):
        """RViz表示用：地図にある箱は灰色、クリックで追加した椅子は赤色。"""
        markers = MarkerArray()
        markers.markers.append(Marker(action=Marker.DELETEALL))
        boxes = [(box, False) for box in self._static_boxes]
        boxes += [(box, True) for box in self._chairs]
        for index, ((x0, y0, x1, y1, h), added) in enumerate(boxes):
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = "map"
            marker.ns = "obstacles"
            marker.id = index
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x = (x0 + x1) / 2.0
            marker.pose.position.y = (y0 + y1) / 2.0
            marker.pose.position.z = h / 2.0
            marker.pose.orientation.w = 1.0
            marker.scale.x, marker.scale.y, marker.scale.z = x1 - x0, y1 - y0, h
            marker.color = (ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.9) if added
                            else ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.4))
            markers.markers.append(marker)
        return markers


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
