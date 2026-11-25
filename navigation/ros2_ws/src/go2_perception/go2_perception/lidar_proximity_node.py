"""実機のLiDARだけで検査できる近接通知。停止/回避の速度指令は送らない。"""

import json
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from go2_perception.geometry import crop_obstacles, quaternion_matrix, transform_points
from go2_perception.pointcloud import read_xyz
from go2_perception.proximity import summarize_proximity


class LidarProximity(Node):
    def __init__(self):
        super().__init__("lidar_proximity")

        def p(name, default):
            return self.declare_parameter(name, default).value

        self._base = p("base_frame", "base_link")
        self._crop = {"min_z": p("min_z", -0.26), "max_z": p("max_z", 0.60),
                      "max_range": p("max_range", 5.0),
                      "self_box": tuple(p("self_box", [-0.4, 0.4, -0.2, 0.2]))}
        self._timeout = p("cloud_timeout", 0.5)
        self._period = 1.0 / p("rate", 5.0)
        self._distance, self._angle = p("announce_distance", 2.0), p("front_angle_deg", 35.0)
        self._minimum = p("min_points", 3)
        if self._minimum < 1 or self._timeout <= 0:
            raise ValueError("min_pointsとcloud_timeoutは正の値が必要です。")
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._received = self._processed = float("-inf")
        self._points, self._header_stamp = None, None
        self._status = "NO_DATA"
        self._publisher = self.create_publisher(String, "proximity", 10)
        self.create_subscription(PointCloud2, "cloud", self._on_cloud, qos_profile_sensor_data)
        self.create_timer(self._period, self._tick)

    def _on_cloud(self, message):
        now = monotonic()
        if now - self._processed < self._period:
            return
        self._processed = self._received = now
        self._header_stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9
        try:
            transform = self._buffer.lookup_transform(self._base, message.header.frame_id, Time())
            t, q = transform.transform.translation, transform.transform.rotation
            xyz = transform_points(read_xyz(message), quaternion_matrix(q.x, q.y, q.z, q.w), (t.x, t.y, t.z))
            self._points = crop_obstacles(xyz, **self._crop)
            self._status = "OK"
        except TransformException:
            self._points = None
            self._status = "TF_UNAVAILABLE"

    def _tick(self):
        status = "STALE" if self._header_stamp is not None and monotonic() - self._received > self._timeout else self._status
        now = self.get_clock().now().nanoseconds / 1e9
        age = now - self._header_stamp if self._header_stamp is not None else None
        timing = "UNKNOWN" if age is None else "FUTURE_UNSYNC" if age < -0.05 else "OLD_OR_DELAYED" if age > self._timeout else "ALIGNED_CANDIDATE"
        sectors = summarize_proximity(self._points, self._distance, self._angle, self._minimum) if status == "OK" else None
        report = {"status": status, "frame_id": self._base, "stamp_sec": now,
                  "sensor_stamp_sec": self._header_stamp, "header_age_sec": age,
                  "header_time_status": timing, "freshness_basis": "receive_monotonic",
                  "filtered_point_count": len(self._points) if status == "OK" else None,
                  "sectors": sectors, "semantic_label_available": False}
        self._publisher.publish(String(data=json.dumps(report)))


def main(args=None):
    rclpy.init(args=args)
    node = LidarProximity()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
