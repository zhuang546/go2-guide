"""カメラ画像のYOLO検出とLiDAR点群の距離を組み合わせ、前方に現れた物体を通知するROS 2ノード。

入力：image（sensor_msgs/Image、rgb8/bgr8）、camera_info（sensor_msgs/CameraInfo）、
cloud（sensor_msgs/PointCloud2）。出力：obstacle_event（std_msgs/String、JSON）。
音声化は行わない。文の生成と読み上げはinteraction担当のノードが行う。
"""

import json
from math import radians
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLO

from go2_perception.detection import AnnouncementGate, image_to_bgr, make_event
from go2_perception.geometry import (
    crop_obstacles, locate_box, quaternion_matrix, transform_points,
)

# COCOで学習済みのYOLOモデルのクラス名のうち、教室で障害物になりやすいもの。
DEFAULT_LABELS = [
    "person", "chair", "couch", "bench", "dining table",
    "potted plant", "backpack", "suitcase", "bicycle",
]


class ObjectDetector(Node):
    def __init__(self):
        super().__init__("object_detector")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self._base_frame = param("base_frame", "base_link")
        self._confidence = param("confidence", 0.5)
        self._labels = set(param("labels", DEFAULT_LABELS))
        self._period = 1.0 / param("max_rate", 5.0)
        self._cloud_timeout = param("cloud_timeout", 0.5)
        self._crop = {
            "min_z": param("min_z", -0.20),
            "max_z": param("max_z", 0.60),
            "max_range": param("max_range", 5.0),
            "self_box": tuple(param("self_box", [-0.40, 0.40, -0.20, 0.20])),
        }
        self._announce_distance = param("announce_distance", 2.0)
        self._front_angle = radians(param("front_angle_deg", 35.0))
        self._gate = AnnouncementGate(param("cooldown", 10.0))
        # 初回はモデルの重みをインターネットから取得する。
        self._model = YOLO(param("model", "yolo11n.pt"))

        self._info = None
        self._points = None
        self._points_time = None
        self._last_run = float("-inf")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._event_pub = self.create_publisher(String, "obstacle_event", 10)
        self.create_subscription(
            CameraInfo, "camera_info", self._on_info, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, "cloud", self._on_cloud, qos_profile_sensor_data)
        self.create_subscription(
            Image, "image", self._on_image, qos_profile_sensor_data)
        self.get_logger().info("物体検出を開始しました。")

    def _pose_in_base(self, frame):
        """frameの座標をbase_frameへ移す(回転行列, 並進)。取得できなければNone。

        LiDARとカメラは胴体に固定されている前提なので、最新の変換を使う。
        """
        try:
            transform = self._tf_buffer.lookup_transform(
                self._base_frame, frame, Time())
        except TransformException as error:
            self.get_logger().warn(
                f"TFを取得できません（{frame}→{self._base_frame}）：{error}",
                throttle_duration_sec=5.0)
            return None
        r, t = transform.transform.rotation, transform.transform.translation
        return quaternion_matrix(r.x, r.y, r.z, r.w), (t.x, t.y, t.z)

    def _on_info(self, message):
        self._info = message

    def _on_cloud(self, message):
        pose = self._pose_in_base(message.header.frame_id)
        if pose is None:
            return
        xyz = point_cloud2.read_points_numpy(
            message, field_names=["x", "y", "z"], skip_nans=True)
        self._points = crop_obstacles(transform_points(xyz, *pose), **self._crop)
        self._points_time = monotonic()

    def _on_image(self, message):
        now = monotonic()
        # 推論は重いので最大max_rate回/秒に間引く。
        if now - self._last_run < self._period or self._info is None:
            return
        self._last_run = now
        image = image_to_bgr(message.encoding, message.height, message.width,
                             message.step, message.data)
        if image is None:
            self.get_logger().warn(
                f"未対応の画像です（encoding={message.encoding}）。rgb8/bgr8のみ対応します。",
                throttle_duration_sec=5.0)
            return
        pose = self._pose_in_base(message.header.frame_id)
        if pose is None:
            return
        fresh = (self._points_time is not None
                 and now - self._points_time <= self._cloud_timeout)
        if not fresh:
            self.get_logger().warn(
                "点群が届いていないか古いため、距離を求められません。",
                throttle_duration_sec=5.0)
        points = self._points if fresh else None

        result = self._model(image, conf=self._confidence, verbose=False)[0]
        boxes = result.boxes
        for box, cls, score in zip(boxes.xyxy.tolist(), boxes.cls.tolist(),
                                   boxes.conf.tolist()):
            label = result.names[int(cls)]
            if label not in self._labels:
                continue
            distance, bearing = locate_box(box, self._info.k, pose[0], points)
            # allow()は通知時刻を記録するので、他の条件を満たした後に最後に呼ぶ。
            if (distance is None or distance > self._announce_distance
                    or abs(bearing) > self._front_angle
                    or not self._gate.allow(label, now)):
                continue
            event = make_event(label, score, distance, bearing)
            self._event_pub.publish(String(data=json.dumps(event)))
            self.get_logger().info(f"障害物を通知：{event}")


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
