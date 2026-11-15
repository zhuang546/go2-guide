"""カメラ画像のYOLO検出とLiDAR点群の距離を組み合わせ、前方に現れた物体を通知するROS 2ノード。

入力：image（sensor_msgs/Image、rgb8/bgr8）、camera_info（sensor_msgs/CameraInfo）、
cloud（sensor_msgs/PointCloud2）。出力：obstacle_event（std_msgs/String、JSON）。
音声化は行わない。文の生成と読み上げはinteraction担当のノードが行う。
"""

import json
from math import radians
from time import monotonic

import cv2
import numpy as np
from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLO

from go2_perception.camera_bridge import load_calibration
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
        self._sync_slop = param("sync_slop", 0.1)
        self._rectified = param("image_is_rectified", False)
        calibration_file = param("calibration_file", "")
        self._calibration = load_calibration(calibration_file) if calibration_file else None
        if self._calibration and self._rectified:
            raise ValueError("calibration_fileはraw画像の再処理用です。image_is_rectifiedはfalseにしてください。")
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
        self._last_run = float("-inf")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._event_pub = self.create_publisher(String, "obstacle_event", 10)
        self._measurement_pub = self.create_publisher(String, "obstacle_measurements", 10)
        self.create_subscription(
            CameraInfo, "camera_info", self._on_info, qos_profile_sensor_data)
        self._cloud_sub = Subscriber(self, PointCloud2, "cloud", qos_profile=qos_profile_sensor_data)
        self._image_sub = Subscriber(self, Image, "image", qos_profile=qos_profile_sensor_data)
        self._sync = ApproximateTimeSynchronizer(
            [self._image_sub, self._cloud_sub], queue_size=20, slop=self._sync_slop)
        self._sync.registerCallback(self._on_pair)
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

    def _on_pair(self, message, cloud):
        now = monotonic()
        if self._calibration:
            size, k, d = self._calibration
            info = CameraInfo()
            info.width, info.height = size
            info.header = message.header
            info.k = k.ravel().tolist()
            info.d = d.tolist()
            info.distortion_model = "rational_polynomial" if len(d) > 5 else "plumb_bob"
            self._info = info
        # 推論は重いので最大max_rate回/秒に間引く。
        if now - self._last_run < self._period or self._info is None:
            return
        self._last_run = now
        image_stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9
        cloud_stamp = Time.from_msg(cloud.header.stamp).nanoseconds / 1e9
        ros_now = self.get_clock().now().nanoseconds / 1e9
        if not all(0 <= ros_now - stamp <= self._cloud_timeout
                   for stamp in (image_stamp, cloud_stamp)):
            self.get_logger().warn("画像または点群の測定時刻が古い/未来です。", throttle_duration_sec=5.0)
            return
        if (self._info.width != message.width or self._info.height != message.height
                or self._info.header.frame_id != message.header.frame_id
                or self._info.k[0] <= 0 or self._info.k[4] <= 0):
            self.get_logger().warn(
                "画像と同じ解像度/frameの校正済みCameraInfoが必要です。",
                throttle_duration_sec=5.0)
            return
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
        k = np.asarray(self._info.k).reshape(3, 3)
        rotation = pose[0]
        if self._rectified:
            projection = np.asarray(self._info.p).reshape(3, 4)
            rectification = np.asarray(self._info.r).reshape(3, 3)
            if (projection[0, 0] <= 0 or projection[1, 1] <= 0
                    or not np.allclose(rectification @ rectification.T, np.eye(3), atol=1e-5)):
                self.get_logger().warn("補正済み画像には有効なCameraInfo.P/Rが必要です。", throttle_duration_sec=5.0)
                return
            k = projection[:, :3]
            rotation = rotation @ rectification.T
        elif any(abs(d) > 1e-9 for d in self._info.d):
            if self._info.distortion_model not in ("plumb_bob", "rational_polynomial"):
                self.get_logger().warn("未対応の歪みモデルです。", throttle_duration_sec=5.0)
                return
            image = cv2.undistort(image, k, np.asarray(self._info.d), None, k)
        lidar_pose = self._pose_in_base(cloud.header.frame_id)
        if lidar_pose is None:
            return
        xyz = point_cloud2.read_points_numpy(cloud, field_names=["x", "y", "z"], skip_nans=True)
        points = crop_obstacles(transform_points(xyz, *lidar_pose), **self._crop)

        result = self._model(image, conf=self._confidence, verbose=False)[0]
        boxes = result.boxes
        measurements = []
        for box, cls, score in zip(boxes.xyxy.tolist(), boxes.cls.tolist(),
                                   boxes.conf.tolist()):
            label = result.names[int(cls)]
            if label not in self._labels:
                continue
            distance, bearing = locate_box(box, k.ravel(), rotation, points, pose[1])
            if distance is not None:
                measurement = make_event(label, score, distance, bearing)
                # 精度評価は通知距離・cooldownによる間引き前の結果を使う。
                measurements.append(measurement)
            # allow()は通知時刻を記録するので、他の条件を満たした後に最後に呼ぶ。
            if (distance is None or distance > self._announce_distance
                    or abs(bearing) > self._front_angle
                    or not self._gate.allow(label, now)):
                continue
            event = make_event(label, score, distance, bearing)
            self._event_pub.publish(String(data=json.dumps(event)))
            self.get_logger().info(f"障害物を通知：{event}")
        self._measurement_pub.publish(String(data=json.dumps({
            "stamp_sec": image_stamp, "cloud_stamp_sec": cloud_stamp,
            "sync_delta_sec": abs(image_stamp - cloud_stamp),
            "frame_id": self._base_frame, "objects": measurements,
        })))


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
