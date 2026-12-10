"""カメラ画像を常にYOLOで認識し、注釈付き画像と検出一覧を配信するROS 2ノード。

入力：image（sensor_msgs/Image、rgb8/bgr8）。任意入力：camera_info（sensor_msgs/CameraInfo）、
cloud（sensor_msgs/PointCloud2）。
出力：detection_image（枠とラベルを描いたImage）、detections（JSON、全物体）、
obstacle_measurements（JSON、距離が求まったフレームのみ）、obstacle_event（JSON、前方に現れた物体）。

YOLOと表示はカメラ画像だけで動く。校正済みの内部パラメーター・カメラ/LiDARのTF・新しい点群が
揃ったときだけ、物体へLiDAR距離と方位を加える。
距離は枠の中央部に投影された点を距離で群に分け、十分な点がある最も近い群の中央値を使う
（背景の壁や1点だけの雑音に引っ張られないため）。点群は画像の時刻に最も近いものを選ぶ。
点群の時刻はgo2_restampでPCの時計に直したものを使う前提（Go2のheaderはPCより0.2〜1.8秒先だった）。
点群の新しさはPCでの受信時刻でも確かめる。
音声化は行わない。
"""

import json
from math import radians
from time import monotonic

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLO

from go2_perception.camera_bridge import load_calibration, scale_intrinsics
from go2_perception.detection import AnnouncementGate, image_to_bgr, make_event
from go2_perception.pointcloud import read_xyz
from go2_perception.fusion import CloudHistory
from go2_perception.geometry import (
    crop_obstacles, measure_box, project_points, quaternion_matrix, transform_points,
)

# COCOで学習済みのYOLOモデルのクラス名のうち、教室で障害物になりやすいもの。
DEFAULT_LABELS = [
    "person", "chair", "couch", "bench", "dining table",
    "potted plant", "backpack", "suitcase", "bicycle",
]


def draw_lidar_points(image, uv, distances, near=0.5, far=5.0):
    """投影した点を画像に描く。近い（near m）ほど赤、遠い（far m）ほど青。画像の外・後ろの点は描かない。"""
    height, width = image.shape[:2]
    for (u, v), distance in zip(uv, distances):
        if not (np.isfinite(u) and np.isfinite(v) and 0 <= u < width and 0 <= v < height):
            continue
        t = min(1.0, max(0.0, (distance - near) / (far - near)))
        cv2.circle(image, (int(u), int(v)), 2, (int(255 * t), 0, int(255 * (1 - t))), -1)


class ObjectDetector(Node):
    def __init__(self):
        super().__init__("object_detector")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self._base_frame = param("base_frame", "base_link")
        self._confidence = param("confidence", 0.5)
        self._labels = set(param("labels", DEFAULT_LABELS))
        self._period = 1.0 / param("max_rate", 5.0)
        self._image_size = param("image_size", 640)
        self._annotate = param("publish_annotated", True)
        self._cloud_timeout = param("cloud_timeout", 0.5)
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
        # 距離の求め方（枠の中央だけ・点の群・画像と点群の時刻の対応）。
        self._box_shrink = (param("fusion_box_width", 0.6), param("fusion_box_height", 0.8))
        self._min_points = param("fusion_min_points", 3)
        self._cluster_gap = param("fusion_cluster_gap", 0.3)
        self._sync_tolerance = param("fusion_sync_tolerance", 0.15)
        self._image_latency = param("image_latency", 0.0)   # 画像の受信時刻から撮影時刻までの遅れ[s]（実機で調整）
        self._draw_points = param("draw_lidar_points", True)
        self._clouds = CloudHistory(keep_s=1.0)
        self._announce_distance = param("announce_distance", 2.0)
        self._front_angle = radians(param("front_angle_deg", 35.0))
        self._gate = AnnouncementGate(param("cooldown", 10.0))
        # 初回はモデルの重みをインターネットから取得する。
        self._model = YOLO(param("model", "yolo11n-seg.pt"))

        self._info = None
        self._cloud, self._cloud_received = None, float("-inf")
        self._last_run = float("-inf")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._event_pub = self.create_publisher(String, "obstacle_event", 10)
        self._measurement_pub = self.create_publisher(String, "obstacle_measurements", 10)
        self._detections_pub = self.create_publisher(String, "detections", 10)
        # RViz/rqt_image_viewのどちらのQoS設定でも受信できるようreliableで配信する。
        self._annotated_pub = self.create_publisher(Image, "detection_image", QoSProfile(depth=2))
        self.create_subscription(CameraInfo, "camera_info", self._on_info, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "cloud", self._on_cloud, qos_profile_sensor_data)
        self.create_subscription(Image, "image", self._on_image, qos_profile_sensor_data)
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
        self._cloud, self._cloud_received = message, monotonic()
        self._clouds.add(Time.from_msg(message.header.stamp).nanoseconds / 1e9, message)

    def _camera_model(self, message):
        """距離計算用の(K, 歪み係数またはNone, 光学系の追加回転)。校正がなければNone。

        NoneでもYOLOと表示は続ける（距離だけを付けない）。
        """
        if self._calibration:
            size, k, d = self._calibration
            # gst_cameraは既定で640x360に縮小して配信する。縦横比が同じなら校正のKを換算する。
            k = scale_intrinsics(size, k, (message.width, message.height))
            if k is None:
                self.get_logger().warn("画像と校正YAMLの縦横比が違います。", throttle_duration_sec=5.0)
                return None
            return k, (d if np.any(np.abs(d) > 1e-9) else None), np.eye(3)
        info = self._info
        if info is None:
            return None
        if (info.width != message.width or info.height != message.height
                or info.header.frame_id != message.header.frame_id
                or info.k[0] <= 0 or info.k[4] <= 0):
            self.get_logger().warn(
                "距離計算には画像と同じ解像度/frameの校正済みCameraInfoが必要です。",
                throttle_duration_sec=10.0)
            return None
        if self._rectified:
            projection = np.asarray(info.p).reshape(3, 4)
            rectification = np.asarray(info.r).reshape(3, 3)
            if (projection[0, 0] <= 0 or projection[1, 1] <= 0
                    or not np.allclose(rectification @ rectification.T, np.eye(3), atol=1e-5)):
                self.get_logger().warn("補正済み画像には有効なCameraInfo.P/Rが必要です。", throttle_duration_sec=5.0)
                return None
            return projection[:, :3], None, rectification.T
        d = np.asarray(info.d, dtype=float)
        if np.any(np.abs(d) > 1e-9):
            if info.distortion_model not in ("plumb_bob", "rational_polynomial"):
                self.get_logger().warn("未対応の歪みモデルです。", throttle_duration_sec=5.0)
                return None
            return np.asarray(info.k).reshape(3, 3), d, np.eye(3)
        return np.asarray(info.k).reshape(3, 3), None, np.eye(3)

    def _fusion(self, message, model):
        """(K, カメラ回転, カメラ並進, base_frameの障害物点群, 使った点群)。距離を付けられなければNone。"""
        if model is None or self._cloud is None:
            return None
        if monotonic() - self._cloud_received > self._cloud_timeout:
            self.get_logger().warn("点群が古いため距離を付けません。", throttle_duration_sec=5.0)
            return None
        # 画像の撮影時刻に最も近い点群を使う（人やロボットが動いても同じ瞬間どうしを比べる）。
        target = Time.from_msg(message.header.stamp).nanoseconds / 1e9 - self._image_latency
        chosen = self._clouds.nearest(target, self._sync_tolerance)
        if chosen is None:
            self.get_logger().warn(
                f"画像と点群の時刻が{self._sync_tolerance}秒以内で合わないため距離を付けません"
                "（点群の時刻がPCの時計か確認：go2_restamp）。", throttle_duration_sec=5.0)
            return None
        cloud = chosen[1]
        camera = self._pose_in_base(message.header.frame_id)
        lidar = self._pose_in_base(cloud.header.frame_id)
        if camera is None or lidar is None:
            return None
        k, _, extra_rotation = model
        points = crop_obstacles(transform_points(read_xyz(cloud), *lidar), **self._crop)
        return k, camera[0] @ extra_rotation, camera[1], points, cloud

    def _on_image(self, message):
        now = monotonic()
        # 推論は重いので最大max_rate回/秒に間引く。
        if now - self._last_run < self._period:
            return
        image = image_to_bgr(message.encoding, message.height, message.width,
                             message.step, message.data)
        if image is None:
            self.get_logger().warn(
                f"未対応の画像です（encoding={message.encoding}）。rgb8/bgr8のみ対応します。",
                throttle_duration_sec=5.0)
            return
        self._last_run = now
        model = self._camera_model(message)
        if model is not None and model[1] is not None:
            image = cv2.undistort(image, model[0], model[1], None, model[0])
        result = self._model(image, conf=self._confidence, imgsz=self._image_size, verbose=False)[0]
        boxes = result.boxes
        found = [(box, result.names[int(cls)], float(score)) for box, cls, score in
                 zip(boxes.xyxy.tolist(), boxes.cls.tolist(), boxes.conf.tolist())]
        # セグメンテーションのモデル（*-seg.pt）なら物体の輪郭（元画像の画素座標）。検出だけのモデルはNone。
        masks = getattr(result, "masks", None)
        segments = masks.xy if masks is not None else [None] * len(found)
        objects = [{"label": label, "confidence": round(score, 2),
                    "bbox": [round(float(v), 1) for v in box]} for box, label, score in found]
        fusion = self._fusion(message, model)
        image_stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9
        if fusion is not None:
            k, rotation, translation, points, cloud = fusion
            measurements = []
            for obj, (box, label, score), segment in zip(objects, found, segments):
                mask = None
                if segment is not None and len(segment) >= 3:
                    mask = np.zeros(image.shape[:2], dtype=np.uint8)
                    cv2.fillPoly(mask, [np.round(segment).astype(np.int32)], 1)
                    mask = mask.astype(bool)
                distance, bearing, count = measure_box(
                    box, k.ravel(), rotation, points, translation, shrink=self._box_shrink,
                    min_points=self._min_points, gap=self._cluster_gap, mask=mask)
                obj.update(distance_valid=distance is not None, lidar_points=count, segmented=mask is not None)
                if distance is None:
                    continue
                event = make_event(label, score, distance, bearing)
                obj.update(distance_m=event["distance_m"], bearing_deg=event["bearing_deg"],
                           side=event["side"])
                if label not in self._labels:
                    continue
                # 精度評価は通知距離・cooldownによる間引き前の結果を使う。
                measurements.append(event)
                # allow()は通知時刻を記録するので、他の条件を満たした後に最後に呼ぶ。
                if (distance > self._announce_distance or abs(bearing) > self._front_angle
                        or not self._gate.allow(label, now)):
                    continue
                self._event_pub.publish(String(data=json.dumps(event)))
                self.get_logger().info(f"障害物を通知：{event}")
            cloud_stamp = Time.from_msg(cloud.header.stamp).nanoseconds / 1e9
            self._measurement_pub.publish(String(data=json.dumps({
                "stamp_sec": image_stamp, "cloud_stamp_sec": cloud_stamp,
                "sync_delta_sec": abs(image_stamp - cloud_stamp),
                "cloud_receive_age_sec": round(now - self._cloud_received, 3),
                "frame_id": self._base_frame, "objects": measurements,
            })))
        self._detections_pub.publish(String(data=json.dumps({
            "stamp_sec": image_stamp, "frame_id": message.header.frame_id,
            "width": message.width, "height": message.height,
            "distance_available": fusion is not None, "objects": objects,
        })))
        if self._annotate:
            # Results.plot()は枠と英語のCOCOラベルを描いたBGR配列を返す。
            plotted = np.ascontiguousarray(result.plot())
            if fusion is not None and self._draw_points:
                # 校正の確認用：LiDARの点を画像へ投影し、近い点ほど赤く描く（人の上に点が乗るか）。
                draw_lidar_points(plotted, project_points(fusion[3], fusion[0].ravel(), fusion[1], fusion[2]),
                                  np.hypot(fusion[3][:, 0], fusion[3][:, 1]))
            out = Image()
            out.header = message.header
            out.height, out.width = plotted.shape[:2]
            out.encoding, out.step = "bgr8", plotted.shape[1] * 3
            out.data = plotted.tobytes()
            self._annotated_pub.publish(out)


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
