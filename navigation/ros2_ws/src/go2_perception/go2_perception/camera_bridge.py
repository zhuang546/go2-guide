"""Unitree公式SDK2の前方画像をROSへ渡す。駆動APIは使用しない。"""

from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
import yaml


def load_calibration(path):
    """ROS camera_calibration形式のYAMLを検証。推測した内部パラメーターは作らない。"""
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    k = np.asarray(data["camera_matrix"]["data"], dtype=float).reshape(3, 3)
    d = np.asarray(data["distortion_coefficients"]["data"], dtype=float)
    size = (int(data["image_width"]), int(data["image_height"]))
    if (data["distortion_model"] not in ("plumb_bob", "rational_polynomial")
            or not np.isfinite(k).all() or not np.isfinite(d).all()
            or k[0, 0] <= 0 or k[1, 1] <= 0 or min(size) <= 0
            or d.size not in (4, 5, 8, 12, 14)):
        raise ValueError("校正YAMLのモデル・行列・解像度を確認してください。")
    return size, k, d


def scale_intrinsics(size, k, image_size):
    """校正時の解像度sizeのKを、縦横比が同じ別解像度image_sizeに換算する。比が違えばNone。

    単純な拡大縮小なら歪み係数は正規化座標上の値なのでそのまま使える。
    """
    (width, height), (to_width, to_height) = size, image_size
    if (width, height) == (to_width, to_height):
        return k
    if min(width, height, to_width, to_height) <= 0 or abs(width * to_height - height * to_width) > 0.01 * width * to_height:
        return None
    scaled = np.array(k, dtype=float)
    scaled[0, :] *= to_width / width
    scaled[1, :] *= to_height / height
    return scaled


class Go2Camera(Node):
    def __init__(self):
        super().__init__("go2_camera")
        interface = self.declare_parameter("network_interface", "").value
        calibration = self.declare_parameter("calibration_file", "").value
        self._frame = self.declare_parameter("optical_frame", "go2_camera_optical_frame").value
        rate = self.declare_parameter("rate", 5.0).value
        self._calibration = load_calibration(calibration) if calibration else None
        self._maps = None
        if not interface:
            raise ValueError("network_interfaceにGo2接続先のUbuntu NIC名を指定してください。")
        # SDKは実機用の任意依存。シミュレーター/通常のperception起動には不要。
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.go2.video.video_client import VideoClient
        ChannelFactoryInitialize(0, interface)
        self._client = VideoClient()
        self._client.SetTimeout(1.0)
        self._client.Init()
        self._image_pub = self.create_publisher(Image, "image", qos_profile_sensor_data)
        self._info_pub = self.create_publisher(CameraInfo, "camera_info", qos_profile_sensor_data)
        if not self._calibration:
            self.get_logger().warn("未校正モード：画像収集用です。CameraInfo.K=0のため距離通知はできません。")
        self.create_timer(1.0 / rate, self._tick)

    def _tick(self):
        code, data = self._client.GetImageSample()
        if code != 0:
            self.get_logger().warn(f"GetImageSample failed: {code}", throttle_duration_sec=5.0)
            return
        image = cv2.imdecode(np.frombuffer(bytes(data), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            self.get_logger().warn("画像のデコードに失敗しました。", throttle_duration_sec=5.0)
            return
        height, width = image.shape[:2]
        info = CameraInfo()
        info.width, info.height = width, height
        if self._calibration:
            size, k, d = self._calibration
            if size != (width, height):
                self.get_logger().error("画像と校正YAMLの解像度が違います。", throttle_duration_sec=5.0)
                return
            if self._maps is None:
                self._maps = cv2.initUndistortRectifyMap(k, d, None, k, size, cv2.CV_32FC1)
            image = cv2.remap(image, *self._maps, cv2.INTER_LINEAR)
            info.k = k.ravel().tolist()
            info.r = np.eye(3).ravel().tolist()
            info.p = np.column_stack([k, np.zeros(3)]).ravel().tolist()
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        # SDKは取得画像の撮影時刻を返さないため受信時刻。通信遅延は実測検証が必要。
        info.header.stamp = self.get_clock().now().to_msg()
        info.header.frame_id = self._frame
        message = Image()
        message.header = info.header
        message.height, message.width = height, width
        message.encoding, message.step = "bgr8", width * 3
        message.data = np.ascontiguousarray(image).tobytes()
        self._info_pub.publish(info)
        self._image_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Go2Camera()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
