"""読み取り専用の実機入力診断。Topic/TF・画像・点群のサンプルを保存する。"""

import json
import os
from pathlib import Path
import platform
from time import monotonic

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from go2_perception.detection import image_to_bgr
from go2_perception.geometry import crop_obstacles, quaternion_matrix, transform_points


class CheckInputs(Node):
    def __init__(self):
        super().__init__("check_inputs")
        self._output = Path(self.declare_parameter("output_dir", "/tmp/go2_inputs").value)
        self._duration = self.declare_parameter("duration", 10.0).value
        self._base = self.declare_parameter("base_frame", "base_link").value
        self._crop = {
            "min_z": self.declare_parameter("min_z", -0.2).value,
            "max_z": self.declare_parameter("max_z", 0.6).value,
            "max_range": self.declare_parameter("max_range", 5.0).value,
            "self_box": self.declare_parameter("self_box", [-0.4, 0.4, -0.2, 0.2]).value,
        }
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._start = monotonic()
        self._last, self._counts = {}, {}
        self.done = False
        for name, kind in [("image", Image), ("camera_info", CameraInfo), ("cloud", PointCloud2)]:
            self.create_subscription(kind, name, lambda m, n=name: self._receive(n, m),
                                     qos_profile_sensor_data)
        self.create_timer(0.1, self._tick)

    def _receive(self, name, message):
        self._last[name] = message
        self._counts[name] = self._counts.get(name, 0) + 1

    def _tick(self):
        if monotonic() - self._start >= self._duration:
            self.finish()

    def finish(self):
        if self.done:
            return
        self._output.mkdir(parents=True, exist_ok=True)
        elapsed = monotonic() - self._start
        now = self.get_clock().now().nanoseconds / 1e9
        report = {
            "duration_sec": elapsed, "base_frame": self._base,
            "environment": {"platform": platform.platform(), "architecture": platform.machine(),
                            **{n: os.environ.get(n) for n in ("ROS_DISTRO", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION")}},
            "topics": dict(self.get_topic_names_and_types()), "inputs": {}, "tf": {},
            "filter_parameters": self._crop,
        }
        report["publishers"] = {
            self.resolve_topic_name(n): [str(p.qos_profile) for p in
                                        self.get_publishers_info_by_topic(self.resolve_topic_name(n))]
            for n in ("image", "camera_info", "cloud")}
        for name in ("image", "camera_info", "cloud"):
            m = self._last.get(name)
            report["inputs"][name] = {"received": self._counts.get(name, 0),
                                      "average_rate_hz": self._counts.get(name, 0) / elapsed}
            if m is None:
                continue
            frame = m.header.frame_id
            stamp = Time.from_msg(m.header.stamp).nanoseconds / 1e9
            report["inputs"][name].update(frame=frame, stamp_sec=stamp, age_sec=now - stamp)
            if frame:
                try:
                    tf = self._buffer.lookup_transform(self._base, frame, Time())
                    t, q = tf.transform.translation, tf.transform.rotation
                    report["tf"][frame] = {"translation": [t.x, t.y, t.z],
                                             "quaternion_xyzw": [q.x, q.y, q.z, q.w]}
                except TransformException as error:
                    report["tf"][frame] = {"error": str(error)}
            if name == "image":
                report["inputs"][name].update(width=m.width, height=m.height, encoding=m.encoding)
                image = image_to_bgr(m.encoding, m.height, m.width, m.step, m.data)
                if image is not None:
                    import cv2
                    cv2.imwrite(str(self._output / "image.png"), image)
            elif name == "camera_info":
                report["inputs"][name].update(width=m.width, height=m.height, k=[float(v) for v in m.k],
                                              d=[float(v) for v in m.d], distortion_model=m.distortion_model,
                                              calibrated=bool(m.k[0] > 0 and m.k[4] > 0))
                calibration = {"image_width": m.width, "image_height": m.height,
                               "camera_name": frame, "distortion_model": m.distortion_model,
                               "camera_matrix": {"rows": 3, "cols": 3, "data": [float(v) for v in m.k]},
                               "distortion_coefficients": {"rows": 1, "cols": len(m.d), "data": [float(v) for v in m.d]},
                               "rectification_matrix": {"rows": 3, "cols": 3, "data": [float(v) for v in m.r]},
                               "projection_matrix": {"rows": 3, "cols": 4, "data": [float(v) for v in m.p]}}
                (self._output / "camera_info.yaml").write_text(yaml.safe_dump(calibration), encoding="utf-8")
            else:
                xyz = point_cloud2.read_points_numpy(m, field_names=["x", "y", "z"], skip_nans=True)
                np.savez_compressed(self._output / "cloud_raw.npz", xyz=xyz)
                report["inputs"][name]["point_count"] = len(xyz)
                pose = report["tf"].get(frame, {})
                if "translation" in pose:
                    xyz = transform_points(xyz, quaternion_matrix(*pose["quaternion_xyzw"]), pose["translation"])
                    np.savez_compressed(self._output / "cloud_base.npz", xyz=xyz)
                    cropped = crop_obstacles(xyz, **self._crop)
                    report["inputs"][name]["filtered_count"] = len(cropped)
                    # 床の候補を確認する資料。パーセンタイルから床を自動決定しない。
                    near = xyz[(xyz[:, 0] > 0.5) & (xyz[:, 0] < 2.0) & (np.abs(xyz[:, 1]) < 1.0)]
                    if len(near):
                        report["inputs"][name]["front_z_percentiles_1_5_50_95_99"] = np.percentile(near[:, 2], [1, 5, 50, 95, 99]).tolist()
        image, info = self._last.get("image"), self._last.get("camera_info")
        report["image_info_match"] = bool(image is not None and info is not None
                                          and (image.width, image.height, image.header.frame_id)
                                          == (info.width, info.height, info.header.frame_id))
        (self._output / "tf_frames.yaml").write_text(self._buffer.all_frames_as_yaml(), encoding="utf-8")
        (self._output / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        self.get_logger().info(f"診断結果：{self._output / 'report.json'}")
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = CheckInputs()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.finish()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
