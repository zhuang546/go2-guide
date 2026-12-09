"""GStreamerで受信したGo2前方カメラの映像をsensor_msgs/Image（bgr8）として配信する。駆動APIは使わない。

既定のpipelineは、Go2が有線LANへH.264をRTPマルチキャスト(230.1.1.1:1720)で送るという
コミュニティ情報に基づく例示値で、この機体では未検証。probe_go2_camera.shの結果で
確定したpipelineを`pipeline`パラメーターで渡す。pipelineの最後は`appsink name=sink`にする。

pipの`opencv-python`はGStreamer非対応のビルドなので、cv2.VideoCaptureではなく
aptのPyGObject（python3-gi、gir1.2-gst-plugins-base-1.0）でappsinkから受け取る。
CameraInfoは配信しない（未校正）。校正YAMLはobject_detectorのcalibration_fileで渡す。

既定のpipelineはデコード直後にフレーム数（rate）と解像度（output_width×output_height、既定640x360）を
GStreamer側で落としてからBGRへ変換する。1280x720のまま配信すると、Pythonでの複製・ROS配信・YOLO側の受信で
2コアのVMではCPUが飽和し、検出が数秒途切れた（2026-12-09実機）。YOLOの入力は640なので精度への影響は小さい。
"""

import math
import threading
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

DEFAULT_PIPELINE = (
    "udpsrc address=230.1.1.1 port=1720 multicast-iface={interface} "
    "! application/x-rtp, media=video, encoding-name=H264 "
    "! rtph264depay ! h264parse ! avdec_h264 ! {reduce}videoconvert ! video/x-raw,format=BGR "
    "! appsink name=sink max-buffers=1 drop=true sync=false"
)


def reduce_stage(rate, width, height):
    """デコード後、BGR変換の前にフレーム数と解像度を落とす区間。0や負の値はその間引きをしない。"""
    stage = ""
    if rate > 0:
        stage += f"videorate drop-only=true max-rate={max(1, math.ceil(rate))} ! "
    if width > 0 and height > 0:
        stage += f"videoscale ! video/x-raw,width={int(width)},height={int(height)} ! "
    return stage


def build_pipeline(template, interface, reduce=""):
    """{interface}をNIC名、{reduce}を間引き区間で置き換える。NIC未指定ならmulticast-ifaceを省く（経路はOS任せ）。"""
    template = template.replace("{reduce}", reduce)
    if interface:
        return template.replace("{interface}", interface)
    return template.replace("multicast-iface={interface} ", "").replace("{interface}", "")


class GstCamera(Node):
    def __init__(self):
        super().__init__("gst_camera")
        template = self.declare_parameter("pipeline", "").value or DEFAULT_PIPELINE
        interface = self.declare_parameter("network_interface", "").value
        self._frame = self.declare_parameter("optical_frame", "go2_camera_optical_frame").value
        rate = self.declare_parameter("rate", 10.0).value
        self._period = 1.0 / rate
        width = self.declare_parameter("output_width", 640).value
        height = self.declare_parameter("output_height", 360).value
        # aptのPyGObjectは任意依存。シミュレーターや通常のperception起動には不要。
        import gi
        gi.require_version("Gst", "1.0")
        from gi.repository import Gst
        Gst.init(None)
        self._gst = Gst
        description = build_pipeline(template, interface, reduce_stage(rate, width, height))
        self._pipeline = Gst.parse_launch(description)
        self._sink = self._pipeline.get_by_name("sink")
        if self._sink is None:
            raise ValueError("pipelineの最後に`appsink name=sink`が必要です。")
        self._publisher = self.create_publisher(Image, "image", qos_profile_sensor_data)
        self._running = True
        self._pipeline.set_state(Gst.State.PLAYING)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f"GStreamer受信を開始しました：{description}")

    def _loop(self):
        Gst = self._gst
        bus = self._pipeline.get_bus()
        last, frames = float("-inf"), 0
        while self._running:
            bus_message = bus.pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if bus_message is not None:
                if bus_message.type == Gst.MessageType.ERROR:
                    error, debug = bus_message.parse_error()
                    self.get_logger().error(f"GStreamerエラー：{error.message}（{debug}）")
                else:
                    self.get_logger().error("映像ストリームが終了しました（EOS）。")
                return
            sample = self._sink.emit("try-pull-sample", 500 * Gst.MSECOND)
            if sample is None:
                self.get_logger().warn("映像を受信できません（500ms）。", throttle_duration_sec=5.0)
                continue
            now = monotonic()
            if now - last < self._period:
                continue
            last = now
            caps = sample.get_caps().get_structure(0)
            width, height = caps.get_value("width"), caps.get_value("height")
            buffer = sample.get_buffer()
            ok, info = buffer.map(Gst.MapFlags.READ)
            if not ok:
                continue
            try:
                data = bytes(info.data)
            finally:
                buffer.unmap(info)
            # GStreamerは行末を4バイト境界に詰めることがあるので、stepはデータ長から求める。
            if height <= 0 or len(data) < height * width * 3:
                continue
            message = Image()
            message.header.stamp = self.get_clock().now().to_msg()  # 受信時刻
            message.header.frame_id = self._frame
            message.height, message.width = height, width
            message.encoding, message.step = "bgr8", len(data) // height
            message.data = data
            self._publisher.publish(message)
            frames += 1
            if frames == 1:
                self.get_logger().info(f"最初の映像を受信しました：{width}x{height}")

    def destroy_node(self):
        self._running = False
        self._thread.join(timeout=2.0)
        self._pipeline.set_state(self._gst.State.NULL)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GstCamera()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
