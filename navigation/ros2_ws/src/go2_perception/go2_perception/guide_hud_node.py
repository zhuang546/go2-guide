"""進行方向・障害物・到着の案内を、日本語の文言と画面表示にまとめるROS 2ノード。

入力：turn_direction（turn_guide）、guide_event・obstacle_guard（obstacle_arbiter）、
navigation_state（turn_guide。残り距離）、/go2_nav/status（目的地プログラムの状態）。
出力：announcement（std_msgs/String。読み上げる1件のJSON {key, text, priority, stamp}）、
guide_text（std_msgs/String。現在の見出しと補足。latched）、
guide_hud（sensor_msgs/Image。RVizのImageで見るカーナビ風のバナー）。
音声の再生は行わない（integration/guide_voice.pyがannouncementを受けて再生する）。
"""

import json
import signal
from time import monotonic, time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import String

from go2_perception.announcer import GuideAnnouncer
from go2_perception.hud_render import japanese_font_path, render


class GuideHud(Node):
    def __init__(self):
        super().__init__("guide_hud")

        def p(name, default):
            return self.declare_parameter(name, default).value

        self._announcer = GuideAnnouncer(settle_time=float(p("direction_settle_time", 1.0)))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._announce_pub = self.create_publisher(String, "announcement", 10)
        self._text_pub = self.create_publisher(String, "guide_text", latched)
        self._image_pub = self.create_publisher(Image, "guide_hud", QoSProfile(depth=2))
        # turn_direction / obstacle_guardは配信側がlatched（TRANSIENT_LOCAL）。
        self.create_subscription(String, "turn_direction", self._on_direction, latched)
        self.create_subscription(String, "guide_event", self._on_event, 10)
        self.create_subscription(String, "obstacle_guard", self._on_guard, latched)
        self.create_subscription(String, "navigation_state", self._on_state, 10)
        self.create_subscription(String, p("nav_status_topic", "/go2_nav/status"), self._on_status, 10)
        self._last_view = None
        self._last_image = float("-inf")
        self._image_period = 1.0 / max(0.2, float(p("image_rate", 2.0)))
        self.create_timer(0.2, self._tick)
        if japanese_font_path() is None:
            self.get_logger().warn("日本語フォントが見つかりません。画面は英語で表示します"
                                   "（sudo apt install fonts-noto-cjk）。")
        self.get_logger().info("案内の表示・読み上げ文言の配信を開始しました。")

    @staticmethod
    def _json(message):
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return None
        return data if isinstance(data, dict) else None

    def _emit(self, items):
        for item in items:
            self._announce_pub.publish(String(data=json.dumps(
                {"key": item.key, "text": item.text, "priority": item.priority, "stamp": time()},
                ensure_ascii=False)))
            self.get_logger().info(f"案内：{item.text}")
        self._publish_view(force=bool(items))

    def _on_direction(self, message):
        self._emit(self._announcer.on_direction(message.data, monotonic()))

    def _on_event(self, message):
        self._emit(self._announcer.on_event(message.data, monotonic()))

    def _on_guard(self, message):
        data = self._json(message)
        if data is not None:
            self._announcer.on_guard(data)

    def _on_state(self, message):
        data = self._json(message)
        if data is None:
            return
        remaining = (data.get("feedback") or {}).get("distance_remaining_m")
        self._announcer.on_feedback(remaining if isinstance(remaining, (int, float)) else None)

    def _on_status(self, message):
        data = self._json(message)
        if data is not None:
            self._emit(self._announcer.on_status(data, monotonic()))

    def _tick(self):
        self._emit(self._announcer.tick(monotonic()))

    def _publish_view(self, force=False):
        view = self._announcer.view()
        now = monotonic()
        if view != self._last_view:
            self._text_pub.publish(String(data=json.dumps(view, ensure_ascii=False)))
        if not force and view == self._last_view and now - self._last_image < self._image_period:
            return
        self._last_view, self._last_image = view, now
        pixels = render(view)
        image = Image()
        image.header.stamp = self.get_clock().now().to_msg()
        image.header.frame_id = "guide_hud"
        image.height, image.width = int(pixels.shape[0]), int(pixels.shape[1])
        image.encoding, image.is_bigendian = "rgb8", 0
        image.step = image.width * 3
        image.data = pixels.tobytes()
        self._image_pub.publish(image)


def main(args=None):
    rclpy.init(args=args)
    node = GuideHud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launchの2回目のSIGINTで終了処理を中断しない
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
