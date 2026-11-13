"""Nav2の経路(plan)とTFのロボット姿勢から、現在の進行指示を配信・表示するROS 2ノード。

出力：turn_direction（std_msgs/String）。状態が変わったときだけ配信し、
同じ内容をコンソールに日本語で表示する。
"""

from math import radians

from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from go2_perception.guidance import classify_turn, yaw_from_quaternion

# コンソール表示用の文言。配信するのは英字の状態コードだけにする。
DISPLAY = {
    "STRAIGHT": "直進",
    "LEFT": "左折",
    "RIGHT": "右折",
    "ARRIVING": "まもなく到着",
    "NO_PATH": "経路なし",
}


class TurnGuide(Node):
    def __init__(self):
        super().__init__("turn_guide")
        self._base_frame = self.declare_parameter("base_frame", "base_link").value
        self._lookahead = self.declare_parameter("lookahead", 1.5).value
        self._turn_angle = radians(
            self.declare_parameter("turn_angle_deg", 30.0).value)
        self._arrive_distance = self.declare_parameter("arrive_distance", 0.5).value
        rate = self.declare_parameter("rate", 5.0).value

        self._path = None
        self._state = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        # 後から起動したノードも現在の状態を受け取れるようにtransient_localで配信する。
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._publisher = self.create_publisher(String, "turn_direction", latched)
        self.create_subscription(Path, "plan", self._on_path, 1)
        self.create_timer(1.0 / rate, self._tick)

    def _on_path(self, message):
        self._path = message

    def _tick(self):
        state = "NO_PATH"
        if self._path is not None and self._path.poses:
            try:
                # 経路と同じframe（通常はmap）でのロボットの位置・向き。
                transform = self._tf_buffer.lookup_transform(
                    self._path.header.frame_id, self._base_frame, Time())
            except TransformException as error:
                self.get_logger().warn(
                    f"ロボットの姿勢を取得できません：{error}",
                    throttle_duration_sec=5.0)
                return
            t, r = transform.transform.translation, transform.transform.rotation
            points = [(p.pose.position.x, p.pose.position.y)
                      for p in self._path.poses]
            state = classify_turn(points, t.x, t.y,
                                  yaw_from_quaternion(r.x, r.y, r.z, r.w),
                                  self._lookahead, self._turn_angle,
                                  self._arrive_distance)
        if state != self._state:
            self._state = state
            self._publisher.publish(String(data=state))
            self.get_logger().info(f"現在：{DISPLAY[state]}")


def main(args=None):
    rclpy.init(args=args)
    node = TurnGuide()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
