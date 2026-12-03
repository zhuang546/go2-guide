"""起動中だけGo2内蔵の障害物回避(obstacles_avoid)を無効にし、終了時に元の状態へ戻す。移動指令は送らない。

案内中の停止・迂回はこのプロジェクトのNav2とobstacle_arbiterで行うため、内蔵回避との二重制御を避ける。
API IDとparameterはunitree_sdk2_pythonのgo2/obstacles_avoid（SwitchSet=1001 {"enable": bool}、
SwitchGet=1002 {} → data {"enable": bool}）と同じものをROSの/api/obstacles_avoid/requestへ送る。
"""

import json
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

SWITCH_SET, SWITCH_GET = 1001, 1002


def parse_enable(data):
    """SwitchGetの応答data（JSON文字列）からenableを取り出す。読めなければNone。"""
    try:
        value = json.loads(data).get("enable")
    except (AttributeError, TypeError, ValueError):
        return None
    return value if isinstance(value, bool) else None


class AvoidSwitch(Node):
    def __init__(self):
        super().__init__("builtin_avoid_switch")
        request_topic = self.declare_parameter("request_topic", "/api/obstacles_avoid/request").value
        response_topic = self.declare_parameter("response_topic", "/api/obstacles_avoid/response").value
        self._recheck = self.declare_parameter("recheck_period", 5.0).value
        self._restore = self.declare_parameter("restore_on_exit", True).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(String, "builtin_avoid", latched)
        self._original = self._current = None
        self._last_query = float("-inf")
        self._pending = {}
        try:
            # unitree_apiは授業のunitree_ros2にある任意依存。
            from unitree_api.msg import Request, Response
        except ImportError as error:
            self._request_type = None
            self._report("UNAVAILABLE", str(error))
            return
        self._request_type = Request
        self._publisher = self.create_publisher(Request, request_topic, 10)
        self.create_subscription(Response, response_topic, self._on_response, 10)
        self.create_timer(0.5, self._tick)
        self._report("WAITING_RESPONSE")

    def _report(self, status, detail=None):
        self._status = status
        self._status_pub.publish(String(data=json.dumps({
            "status": status, "original_enable": self._original,
            "current_enable": self._current, "detail": detail})))
        if status in ("DISABLED", "UNAVAILABLE"):
            self.get_logger().info(f"内蔵障害物回避：{status} {detail or ''}")

    def _send(self, api_id, parameter):
        request = self._request_type()
        request.header.identity.id = time.time_ns() % (1 << 62)
        request.header.identity.api_id = api_id
        request.parameter = json.dumps(parameter)
        self._pending[request.header.identity.id] = api_id
        self._publisher.publish(request)

    def _on_response(self, message):
        api_id = self._pending.pop(message.header.identity.id, None)
        if api_id != SWITCH_GET:
            return
        if message.header.status.code != 0:
            self._report("ERROR", f"SwitchGet code={message.header.status.code}")
            return
        enable = parse_enable(message.data)
        if enable is None:
            return
        if self._original is None:
            self._original = enable
        self._current = enable
        if enable:
            self._send(SWITCH_SET, {"enable": False})
            self._last_query = float("-inf")  # 直後に再確認する
            self._report("DISABLING")
        else:
            self._report("DISABLED")

    def _tick(self):
        now = time.monotonic()
        period = self._recheck if self._current is False else 1.0
        if now - self._last_query >= period:
            self._last_query = now
            # 古い要求の応答待ちは捨てる（Go2が応答しない場合もある）。
            self._pending = {k: v for k, v in self._pending.items() if v != SWITCH_GET}
            self._send(SWITCH_GET, {})

    def restore(self):
        """起動前に有効だった場合だけ、有効に戻す。"""
        if self._request_type is None or not self._restore or self._original is not True:
            return
        for _ in range(3):
            self._send(SWITCH_SET, {"enable": True})
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("内蔵障害物回避を元の有効状態に戻しました。")


def main(args=None):
    # rclpyの既定のSIGINT処理は先にcontextを閉じ、終了時の復元要求を送れなくするため自前で扱う。
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    node = AvoidSwitch()
    try:
        # タイマーがない状態（unitree_apiなし）でもCtrl+Cを受けられるよう、短い周期で回す。
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        # ros2 launchの停止ではSIGINTが2回届くことがある。復元要求を送り終えるまで割り込ませない。
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if rclpy.ok():
            node.restore()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
