"""YOLO検出・LiDAR近接・Nav2観測から「人なら停止して待つ、それ以外は迂回を案内」を決めるROS 2ノード。

入力：detections（object_detectorのJSON）、proximity（lidar_proximityのJSON）、
navigation_state（turn_guideのJSON。navigationとdetour_obstacleを使う）。
出力：guide_event（std_msgs/String。STATIC_OBSTACLE / MOVING_OBSTACLE / PATH_CLEAR / SLOW_DOWN）、
hold（std_msgs/Bool。trueの間はgo2_velocity_bridgeが停止する。人の通過待ちに加え、
カメラ・YOLOの検出が途切れている間もtrue＝人の有無が分からないまま進まない）、
speed_scale（std_msgs/Float32。人以外の障害物の手前で前進速度に掛ける倍率。1.0は通常）、
obstacle_guard（JSON状態）。
速度指令は直接送らない。
"""

from dataclasses import fields
import json
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, String

from go2_perception.fusion import DistanceFilter
from go2_perception.obstacle_policy import GuardConfig, ObstaclePolicy, assess, person_ahead_distance

INPUTS = ("detections", "proximity", "navigation_state")


class ObstacleArbiter(Node):
    def __init__(self):
        super().__init__("obstacle_arbiter")

        def p(name, default):
            return self.declare_parameter(name, default).value

        defaults = GuardConfig()
        self._config = GuardConfig(**{f.name: type(getattr(defaults, f.name))(p(f.name, getattr(defaults, f.name)))
                                      for f in fields(GuardConfig)})
        self._labels = set(p("dynamic_labels", ["person"]))
        self._detection_timeout = p("detection_timeout", 1.0)
        self._input_timeout = p("input_timeout", 1.0)
        self._policy = ObstaclePolicy(self._config)
        # カメラとLiDARを融合した人の距離は、直近3フレームの中央値で外れ値を除いてから使う。
        self._person_filter = DistanceFilter(p("person_distance_frames", 3))
        self._data = {name: None for name in INPUTS}
        self._received = {name: float("-inf") for name in INPUTS}
        self._logged = None  # 直近にログへ出した(停止, 減速)
        self._engine, self._engine_received = None, float("-inf")   # 走行エンジンの状態（Nav2の走行では届かない）
        self._event_pub = self.create_publisher(String, "guide_event", 10)
        self._hold_pub = self.create_publisher(Bool, "hold", 10)
        self._speed_pub = self.create_publisher(Float32, "speed_scale", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(String, "obstacle_guard", latched)
        for name in INPUTS:
            self.create_subscription(String, name, lambda m, name=name: self._receive(name, m), 10)
        self.create_subscription(String, p("engine_topic", "/go2_nav/local_nav"), self._on_engine, 10)
        self.create_timer(1.0 / p("rate", 5.0), self._tick)
        self.get_logger().info("障害物の案内を開始しました（カメラで見つけた人の前での停止："
                               + ("有効" if self._config.person_stop else "無効") + "）。")

    def _receive(self, name, message):
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(data, dict):
            self._data[name], self._received[name] = data, monotonic()

    def _on_engine(self, message):
        try:
            self._engine, self._engine_received = str(json.loads(message.data)["state"]), monotonic()
        except (TypeError, ValueError, KeyError):
            pass

    def _fresh(self, name, now, timeout):
        return self._data[name] if now - self._received[name] <= timeout else None

    def _tick(self):
        now = monotonic()
        detections = self._fresh("detections", now, self._detection_timeout)
        proximity = self._fresh("proximity", now, self._input_timeout)
        navigation = self._fresh("navigation_state", now, self._input_timeout)
        front = None
        if proximity is not None and proximity.get("status") == "OK":
            front = ((proximity.get("sectors") or {}).get("front") or {}).get("distance_m")
        person_distance = None
        if detections is None:
            # 映像が途切れても、停止中なら停止を保つ（人がまだいるかもしれない）。
            status = "NO_DATA" if self._received["detections"] == float("-inf") else "CAMERA_STALE"
            blocking, nearby = self._policy.blocked, False
        else:
            status = "OK"
            person_distance = self._person_filter.update(
                person_ahead_distance(detections, self._labels, self._config))
            blocking, nearby = assess(detections, self._labels, self._config, person_distance,
                                      holding=self._policy.blocked)
            if self._policy.blocked and (proximity is None or proximity.get("status") != "OK"):
                blocking = True
        executing = navigation is not None and navigation.get("navigation") == "EXECUTING"
        obstacle = navigation.get("detour_obstacle") if navigation is not None else None
        detour = None
        if isinstance(obstacle, dict) and obstacle.get("distance_m") is not None:
            detour = (obstacle["x"], obstacle["y"], obstacle["distance_m"])
        # 走行エンジンが動いていれば、停止・減速はエンジンに任せて案内だけを決める。
        engine = self._engine if now - self._engine_received <= 2.0 else None
        if engine is not None and not self._config.person_stop:
            events = self._policy.update_engine(now, executing, engine, nearby, detour)
        else:
            events = self._policy.update(now, executing, blocking, nearby, detour, front)
        for event in events:
            self._event_pub.publish(String(data=event))
            self.get_logger().info(f"案内イベント：{event}")
        # 検出が途切れた間は止まって待つ（走行の中止は、途切れが長く続いた場合だけ走行側が判断する）。
        # 人で止まらない設定（person_stop=false）では、検出の途切れでも止まらない（止める理由がない）。
        camera_hold = status != "OK" and self._config.person_stop
        hold = self._policy.blocked or camera_hold
        self._hold_pub.publish(Bool(data=hold))
        self._speed_pub.publish(Float32(data=float(self._policy.speed_scale)))
        # 停止・減速が切り替わるたびに、判断に使った値を残す（走行後に「なぜ止まった・遅くなったか」を確かめる）。
        if (hold, self._policy.slow) != self._logged:
            self._logged = (hold, self._policy.slow)

            def meters(value):
                return "なし" if value is None else f"{value:.2f}m"

            self.get_logger().info(
                f"判断：停止={'する' if hold else 'しない'} 減速={'する' if self._policy.slow else 'しない'}"
                f" | 人={meters(person_distance)} LiDAR正面={meters(front)}"
                f" 迂回地点={meters(detour[2] if detour is not None else None)} カメラ={status}")
        self._status_pub.publish(String(data=json.dumps({
            "status": status, "hold": hold or self._policy.waiting, "camera_hold": camera_hold,
            "person_hold": self._policy.blocked or self._policy.waiting, "engine": engine,
            "person_stop": self._config.person_stop, "slow": self._policy.slow,
            "speed_scale": self._policy.speed_scale, "person_blocking": blocking,
            "person_near": nearby, "person_distance_m": person_distance, "lidar_front_m": front, "navigation_executing": executing,
            "detour_obstacle": obstacle if isinstance(obstacle, dict) else None,
        })))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleArbiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
