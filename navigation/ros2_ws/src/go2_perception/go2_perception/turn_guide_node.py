"""Nav2 Action・経路・実測Odometryを受動観測し、方向と走行状態を通知する。"""

import json
from math import hypot, isfinite, radians

from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, qos_profile_action_status_default,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from go2_perception.guidance import classify_turn, yaw_from_quaternion
from go2_perception.navigation_state import (
    ACTIVE, NavigationState, classify_motion, first_blocked, route_blocked, route_change,
)
from go2_perception.sport_motion import PoseVelocity, request_velocity


class TurnGuide(Node):
    def __init__(self):
        super().__init__("turn_guide")

        def p(name, default):
            return self.declare_parameter(name, default).value

        self._base_frame = p("base_frame", "base_link")
        self._lookahead = p("lookahead", 1.5)
        self._turn_angle = radians(p("turn_angle_deg", 30.0))
        self._arrive_distance = p("arrive_distance", 0.5)
        self._path_timeout = p("path_timeout", 3.0)
        self._nav_timeout = p("navigation_timeout", 3.0)
        self._sensor_timeout = p("motion_timeout", 0.5)
        self._odom_receive_time = p("odom_use_received_time", False)
        self._sport = PoseVelocity(timeout=self._sensor_timeout)
        self._sport_command = None
        self._sport_command_time = float("-inf")
        self._tf_timeout = p("tf_timeout", 0.5)
        self._linear_threshold = p("linear_threshold", 0.03)
        self._angular_threshold = p("angular_threshold", 0.1)
        self._detour_threshold = p("detour_threshold", 0.3)
        self._recovery_names = set(p("recovery_nodes", ["Spin", "BackUp", "Wait"]))
        action = p("navigation_action", "/navigate_to_pose").rstrip("/")
        self._nav = NavigationState()
        self._path = self._odom = self._command = self._costmap = None
        self._path_time = self._odom_time = self._cmd_time = self._costmap_time = float("-inf")
        self._detour_until = float("-inf")
        self._detour_point = None  # 迂回の原因になった旧経路上の最初の占有点(x, y, frame)
        self._route_change = 0.0
        self._behaviors = set()
        self._state = None
        self._last_time = self._now()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._publisher = self.create_publisher(String, "turn_direction", latched)
        self._status_pub = self.create_publisher(String, "navigation_state", latched)
        self.create_subscription(Path, "plan", self._on_path, 1)
        self.create_subscription(Odometry, "odom", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, "cmd_vel", self._on_command, 10)
        self.create_subscription(OccupancyGrid, "costmap", self._on_costmap, qos_profile_sensor_data)
        self.create_subscription(GoalStatusArray, action + "/_action/status",
                                 self._on_status, qos_profile_action_status_default)
        self.create_subscription(NavigateToPose.Impl.FeedbackMessage,
                                 action + "/_action/feedback", self._on_feedback, 10)
        self.create_subscription(BehaviorTreeLog, "behavior_tree_log", self._on_behavior, 10)
        # unitree_go/unitree_apiは実機環境の任意依存。Nav2シミュレーションには不要。
        for kind, topic, callback in [
            ("unitree_go/msg/SportModeState", p("sport_state_topic", "/sportmodestate"), self._on_sport),
            ("unitree_api/msg/Request", p("sport_request_topic", "/api/sport/request"), self._on_request),
        ]:
            try:
                self.create_subscription(get_message(kind), topic, callback, qos_profile_sensor_data)
            except (ImportError, AttributeError, ValueError) as error:
                self.get_logger().info(f"任意入力を利用できません：{kind}: {error}")
        self.create_timer(1.0 / p("rate", 5.0), self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _clear_path(self):
        self._path = None
        self._behaviors.clear()
        self._detour_until = float("-inf")
        self._detour_point = None
        self._route_change = 0.0

    def _costmap_args(self, frame, now):
        """経路と同じframeの新しいcostmapをroute_blocked用の引数にする。使えなければNone。"""
        m = self._costmap
        if (m is None or now - self._costmap_time > self._nav_timeout
                or m.header.frame_id != frame or m.info.resolution <= 0):
            return None
        p, q = m.info.origin.position, m.info.origin.orientation
        return (m.data, m.info.width, m.info.height, m.info.resolution, (p.x, p.y),
                yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def _on_status(self, message):
        entries = [(bytes(s.goal_info.goal_id.uuid).hex(),
                    (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec), s.status)
                   for s in message.status_list]
        changed_goal = self._nav.update(entries, self._now())
        if changed_goal or self._nav.status not in ACTIVE or self._nav.status == 3:
            self._clear_path()

    def _on_feedback(self, message):
        f = message.feedback
        distance = float(f.distance_remaining)
        self._nav.on_feedback(bytes(message.goal_id.uuid).hex(), {
            "distance_remaining_m": distance if isfinite(distance) else None,
            "number_of_recoveries": int(f.number_of_recoveries),
        }, self._now())

    def _on_behavior(self, message):
        if self._nav.state(self._now(), self._nav_timeout) != "EXECUTING":
            return
        for event in message.event_log:
            if event.node_name in self._recovery_names:
                if event.current_status == "RUNNING":
                    self._behaviors.add(event.node_name)
                else:
                    self._behaviors.discard(event.node_name)

    def _on_odom(self, message):
        self._odom, self._odom_time = message, self._now()

    def _on_command(self, message):
        self._command, self._cmd_time = message, self._now()

    def _on_sport(self, message):
        self._sport.update(float(message.position[0]), float(message.position[1]),
                           float(message.imu_state.rpy[2]), self._now())

    def _on_request(self, message):
        self._sport_command = request_velocity(message.header.identity.api_id, message.parameter)
        self._sport_command_time = self._now()

    def _on_costmap(self, message):
        self._costmap, self._costmap_time = message, self._now()

    def _pose(self, frame):
        t = self._tf_buffer.lookup_transform(frame, self._base_frame, Time())
        stamp = Time.from_msg(t.header.stamp).nanoseconds / 1e9
        # static TFのstamp=0は有効。動的TFの通信断は状態として通知する。
        if stamp and not 0 <= self._now() - stamp <= self._tf_timeout:
            raise TransformException("TF is stale")
        v, q = t.transform.translation, t.transform.rotation
        return v.x, v.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    @staticmethod
    def _points(path):
        return [(p.pose.position.x, p.pose.position.y) for p in path.poses]

    def _on_path(self, message):
        now = self._now()
        if self._nav.state(now, self._nav_timeout) != "EXECUTING":
            return
        stamp = message.header.stamp
        # 同じROS clockで、現在のgoal受理より前に生成された経路は再利用しない。
        if (stamp.sec, stamp.nanosec) < self._nav.goal_stamp:
            return
        if not message.poses:
            self._clear_path()
            return
        if self._path and self._path.header.frame_id == message.header.frame_id:
            try:
                x, y, _ = self._pose(message.header.frame_id)
                old = np.asarray(self._points(self._path))
                new = np.asarray(self._points(message))
                old = old[int(np.argmin(np.linalg.norm(old - [x, y], axis=1))):]
                new = new[int(np.argmin(np.linalg.norm(new - [x, y], axis=1))):]
                self._route_change = route_change(old, new)
                args = self._costmap_args(message.header.frame_id, now)
                if self._route_change >= self._detour_threshold and args is not None:
                    blocked = first_blocked(old, *args)
                    if blocked is not None and not route_blocked(new, *args):
                        self._detour_until = now + self._nav_timeout
                        self._detour_point = (float(old[blocked][0]), float(old[blocked][1]),
                                              message.header.frame_id)
            except TransformException:
                pass  # _tickがTF_UNAVAILABLEを配信する。
        self._path, self._path_time = message, now

    def _tick(self):
        now = self._now()
        if now < self._last_time:  # bagの巻き戻しで古いgoalや速度を再利用しない。
            self._nav = NavigationState()
            self._clear_path()
            self._odom = self._command = self._costmap = None
            self._sport = PoseVelocity(timeout=self._sensor_timeout)
            self._sport_command = None
        self._last_time = now
        nav = self._nav.state(now, self._nav_timeout)
        direction = "NO_PATH"
        if nav == "NAVIGATION_STALE":
            self._clear_path()
            direction = "NAVIGATION_STALE"
        elif nav == "EXECUTING" and self._path:
            age = now - Time.from_msg(self._path.header.stamp).nanoseconds / 1e9
            # path_timeoutが0以下なら、走行中は最後に受け取った経路を使い続ける
            # （経路が塞がれたときだけ計算し直すNav2の設定では、経路は何秒も更新されない）。
            if self._path_timeout > 0 and (now - self._path_time > self._path_timeout
                                           or not 0 <= age <= self._path_timeout):
                self._clear_path()
                direction = "PATH_STALE"
            else:
                try:
                    x, y, yaw = self._pose(self._path.header.frame_id)
                    direction = classify_turn(self._points(self._path), x, y, yaw,
                                              self._lookahead, self._turn_angle,
                                              self._arrive_distance)
                except TransformException:
                    direction = "TF_UNAVAILABLE"
        detour = None
        if nav == "EXECUTING" and self._detour_point is not None:
            x0, y0, frame = self._detour_point
            args = self._costmap_args(frame, now)
            if args is not None and not route_blocked([(x0, y0)], *args):
                # 人が通り過ぎた等でcostmapから消えた占有は、静的障害物として通知しない。
                self._detour_point = None
            else:
                try:
                    x, y, _ = self._pose(frame)
                    detour = {"x": round(x0, 3), "y": round(y0, 3), "frame_id": frame,
                              "distance_m": round(hypot(x - x0, y - y0), 3)}
                except TransformException:
                    pass
        motion, velocity, motion_source = "UNKNOWN", None, "unavailable"
        odom_age = None
        if self._odom is not None:
            age = now - Time.from_msg(self._odom.header.stamp).nanoseconds / 1e9
            odom_age = age
            if ((self._odom_receive_time or 0 <= age <= self._sensor_timeout)
                    and 0 <= now - self._odom_time <= self._sensor_timeout
                    and self._odom.child_frame_id == self._base_frame):
                t = self._odom.twist.twist
                measured = [t.linear.x, t.linear.y, t.angular.z]
                if all(isfinite(v) for v in measured):
                    velocity = measured
                    motion = classify_motion(*velocity, self._linear_threshold, self._angular_threshold)
                    motion_source = "odom"
        if (motion == "UNKNOWN" and self._sport.velocity is not None
                and 0 <= now - self._sport.updated <= self._sensor_timeout):
            velocity = list(self._sport.velocity)
            motion = classify_motion(*velocity, self._linear_threshold, self._angular_threshold)
            motion_source = "sportmodestate_pose_delta"
        command = "UNKNOWN"
        command_source = "unavailable"
        if self._command is not None and now - self._cmd_time <= self._sensor_timeout:
            t = self._command
            command = classify_motion(t.linear.x, t.linear.y, t.angular.z,
                                      self._linear_threshold, self._angular_threshold)
            command_source = "cmd_vel"
        elif (self._sport_command is not None
              and 0 <= now - self._sport_command_time <= self._sensor_timeout):
            command = classify_motion(*self._sport_command, self._linear_threshold, self._angular_threshold)
            command_source = "sport_request"
        if direction != self._state:
            self._state = direction
            self._publisher.publish(String(data=direction))
            self.get_logger().info(f"進行方向：{direction}")
        report = {
            "stamp_sec": now, "navigation": nav, "goal_id": self._nav.goal_id,
            "motion": motion, "motion_source": motion_source, "velocity": velocity,
            "odom_header_age_sec": odom_age,
            "odom_freshness_basis": "receive" if self._odom_receive_time else "header_and_receive",
            "command_intent": command, "command_source": command_source, "guidance": direction,
            "behavior": sorted(self._behaviors) if nav == "EXECUTING" else [],
            "avoidance": "DETOUR_INFERRED" if nav == "EXECUTING" and now < self._detour_until else "UNKNOWN",
            "avoidance_evidence": "changed_path_and_blocked_previous_route" if now < self._detour_until else None,
            "route_change_m": round(self._route_change, 3) if isfinite(self._route_change) else None,
            "detour_obstacle": detour,
            "feedback": self._nav.feedback,
        }
        self._status_pub.publish(String(data=json.dumps(report, allow_nan=False)))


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
