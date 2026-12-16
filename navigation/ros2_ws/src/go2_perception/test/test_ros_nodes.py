"""Humbleの実メッセージ/TFで回帰確認。駆動指令も実機接続も行わない。"""

import json
from types import SimpleNamespace
from unittest.mock import patch

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo, Image, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from go2_perception.turn_guide_node import TurnGuide


class Recorder:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def test_main_handles_context_already_shutdown_by_signal():
    from go2_perception.turn_guide_node import main
    with patch("go2_perception.turn_guide_node.rclpy.spin", side_effect=lambda node: rclpy.shutdown()):
        main()
    assert not rclpy.ok()


@pytest.fixture
def guide():
    rclpy.init()
    node = TurnGuide()
    node._publisher, node._status_pub = Recorder(), Recorder()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def status(node, code, goal=1):
    message = GoalStatusArray()
    value = GoalStatus()
    value.goal_info.goal_id.uuid = [goal] * 16
    value.goal_info.stamp.sec = goal
    value.status = code
    message.status_list = [value]
    node._on_status(message)


def plan(node):
    message = Path()
    message.header.frame_id = "map"
    message.header.stamp = node.get_clock().now().to_msg()
    for x in (0., 1., 2.):
        pose = PoseStamped()
        pose.pose.position.x = x
        message.poses.append(pose)
    node._on_path(message)


def test_cancel_finish_preempt_clear_paths_and_ignore_late_plan(guide):
    status(guide, 2)
    plan(guide)
    assert guide._path is not None
    for code in (3, 4, 5, 6):
        status(guide, code)
        assert guide._path is None
        plan(guide)
        assert guide._path is None
        status(guide, 2)
        plan(guide)
    status(guide, 2, goal=2)
    assert guide._path is None


def test_preempted_goal_rejects_delayed_paths(guide):
    second = guide.get_clock().now().to_msg().sec
    guide._now = lambda: second + 0.5
    guide._last_time = guide._now()
    guide._pose = lambda frame: (0., 0., 0.)
    old = Path()
    old.header.frame_id = "map"
    old.header.stamp.sec, old.header.stamp.nanosec = second, 200_000_000
    for y in (0., 1., 2.):
        pose = PoseStamped()
        pose.pose.position.y = y
        old.poses.append(pose)
    for goal, nanosec in ((1, 100_000_000), (2, 300_000_000)):
        entry = GoalStatus()
        entry.goal_info.goal_id.uuid = [goal] * 16
        entry.goal_info.stamp.sec, entry.goal_info.stamp.nanosec = second, nanosec
        entry.status = GoalStatus.STATUS_EXECUTING
        guide._on_status(GoalStatusArray(status_list=[entry]))
        if goal == 1:
            guide._on_path(old)
            assert guide._path is old
    guide._on_path(old)
    guide._tick()
    report = json.loads(guide._status_pub.messages[-1].data)
    assert report["goal_id"] == bytes([2] * 16).hex()
    assert report["guidance"] == "NO_PATH"
    assert guide._path is None
    current = Path()
    current.header.frame_id = "map"
    current.header.stamp.sec, current.header.stamp.nanosec = second, 400_000_000
    for x in (0., 1., 2.):
        pose = PoseStamped()
        pose.pose.position.x = x
        current.poses.append(pose)
    guide._on_path(current)
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)["guidance"] == "STRAIGHT"
    guide._on_path(old)
    assert guide._path is current
    old.poses = []
    guide._on_path(old)
    assert guide._path is current


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("part, axis", [("linear", "x"), ("linear", "y"), ("angular", "z")])
@pytest.mark.parametrize("sport_available", [False, True])
def test_nonfinite_odometry_keeps_strict_json_and_sensor_fallback(guide, value, part, axis,
                                                               sport_available):
    if sport_available:
        now = guide._now()
        guide._sport.update(0., 0., 0., now - 0.2)
        guide._sport.update(0.04, 0., 0., now)
    odom = Odometry()
    odom.header.stamp = guide.get_clock().now().to_msg()
    odom.child_frame_id = "base_link"
    setattr(getattr(odom.twist.twist, part), axis, value)
    guide._on_odom(odom)
    guide._tick()
    report = json.loads(guide._status_pub.messages[-1].data,
                        parse_constant=lambda token: pytest.fail(f"Invalid JSON number: {token}"))
    if sport_available:
        assert report["motion"] == "MOVING_FORWARD"
        assert report["motion_source"] == "sportmodestate_pose_delta"
        assert report["velocity"] == pytest.approx([0.2, 0., 0.])
    else:
        assert report["motion"] == "UNKNOWN"
        assert report["motion_source"] == "unavailable"
        assert report["velocity"] is None


@pytest.mark.parametrize("distance, expected", [(float("nan"), None), (float("inf"), None),
                                               (float("-inf"), None), (1.5, 1.5)])
def test_feedback_distance_keeps_strict_json(guide, distance, expected):
    from nav2_msgs.action import NavigateToPose
    status(guide, GoalStatus.STATUS_EXECUTING)
    message = NavigateToPose.Impl.FeedbackMessage()
    message.goal_id.uuid = [1] * 16
    message.feedback.distance_remaining = distance
    message.feedback.number_of_recoveries = 2
    guide._on_feedback(message)
    guide._tick()
    report = json.loads(guide._status_pub.messages[-1].data,
                        parse_constant=lambda token: pytest.fail(f"Invalid JSON number: {token}"))
    assert report["feedback"] == {"distance_remaining_m": expected, "number_of_recoveries": 2}


def test_tf_failure_replaces_previous_guidance_and_odom_is_independent(guide):
    status(guide, 2)
    plan(guide)
    guide._state = "LEFT"
    guide._tick()
    assert guide._publisher.messages[-1].data == "TF_UNAVAILABLE"
    odom = Odometry()
    odom.header.stamp = guide.get_clock().now().to_msg()
    odom.child_frame_id = "base_link"
    odom.twist.twist.linear.x = -0.2
    guide._on_odom(odom)
    command = Twist()
    command.linear.x = 0.3
    guide._on_command(command)
    guide._tick()
    report = json.loads(guide._status_pub.messages[-1].data)
    assert report["motion"] == "REVERSING"
    assert report["command_intent"] == "MOVING_FORWARD"
    odom.header.stamp.sec -= 10
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)["motion"] == "UNKNOWN"


def test_plan_is_kept_while_executing_when_path_timeout_is_off(guide):
    # 経路が塞がれたときだけ計算し直すNav2の設定では、同じ経路を何秒も使い続ける。
    guide._path_timeout = 0.0
    status(guide, 2)
    plan(guide)
    guide._path.header.stamp.sec -= 10
    guide._path_time -= 10
    guide._tick()
    assert guide._publisher.messages[-1].data != "PATH_STALE"
    assert guide._path is not None


def test_stale_plan_and_navigation_are_invalidated(guide):
    status(guide, 2)
    plan(guide)
    guide._path.header.stamp.sec -= 10
    guide._tick()
    assert guide._publisher.messages[-1].data == "PATH_STALE"
    assert guide._path is None
    plan(guide)
    guide._nav.updated -= 10
    guide._tick()
    assert guide._publisher.messages[-1].data == "NAVIGATION_STALE"
    assert guide._path is None


def test_recorded_clock_skew_is_explicit_for_motion_only(guide):
    odom = Odometry()
    odom.header.stamp = guide.get_clock().now().to_msg()
    odom.header.stamp.sec += 2
    odom.child_frame_id = 'base_link'
    odom.twist.twist.linear.x = .2
    guide._on_odom(odom)
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)['motion'] == 'UNKNOWN'
    guide._odom_receive_time = True
    guide._tick()
    report = json.loads(guide._status_pub.messages[-1].data)
    assert report['motion'] == 'MOVING_FORWARD'
    assert report['odom_freshness_basis'] == 'receive'
    assert report['odom_header_age_sec'] < -1
    guide._odom_time -= 1
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)['motion'] == 'UNKNOWN'


def test_native_lesson_state_without_odom_and_command_observation(guide):
    now = guide._now()
    message = SimpleNamespace(position=[0., 0., 0.], imu_state=SimpleNamespace(rpy=[0., 0., 0.]))
    guide._now = lambda: now
    guide._on_sport(message)
    now += .2
    message.position[0] = -.04
    guide._on_sport(message)
    request = SimpleNamespace(header=SimpleNamespace(identity=SimpleNamespace(api_id=1008)),
                              parameter='{"x":0.2,"y":0,"z":0}')
    guide._on_request(request)
    guide._tick()
    report = json.loads(guide._status_pub.messages[-1].data)
    assert report['motion'] == 'REVERSING'
    assert report['motion_source'] == 'sportmodestate_pose_delta'
    assert report['command_intent'] == 'MOVING_FORWARD'
    assert report['command_source'] == 'sport_request'
    now += 1
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)['motion'] == 'UNKNOWN'


def test_diagnostic_serializes_real_camera_info(tmp_path):
    from go2_perception.check_inputs import CheckInputs
    rclpy.init()
    node = CheckInputs()
    node._output = tmp_path
    try:
        info = CameraInfo()
        info.width, info.height = 640, 480
        info.k = [500., 0., 320., 0., 500., 240., 0., 0., 1.]
        node._receive("camera_info", info)
        node.finish()
        report = json.loads((tmp_path / "report.json").read_text())
        assert report["inputs"]["camera_info"]["calibrated"] is True
        assert (tmp_path / "camera_info.yaml").exists()
        assert report["inputs"]["cloud"]["received"] == 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_detour_requires_blocked_old_and_clear_new_route(guide):
    status(guide, 2)
    guide._pose = lambda frame: (0.5, 0.5, 0.0)
    old = Path()
    old.header.frame_id = "map"
    old.header.stamp = guide.get_clock().now().to_msg()
    for x, y in [(0.5, 0.5), (1.5, 0.5), (2.5, 0.5)]:
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y = x, y
        old.poses.append(p)
    new = Path()
    new.header = old.header
    for x, y in [(0.5, 0.5), (1.5, 1.5), (2.5, 0.5)]:
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y = x, y
        new.poses.append(p)
    guide._on_path(old)
    guide._on_path(new)
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)["avoidance"] == "UNKNOWN"
    grid = OccupancyGrid()
    grid.header = old.header
    grid.info.width, grid.info.height, grid.info.resolution = 3, 3, 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0, 100, 0, 0, 0, 0, 0, 0, 0]
    guide._on_costmap(grid)
    guide._on_path(old)
    guide._on_path(new)
    guide._tick()
    report = json.loads(guide._status_pub.messages[-1].data)
    assert report["avoidance"] == "DETOUR_INFERRED"
    # 迂回の原因は旧経路で最初に塞がれた点(1.5, 0.5)。ロボット(0.5, 0.5)から1m。
    assert report["detour_obstacle"] == {"x": 1.5, "y": 0.5, "frame_id": "map", "distance_m": 1.0}
    # 占有が消えた（人が去った等）ら、原因地点も報告しない。
    grid.data = [0] * 9
    guide._on_costmap(grid)
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)["detour_obstacle"] is None
    status(guide, 4)
    guide._tick()
    assert json.loads(guide._status_pub.messages[-1].data)["avoidance"] == "UNKNOWN"


def test_arbiter_holds_for_person_and_announces_events_only_while_navigating():
    from std_msgs.msg import String
    from go2_perception.obstacle_arbiter_node import ObstacleArbiter
    rclpy.init()
    node = ObstacleArbiter()
    try:
        node._event_pub, node._hold_pub, node._status_pub = Recorder(), Recorder(), Recorder()
        def person(**distance):
            return {"width": 640, "height": 480, "objects": [
                {"label": "person", "confidence": 0.9, "bbox": [270, 100, 370, 400], **distance}]}
        node._receive("navigation_state", String(data='{"navigation": "EXECUTING"}'))
        # LiDARの前方0.6 mに何かあっても、人に距離が付かない（カメラと対応付けられない）なら止まらない。
        node._receive("proximity", String(data='{"status": "OK", "sectors": {"front": {"distance_m": 0.6}}}'))
        node._receive("detections", String(data=json.dumps(person())))
        node._tick()
        assert node._event_pub.messages == [] and node._hold_pub.messages[-1].data is False
        # 2 m先の人では止まらない（停止は機体の前端から0.3 m以内）。
        node._receive("detections", String(data=json.dumps(person(distance_m=2.0, bearing_deg=0.0))))
        node._tick()
        assert node._event_pub.messages == [] and node._hold_pub.messages[-1].data is False
        # 人の距離は直近3回の中央値：0.6 mが2回続くと止まる。
        node._receive("detections", String(data=json.dumps(person(distance_m=0.6, bearing_deg=0.0))))
        node._tick()
        assert node._hold_pub.messages[-1].data is False
        node._tick()
        assert [m.data for m in node._event_pub.messages] == ["MOVING_OBSTACLE"]
        assert node._hold_pub.messages[-1].data is True
        # 映像が途切れても停止を保ち、状態はCAMERA_STALEと報告する。
        node._received["detections"] -= 10
        node._received["navigation_state"] = node._received["proximity"] = float("inf")
        node._tick()
        assert node._hold_pub.messages[-1].data is True
        assert json.loads(node._status_pub.messages[-1].data)["status"] == "CAMERA_STALE"
        node._receive("detections", String(data='{"width": 640, "height": 480, "objects": []}'))
        node._policy._last_blocking -= 10
        node._tick()
        assert node._hold_pub.messages[-1].data is True
        node._received["proximity"] = float("-inf")
        node._policy._last_blocking -= 10
        node._tick()
        assert node._hold_pub.messages[-1].data is True
        node._receive("proximity", String(data='{"status": "OK", "sectors": {"front": {"distance_m": 2.0}}}'))
        node._receive("detections", String(data=json.dumps(person())))
        node._policy._last_blocking -= 10
        node._tick()
        assert node._hold_pub.messages[-1].data is True
        node._receive("detections", String(data='{"width": 640, "height": 480, "objects": []}'))
        node._tick()
        assert node._hold_pub.messages[-1].data is True
        node._policy._last_blocking -= 10
        node._tick()
        assert [m.data for m in node._event_pub.messages] == ["MOVING_OBSTACLE", "PATH_CLEAR"]
        assert node._hold_pub.messages[-1].data is False
    finally:
        node.destroy_node()
        rclpy.shutdown()


class FakeModel:
    def __call__(self, image, **kwargs):
        class Boxes:
            xyxy = np.array([[220., 100., 420., 300.]])
            cls = np.array([0.])
            conf = np.array([0.9])

        class Result:
            names = {0: "chair"}
            boxes = Boxes()

            def plot(self):
                return np.zeros_like(image)

        return [Result()]


def test_yolo_runs_without_lidar_and_adds_distance_when_inputs_are_ready():
    from go2_perception.object_detector_node import ObjectDetector
    rclpy.init()
    with patch("go2_perception.object_detector_node.YOLO", return_value=FakeModel()):
        node = ObjectDetector()
    try:
        node._event_pub, node._measurement_pub = Recorder(), Recorder()
        node._detections_pub, node._annotated_pub = Recorder(), Recorder()
        image = Image()
        image.header.frame_id, image.header.stamp = "camera_optical", node.get_clock().now().to_msg()
        image.width, image.height, image.step = 640, 480, 1920
        image.encoding, image.data = "bgr8", bytes(640 * 480 * 3)
        # 校正・TF・点群がなくても、検出一覧と注釈画像は出る。
        node._on_image(image)
        detections = json.loads(node._detections_pub.messages[-1].data)
        assert detections["distance_available"] is False
        assert detections["objects"][0]["label"] == "chair"
        assert "distance_m" not in detections["objects"][0]
        assert node._annotated_pub.messages[-1].encoding == "bgr8"
        assert not node._measurement_pub.messages
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = "base_link", "camera_optical"
        q = transform.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        node._tf_buffer.set_transform_static(transform, "test")
        info = CameraInfo()
        info.width, info.height, info.header.frame_id = 640, 480, "camera_optical"
        info.k = [500., 0., 320., 0., 500., 240., 0., 0., 1.]
        node._on_info(info)
        # Go2の時計のままの点群（PCより2秒先）は画像と時刻が合わないので距離を付けない（go2_restampが必要）。
        future = node.get_clock().now().to_msg()
        future.sec += 2
        node._on_cloud(point_cloud2.create_cloud_xyz32(Header(stamp=future, frame_id="base_link"), [[1.5, 0., 0.]]))
        node._last_run = float("-inf")
        node._on_image(image)
        assert "distance_m" not in json.loads(node._detections_pub.messages[-1].data)["objects"][0]
        # PCの時計に直した点群は画像の時刻と対応付けて使う。人の手前の群（1.5 m付近）の中央値を距離にし、
        # 後ろの壁（4 m）や1点だけの雑音（0.6 m）には引っ張られない。
        node._clouds.items.clear()
        points = [[1.48, 0., 0.], [1.5, 0., 0.], [1.52, 0., 0.], [4., 0., 0.], [4.02, 0., 0.], [4.04, 0., 0.]]
        cloud = point_cloud2.create_cloud_xyz32(Header(stamp=image.header.stamp, frame_id="base_link"),
                                                [[0.6, 0., 0.], *points])
        node._on_cloud(cloud)
        node._last_run = float("-inf")
        node._on_image(image)
        assert json.loads(node._event_pub.messages[-1].data)["distance_m"] == 1.5
        found = json.loads(node._detections_pub.messages[-1].data)["objects"][0]
        assert (found["distance_m"], found["distance_valid"], found["lidar_points"]) == (1.5, True, 3)
        node._last_run = float("-inf")
        node._on_image(image)
        assert len(node._event_pub.messages) == 1
        assert len(node._measurement_pub.messages) == 2
        # 標準raw CameraInfoのDと、rectified画像のP/Rの両方に対応する。
        info.distortion_model, info.d = "plumb_bob", [0.01, 0., 0., 0., 0.]
        node._last_run = float("-inf")
        node._on_image(image)
        assert len(node._measurement_pub.messages) == 3
        node._rectified = True
        info.r = np.eye(3).ravel().tolist()
        info.p = [500., 0., 320., 0., 0., 500., 240., 0., 0., 0., 1., 0.]
        node._last_run = float("-inf")
        node._on_image(image)
        assert len(node._measurement_pub.messages) == 4
        # 未校正で記録したraw bagは、後からYAMLのK/Dを指定して再処理できる。
        node._rectified, node._info = False, None
        node._calibration = ((640, 480), np.asarray(info.k).reshape(3, 3), np.zeros(5))
        node._last_run = float("-inf")
        node._on_image(image)
        assert len(node._measurement_pub.messages) == 5
        # 受信から時間が経った点群は使わない。YOLOの検出一覧は出し続ける。
        node._cloud_received -= 10
        node._last_run = float("-inf")
        count = len(node._detections_pub.messages)
        node._on_image(image)
        assert len(node._measurement_pub.messages) == 5
        assert len(node._detections_pub.messages) == count + 1
        # Go2の/utlidar/cloudはring(uint16)を含む。Humbleのread_points_numpyでは失敗していた。
        fields = [PointField(name=n, offset=o, datatype=d, count=1)
                  for n, o, d in [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("ring", 12, 4)]]
        go2_cloud = point_cloud2.create_cloud(
            Header(stamp=image.header.stamp, frame_id="base_link"), fields,
            [(1.49, 0., 0., 3), (1.5, 0., 0., 3), (1.51, 0., 0., 3)])
        node._on_cloud(go2_cloud)
        node._last_run = float("-inf")
        node._on_image(image)
        assert len(node._measurement_pub.messages) == 6
        assert json.loads(node._measurement_pub.messages[-1].data)["objects"][0]["distance_m"] == 1.5
    finally:
        node.destroy_node()
        rclpy.shutdown()
