"""テスト専用：架空の教室データの目的地をNav2（NavigateToPose）へ送り、結果を表示する。"""

from math import cos, sin

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from go2_obstacle_detection_sim.classroom import load_world
from go2_obstacle_detection_sim.make_test_map import default_world


def main(args=None):
    rclpy.init(args=args)
    node = Node("send_test_goal")
    goal = load_world(node.declare_parameter("world", default_world()).value).goal
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    node.get_logger().info("Nav2の起動を待っています…")
    client.wait_for_server()

    request = NavigateToPose.Goal()
    request.pose.header.frame_id = "map"
    request.pose.header.stamp = node.get_clock().now().to_msg()
    request.pose.pose.position.x = float(goal["x"])
    request.pose.pose.position.y = float(goal["y"])
    request.pose.pose.orientation.z = sin(goal["yaw"] / 2.0)
    request.pose.pose.orientation.w = cos(goal["yaw"] / 2.0)
    node.get_logger().info(f"目的地({goal['x']}, {goal['y']})を送ります。")

    sent = client.send_goal_async(request)
    rclpy.spin_until_future_complete(node, sent)
    handle = sent.result()
    if not handle.accepted:
        node.get_logger().error("Nav2が目的地を受け付けませんでした。")
    else:
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(node, done)
        status = done.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            node.get_logger().info("目的地に到着しました。")
        else:
            node.get_logger().error(f"到着できませんでした（status={status}）。")
    node.destroy_node()
    rclpy.shutdown()
