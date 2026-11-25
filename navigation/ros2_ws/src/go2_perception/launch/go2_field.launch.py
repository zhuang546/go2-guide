"""収集済みGo2の設定で、LiDAR・実測運動を検査する。Nav2/駆動は起動しない。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = Path(get_package_share_directory("go2_perception"))
    config = str(share / "config/perception.yaml")
    profile = yaml.safe_load((share / "config/go2_field.yaml").read_text())
    detector = yaml.safe_load(Path(config).read_text())["/**/object_detector"]["ros__parameters"]
    crop = {k: detector[k] for k in ("base_frame", "min_z", "max_z", "max_range", "self_box",
                                    "cloud_timeout", "announce_distance", "front_angle_deg")}
    arg = LaunchConfiguration
    transform_args = []
    for name, value in zip(["x", "y", "z", "qx", "qy", "qz", "qw"],
                           profile["translation_m"] + profile["quaternion_xyzw"]):
        transform_args += ["--" + name, str(value)]
    transform_args += ["--frame-id", profile["base_frame"], "--child-frame-id", profile["lidar_frame"]]
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_lidar_tf", default_value="true"),
        DeclareLaunchArgument("cloud_topic", default_value=profile["cloud_topic"]),
        DeclareLaunchArgument("odom_topic", default_value=profile["odom_topic"]),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("state_topic", default_value="/sportmodestate"),
        DeclareLaunchArgument("enable_detector", default_value="false"),
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/camera_info"),
        DeclareLaunchArgument("calibration_file", default_value=""),
        DeclareLaunchArgument("image_is_rectified", default_value="false"),
        Node(package="tf2_ros", executable="static_transform_publisher", name="go2_recorded_lidar_tf",
             arguments=transform_args, condition=IfCondition(arg("publish_lidar_tf")),
             parameters=[{"use_sim_time": arg("use_sim_time")}]),
        Node(package="go2_perception", executable="lidar_proximity", namespace="navigation", output="screen",
             parameters=[crop, {"use_sim_time": arg("use_sim_time")}],
             remappings=[("cloud", arg("cloud_topic"))]),
        Node(package="go2_perception", executable="turn_guide", namespace="navigation", output="screen",
             parameters=[config, {"use_sim_time": arg("use_sim_time"), "odom_use_received_time": True,
                                  "sport_state_topic": arg("state_topic")}],
             remappings=[("odom", arg("odom_topic")), ("plan", "/plan"), ("cmd_vel", arg("cmd_vel_topic")),
                         ("costmap", "/global_costmap/costmap"), ("behavior_tree_log", "/behavior_tree_log")]),
        Node(package="go2_perception", executable="object_detector", namespace="navigation", output="screen",
             condition=IfCondition(arg("enable_detector")), parameters=[config, {
                 "use_sim_time": arg("use_sim_time"), "calibration_file": arg("calibration_file"),
                 "image_is_rectified": arg("image_is_rectified")}],
             remappings=[("cloud", arg("cloud_topic")), ("image", arg("image_topic")),
                         ("camera_info", arg("camera_info_topic"))]),
    ])
