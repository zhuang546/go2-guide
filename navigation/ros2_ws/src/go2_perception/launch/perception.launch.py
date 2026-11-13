"""物体検出ノードと進行指示ノードをnavigation名前空間で起動する。

入力Topic名はGo2の実際の構成に合わせてlaunch引数で変更する。
"""

from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = join(get_package_share_directory("go2_perception"),
                  "config", "perception.yaml")
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("cloud_topic", default_value="/utlidar/cloud"),
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/camera_info"),
        DeclareLaunchArgument("plan_topic", default_value="/plan"),
        Node(
            package="go2_perception", executable="object_detector",
            namespace="navigation", parameters=[config], output="screen",
            remappings=[
                ("cloud", arg("cloud_topic")),
                ("image", arg("image_topic")),
                ("camera_info", arg("camera_info_topic")),
            ],
        ),
        Node(
            package="go2_perception", executable="turn_guide",
            namespace="navigation", parameters=[config], output="screen",
            remappings=[("plan", arg("plan_topic"))],
        ),
    ])
