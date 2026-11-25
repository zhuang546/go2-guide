"""テスト専用：架空の教室で、仮想ロボット・Nav2・turn_guide・RVizを起動する。実機では使用しない。

起動時に教室データから仮想スキャン点群と地図を生成する。Nav2はHumble既定の設定を、
config/nav2_sim_overrides.yamlに書いた項目だけ書き換えて使う。
"""

from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
import yaml

from go2_obstacle_detection_sim.make_test_map import DEFAULT_OUTPUT, default_world, make_test_map

PACKAGE = "go2_obstacle_detection_sim"


def launch_setup(context):
    share = get_package_share_directory(PACKAGE)
    nav2_share = get_package_share_directory("nav2_bringup")
    world = LaunchConfiguration("world").perform(context)
    map_yaml = make_test_map(world, LaunchConfiguration("output_dir").perform(context))
    with open(join(share, "config", "nav2_sim_overrides.yaml"), encoding="utf-8") as stream:
        overrides = yaml.safe_load(stream)
    nav2_params = RewrittenYaml(
        source_file=join(nav2_share, "params", "nav2_params.yaml"),
        root_key="",
        param_rewrites={key: str(value) for key, value in overrides.items()},
        convert_types=True,
    ).perform(context)  # 書き換えた設定を一時ファイルに書き、そのパスを得る
    return [
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             output="screen", parameters=[{"yaml_filename": str(map_yaml)}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_sim_map", output="screen",
             parameters=[{"autostart": True}, {"node_names": ["map_server"]}]),
        Node(package=PACKAGE, executable="fake_robot", namespace="obstacle_detection_sim",
             output="screen", parameters=[{"world": world}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(join(nav2_share, "launch", "navigation_launch.py")),
            launch_arguments={
                "params_file": nav2_params,
                "use_sim_time": "false",
                "autostart": "true",
                "use_composition": "False",
            }.items(),
        ),
        Node(package="go2_perception", executable="turn_guide", namespace="navigation",
             output="screen", remappings=[("plan", "/plan"), ("odom", "/odom"),
                                           ("cmd_vel", "/cmd_vel"),
                                           ("costmap", "/global_costmap/costmap"),
                                           ("behavior_tree_log", "/behavior_tree_log")]),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", join(share, "rviz", "sim.rviz")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world(),
                              description="架空の教室データ（YAML）"),
        DeclareLaunchArgument("output_dir", default_value=DEFAULT_OUTPUT,
                              description="仮想スキャン点群と地図の出力先"),
        OpaqueFunction(function=launch_setup),
    ])
