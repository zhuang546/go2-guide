"""Map server + navigation only. AMCL is deliberately not started for a blank map."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    params, map_file = LaunchConfiguration('params_file'), LaunchConfiguration('map')
    navigation = Path(get_package_share_directory('nav2_bringup')) / 'launch' / 'navigation_launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('params_file'), DeclareLaunchArgument('map'),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_file, 'use_sim_time': False, 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_mat_map',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': ['map_server']}]),
        GroupAction([
            # 実機の速度指令はvelocity_smootherだけが発行する。
            SetRemap(src='behavior_server:cmd_vel', dst='/go2_nav/behavior_cmd_vel'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(navigation)), launch_arguments={
                'params_file': params, 'use_sim_time': 'false', 'autostart': 'true', 'use_composition': 'False'}.items()),
        ]),
    ])
