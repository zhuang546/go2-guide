"""収集済みGo2の設定で、LiDAR近接・実測運動・（任意で）カメラ・YOLO・人の前での停止判定を起動する。

Nav2と速度指令は起動しない。停止はobstacle_arbiterの/navigation/holdを、人以外の障害物の手前での減速は
/navigation/speed_scaleを、go2_velocity_bridgeが受けて行う。
enable_hud:=true（既定）でguide_hudが進行方向・障害物・到着の案内を日本語の文言と画面（/navigation/guide_hud）にする。
disable_builtin_avoid:=trueのときだけ、起動中はGo2内蔵の障害物回避を無効にし、終了時に戻す。
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = Path(get_package_share_directory("go2_perception"))
    config = str(share / "config/perception.yaml")
    profile = yaml.safe_load((share / "config/go2_field.yaml").read_text())
    settings = yaml.safe_load(Path(config).read_text())
    detector = settings["/**/object_detector"]["ros__parameters"]
    person_stop = settings["/**/obstacle_arbiter"]["ros__parameters"]["person_stop"]
    crop = {k: detector[k] for k in ("base_frame", "min_z", "max_z", "max_range", "self_box",
                                    "cloud_timeout", "announce_distance", "front_angle_deg")}
    arg = LaunchConfiguration
    transform_args = []
    for name, value in zip(["x", "y", "z", "qx", "qy", "qz", "qw"],
                           profile["translation_m"] + profile["quaternion_xyzw"]):
        transform_args += ["--" + name, str(value)]
    transform_args += ["--frame-id", profile["base_frame"], "--child-frame-id", profile["lidar_frame"]]
    # カメラとLiDARの対応付け（人の距離）に使うカメラのTF。値はgo2_field.yamlの代用値（URDF）。
    camera_args = []
    for name, value in zip(["x", "y", "z", "qx", "qy", "qz", "qw"],
                           profile["camera_translation_m"] + profile["camera_quaternion_xyzw"]):
        camera_args += ["--" + name, str(value)]
    camera_args += ["--frame-id", profile["base_frame"], "--child-frame-id", profile["camera_frame"]]

    def camera_is(kind):
        return IfCondition(PythonExpression(["'", arg("camera"), "' == '" + kind + "'"]))

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_lidar_tf", default_value="true"),
        DeclareLaunchArgument("cloud_topic", default_value=profile["cloud_topic"]),
        DeclareLaunchArgument("odom_topic", default_value=profile["odom_topic"]),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("state_topic", default_value="/sportmodestate"),
        DeclareLaunchArgument("enable_detector", default_value="false"),
        DeclareLaunchArgument("enable_guard", default_value=arg("enable_detector"),
                              description="人の前での停止・障害物案内（既定はenable_detectorと同じ）"),
        DeclareLaunchArgument("person_stop", default_value=str(person_stop).lower(),
                              description="カメラで見つけた人の前で停止する（既定はperception.yamlの値）"),
        DeclareLaunchArgument("camera", default_value="none",
                              description="none（既存Topic）/ gst（GStreamer）/ sdk2（unitree_sdk2py）"),
        DeclareLaunchArgument("network_interface", default_value="",
                              description="Go2に接続したNIC名（gst/sdk2で使用）"),
        DeclareLaunchArgument("gst_pipeline", default_value="",
                              description="空なら既定のマルチキャストH.264。probe結果のpipelineを指定可"),
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/camera_info"),
        DeclareLaunchArgument("calibration_file", default_value=str(share / "config" / profile["camera_calibration"]),
                              description="カメラの内部パラメーター（既定は別のGo2の値で代用）。空なら距離を付けない"),
        DeclareLaunchArgument("publish_camera_tf", default_value="true",
                              description="base_link→カメラoptical frameのTF（go2_field.yamlの代用値）を配信する"),
        DeclareLaunchArgument("image_is_rectified", default_value="false"),
        DeclareLaunchArgument("disable_builtin_avoid", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("enable_hud", default_value="true",
                              description="進行方向・障害物・到着の案内文言と画面表示（guide_hud）"),
        DeclareLaunchArgument("nav_status_topic", default_value="/go2_nav/status"),
        DeclareLaunchArgument("model", default_value=detector["model"],
                              description="YOLOの重み（絶対パス推奨。相対パスは起動したフォルダー基準）"),
        Node(package="tf2_ros", executable="static_transform_publisher", name="go2_recorded_lidar_tf",
             arguments=transform_args, condition=IfCondition(arg("publish_lidar_tf")),
             parameters=[{"use_sim_time": arg("use_sim_time")}]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="go2_front_camera_tf",
             arguments=camera_args, condition=IfCondition(arg("publish_camera_tf")),
             parameters=[{"use_sim_time": arg("use_sim_time")}]),
        Node(package="go2_perception", executable="lidar_proximity", namespace="navigation", output="screen",
             parameters=[crop, {"use_sim_time": arg("use_sim_time")}],
             remappings=[("cloud", arg("cloud_topic"))]),
        Node(package="go2_perception", executable="turn_guide", namespace="navigation", output="screen",
             parameters=[config, {"use_sim_time": arg("use_sim_time"), "odom_use_received_time": True,
                                  "sport_state_topic": arg("state_topic")}],
             remappings=[("odom", arg("odom_topic")), ("plan", "/plan"), ("cmd_vel", arg("cmd_vel_topic")),
                         ("costmap", "/global_costmap/costmap"), ("behavior_tree_log", "/behavior_tree_log")]),
        Node(package="go2_perception", executable="gst_camera", namespace="navigation", output="screen",
             condition=camera_is("gst"), parameters=[config, {
                 "network_interface": arg("network_interface"), "pipeline": arg("gst_pipeline")}],
             remappings=[("image", arg("image_topic"))]),
        Node(package="go2_perception", executable="go2_camera", namespace="navigation", output="screen",
             condition=camera_is("sdk2"), parameters=[{"network_interface": arg("network_interface")}],
             remappings=[("image", arg("image_topic")), ("camera_info", arg("camera_info_topic"))]),
        Node(package="go2_perception", executable="object_detector", namespace="navigation", output="screen",
             condition=IfCondition(arg("enable_detector")), parameters=[config, {
                 "use_sim_time": arg("use_sim_time"), "calibration_file": arg("calibration_file"),
                 "image_is_rectified": arg("image_is_rectified"), "model": arg("model")}],
             remappings=[("cloud", arg("cloud_topic")), ("image", arg("image_topic")),
                         ("camera_info", arg("camera_info_topic"))]),
        Node(package="go2_perception", executable="obstacle_arbiter", namespace="navigation", output="screen",
             condition=IfCondition(arg("enable_guard")), parameters=[config, {"person_stop": arg("person_stop")}]),
        Node(package="go2_perception", executable="guide_hud", namespace="navigation", output="screen",
             condition=IfCondition(arg("enable_hud")), parameters=[config, {
                 "use_sim_time": arg("use_sim_time"), "nav_status_topic": arg("nav_status_topic")}]),
        Node(package="go2_perception", executable="avoid_switch", namespace="navigation", output="screen",
             condition=IfCondition(arg("disable_builtin_avoid"))),
        Node(package="rviz2", executable="rviz2", output="screen", condition=IfCondition(arg("rviz")),
             arguments=["-d", str(share / "rviz/go2_demo.rviz")],
             # 表示設定は/utlidar/cloud。マット側が時刻を直した点群（/go2_nav/cloud）を使う場合はそれを表示する。
             remappings=[("/utlidar/cloud", arg("cloud_topic"))]),
    ])
