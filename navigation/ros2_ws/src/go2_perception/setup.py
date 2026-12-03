from glob import glob

from setuptools import setup

package_name = "go2_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Go2 Guide Dog Team",
    maintainer_email="team@example.invalid",
    description="Go2案内ロボットの物体通知、進行方向表示、点群地図の変換",
    license="TODO",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "object_detector = go2_perception.object_detector_node:main",
            "turn_guide = go2_perception.turn_guide_node:main",
            "build_map = go2_perception.map_builder:main",
            "go2_camera = go2_perception.camera_bridge:main",
            "check_inputs = go2_perception.check_inputs:main",
            "distance_check = go2_perception.distance_check:main",
            "collect_session = go2_perception.collect_session:main",
            "lidar_proximity = go2_perception.lidar_proximity_node:main",
            "analyze_recording = go2_perception.analyze_recording:main",
            "obstacle_arbiter = go2_perception.obstacle_arbiter_node:main",
            "gst_camera = go2_perception.gst_camera_node:main",
            "avoid_switch = go2_perception.avoid_switch_node:main",
            "camera_probe = go2_perception.camera_probe:main",
            "guide_hud = go2_perception.guide_hud_node:main",
        ],
    },
)
