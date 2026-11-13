from glob import glob

from setuptools import setup

package_name = "go2_obstacle_detection_sim"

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
        ("share/" + package_name + "/worlds", glob("worlds/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Go2 Guide Dog Team",
    maintainer_email="team@example.invalid",
    description="テスト・デモ専用：go2_perceptionを架空の教室と仮想ロボットで確認するシミュレーター",
    license="TODO",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "fake_robot = go2_obstacle_detection_sim.fake_robot_node:main",
            "make_test_map = go2_obstacle_detection_sim.make_test_map:main",
            "send_test_goal = go2_obstacle_detection_sim.send_test_goal:main",
        ],
    },
)
