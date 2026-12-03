from setuptools import setup

package_name = "go2_guide"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Go2 Guide Dog Team",
    maintainer_email="team@example.invalid",
    description="Go2案内ロボットの統合起動",
    license="TODO",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "guide = go2_guide.guide:main",
            "guide_voice = go2_guide.voice:main",
        ],
    },
)
