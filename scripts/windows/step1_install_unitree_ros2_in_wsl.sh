#!/usr/bin/env bash
# WSL2のUbuntu 22.04で最初に一度だけ実行する。Go2との通信に使うunitree_ros2を準備する。
# 使い方: bash scripts/windows/step1_install_unitree_ros2_in_wsl.sh
set -e

UNITREE_DIR="$HOME/unitree_ros2"

source /etc/os-release
if [[ "$VERSION_ID" != "22.04" ]]; then
    echo "注意: Ubuntu $VERSION_ID です。この手順はUbuntu 22.04を前提にしています。"
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ROS 2 Humbleが見つかりません。公式手順で先にインストールしてください。"
    echo "  https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html"
    exit 1
fi
if [[ -n "${VIRTUAL_ENV:-}" ]]; then
    echo "Pythonの仮想環境が有効です。deactivateしてから実行してください。"
    exit 1
fi

sudo apt update
sudo apt install -y git python3-colcon-common-extensions \
    ros-humble-rmw-cyclonedds-cpp ros-humble-rosidl-generator-dds-idl libyaml-cpp-dev

if [[ ! -d "$UNITREE_DIR" ]]; then
    git clone https://github.com/unitreerobotics/unitree_ros2 "$UNITREE_DIR"
fi
if [[ ! -f "$UNITREE_DIR/cyclonedds_ws/install/setup.bash" ]]; then
    (source /opt/ros/humble/setup.bash && cd "$UNITREE_DIR/cyclonedds_ws" && colcon build)
fi
sed -i "s#/opt/ros/foxy#/opt/ros/humble#" "$UNITREE_DIR/setup.sh"

echo "準備が完了しました。次はWindowsで step2_connect_go2_from_windows.bat をダブルクリックしてください。"
