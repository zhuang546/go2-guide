#!/usr/bin/env bash
# 目的地入力・Nav2窓口とLiDAR/方向通知を同時に起動する実機テスト入口。
set -e
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(git -C "$script_dir" rev-parse --show-toplevel)"
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/unitree_ros2/setup.sh" ]]; then
    source "$HOME/unitree_ros2/setup.sh"
fi
if [[ ! -f "$repo_root/navigation/ros2_ws/install/setup.bash" ]]; then
    echo '先にnavigation/MANUAL.mdの手順でgo2_perceptionをビルドしてください。' >&2
    exit 2
fi
source "$repo_root/navigation/ros2_ws/install/setup.bash"
python_cmd=/usr/bin/python3
if [[ -x "$repo_root/navigation/.venv/bin/python" ]]; then
    python_cmd="$repo_root/navigation/.venv/bin/python"
fi
export ROS_LOG_DIR="$repo_root/navigation/bags/ros_logs"
exec "$python_cmd" -B "$repo_root/navigation/ros2_ws/src/go2_destination_navigation/navigate.py" \
    --with-perception --odom-topic /utlidar/robot_odom "$@"
