#!/usr/bin/env bash
# 外部PCで実行する入口。既存のROS/授業環境を読み、収集だけを行う。
set -e
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(git -C "$script_dir" rev-parse --show-toplevel)"
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/unitree_ros2/setup.sh" ]]; then
    source "$HOME/unitree_ros2/setup.sh"
fi
python_cmd=/usr/bin/python3
if [[ -x "$repo_root/navigation/.venv/bin/python" ]]; then
    python_cmd="$repo_root/navigation/.venv/bin/python"
fi
export PYTHONPATH="$script_dir/../ros2_ws/src/go2_perception:${PYTHONPATH:-}"
export ROS_LOG_DIR="$repo_root/navigation/bags/ros_logs"
exec "$python_cmd" -B -m go2_perception.collect_session --repo-root "$repo_root" "$@"
