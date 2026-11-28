#!/usr/bin/env bash
# Go2前方カメラの取得方法を一度だけ自動検査し、結果をnavigation/bags/camera_probe_*/にまとめる。
# 移動指令・設定変更は送らない（内蔵障害物回避は状態の読み取りだけ）。
# 使い方: bash navigation/scripts/probe_go2_camera.sh [--nic enx...] [--webrtc] [--skip-yolo]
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
exec "$python_cmd" -B -m go2_perception.camera_probe --repo-root "$repo_root" "$@"
