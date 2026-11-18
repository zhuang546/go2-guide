#!/usr/bin/env bash
# 実機の近接通知・運動通知を起動し、結果を自動収集する。駆動指令は送らない。
set -e
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(git -C "$script_dir" rev-parse --show-toplevel)"
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/unitree_ros2/setup.sh" ]]; then
    source "$HOME/unitree_ros2/setup.sh"
fi
source "$repo_root/navigation/ros2_ws/install/setup.bash"
python_cmd="$repo_root/navigation/.venv/bin/python"
export PYTHONPATH="$script_dir/../ros2_ws/src/go2_perception:${PYTHONPATH:-}"
export ROS_LOG_DIR="$repo_root/navigation/bags/ros_logs"
duration="${1:-60}"
if [[ $# -gt 0 ]]; then shift; fi
mkdir -p "$repo_root/navigation/bags/test_logs"
launch_log="$repo_root/navigation/bags/test_logs/field_$(date -u +%Y%m%dT%H%M%S)_$$.log"
ros2 launch go2_perception go2_field.launch.py "$@" >"$launch_log" 2>&1 &
launch_pid=$!
cleanup() {
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT
"$python_cmd" -B -m go2_perception.collect_session --repo-root "$repo_root" \
    --mode motion --duration "$duration" --no-camera-sdk --extra-file "$launch_log"
