#!/usr/bin/env bash
# 障害物の案内イベント（/navigation/guide_event）をGo2のスピーカーで読み上げる。移動指令は送らない。
# 使い方: bash integration/run_obstacle_voice.sh prepare | run [--lang ja] [--sink local]
set -e
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(git -C "$script_dir" rev-parse --show-toplevel)"
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/unitree_ros2/setup.sh" ]]; then
    source "$HOME/unitree_ros2/setup.sh"
fi
# rclpy（システムのPython 3.10）とinteractionの依存の両方が必要。navigation/.venvは
# --system-site-packagesで作るので、そこへinteraction/go2_voice/requirements.txtも入れて使う。
python_cmd=/usr/bin/python3
if [[ -x "$repo_root/navigation/.venv/bin/python" ]]; then
    python_cmd="$repo_root/navigation/.venv/bin/python"
fi
cd "$repo_root"
exec "$python_cmd" -B -m integration.obstacle_voice "$@"
