#!/usr/bin/env bash
# 実機なしで、実際の走行プログラム一式（mat_navigate.py）を教室モデルの中で1回走らせる。
#   bash navigation/sim/run_ros_sim.sh <名前> <ドメイン番号> <制限秒> [fake_go2.pyの引数...]
# 自分のPCの中だけ（ROS_LOCALHOST_ONLY=1、専用のROS_DOMAIN_ID）で動き、Go2には届かない。
# 通信は実機と違うFast DDS。実機と同じCyclone DDSの設定で確かめるときはrun_live_sim.shを使う
# （WSLは127.0.0.1あての大きいUDPパケットを捨てるため、ここではCyclone DDSで点群が届かない）。
name="$1"; domain="$2"; limit="$3"; shift 3
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; repo="$(cd "$here/../.." && pwd)"
out="${SIM_OUT:-/tmp/go2_sim}/$name"; mkdir -p "$out"
export GO2_NAV_LOG_DIR="$out/logs"      # 実機の記録（go2_mat_navigation/logs）と混ぜない
unset CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
source "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"
source "$repo/navigation/.venv/bin/activate"
source "$repo/navigation/ros2_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$domain" RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR="$out/roslog"
# 複数を並行して走らせてもPCがあふれないよう、既定ではスレッド数を絞る。実機と同じ条件で負荷を見るときは SIM_THREADS=default。
[[ "${SIM_THREADS:-2}" == default ]] || export OMP_NUM_THREADS="${SIM_THREADS:-2}" OPENBLAS_NUM_THREADS=1
nav="${NAV_DIR:-$repo/navigation/ros2_ws/src/go2_mat_navigation}"
read -r sx sy syaw gx gy <<<"$(python "$here/fake_go2.py" "$@" --print-scene)"
python -u "$here/fake_go2.py" "$@" >"$out/go2.log" 2>&1 &
go2=$!
sleep 1.5
cd "$nav" || exit 2
timeout -s INT "$limit" python -u mat_navigate.py --initial-xy "$sx" "$sy" --initial-yaw-deg "$syaw" --initial-position-verified \
    --live --map-verified --with-perception --camera none --ready-timeout 60 --xy "$gx" "$gy" ${SIM_NAV_ARGS:-} >"$out/nav.log" 2>&1 </dev/null
code=$?
kill -TERM "$go2" 2>/dev/null; wait "$go2" 2>/dev/null
echo "$name exit=$code $(grep -h SUMMARY "$out/go2.log" | sed 's/^SUMMARY//')"
