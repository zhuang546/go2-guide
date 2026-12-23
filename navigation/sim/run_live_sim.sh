#!/usr/bin/env bash
# 現場で使う scripts/run_guide.sh を、そのまま模擬のGo2に対して実行する（起動の確認・通信の設定も実機と同じ）。
#   bash navigation/sim/run_live_sim.sh <名前> <制限秒> "<fake_go2.pyの引数>" <run_guide.shの引数...>
#   例: bash navigation/sim/run_live_sim.sh t1 100 "--kind crowd --seed 3" D10 J23 --voice none --no-rviz --camera none
# 隔離したネットワーク（unshare）の中に、Go2用と同じアドレスの仮想NICを作って走らせる。実機や外のネットワークには何も届かない。
# crowdの出発点はD10（向き0度）、目的地はJ23。ほかの教室では fake_go2.py に --start・--goal を付けて合わせる。
if [[ "${GO2_SIM_ISOLATED:-}" != 1 ]]; then
    exec unshare -rn env GO2_SIM_ISOLATED=1 bash "$0" "$@"
fi
name="$1"; limit="$2"; scene="$3"; shift 3
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; repo="$(cd "$here/../.." && pwd)"
out="${SIM_OUT:-/tmp/go2_sim}/$name"; mkdir -p "$out"
ip link set lo up
ip link add go2nic type dummy && ip addr add 192.168.123.222/24 dev go2nic && ip link set go2nic up multicast on || exit 2
ip link add robot0 type dummy && ip addr add 192.168.123.161/32 dev robot0 && ip link set robot0 up || exit 2
export GO2_NETWORK_INTERFACE=go2nic GO2_ROBOT_IP=192.168.123.161 GO2_NAV_LOG_DIR="$out/logs" ROS_LOG_DIR="$out/roslog"
( source "$repo/scripts/env_go2.sh"; exec python -u "$here/fake_go2.py" $scene ) >"$out/go2.log" 2>&1 &
go2=$!
sleep 2
timeout -s INT "$limit" bash "$repo/scripts/run_guide.sh" "$@" >"$out/guide.log" 2>&1 </dev/null
code=$?
kill -TERM "$go2" 2>/dev/null; wait "$go2" 2>/dev/null
echo "$name exit=$code $(grep -h SUMMARY "$out/go2.log" | sed 's/^SUMMARY//')"
