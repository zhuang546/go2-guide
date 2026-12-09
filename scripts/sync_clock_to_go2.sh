#!/usr/bin/env bash
# PCの時計をGo2の時計に合わせる（Nav2・TF・LaserScanはGo2側の時刻印とPCの現在時刻を比べるため）。
#   bash scripts/sync_clock_to_go2.sh           # ずれを測って、0.05秒を超えていれば sudo date で合わせる
#   bash scripts/sync_clock_to_go2.sh --check   # 測るだけ（時計は変えない）
# Go2の電源を入れ、NIC接続済みの状態で実行する。Parallels等のVMはMacのスリープ復帰後に時計がずれやすい。
# 走行プログラムの「LaserScanの時刻・座標系が不正です」はほぼこのずれが原因。
set -o pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$script_dir/env_go2.sh" >/dev/null || exit 2

offset="$(timeout 20 python3 - <<'EOF'
import statistics, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
rclpy.init()
node = Node('go2_clock_probe')
diffs = []
node.create_subscription(Odometry, '/utlidar/robot_odom',
                         lambda m: diffs.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - time.time()),
                         qos_profile_sensor_data)
end = time.time() + 3
while time.time() < end and len(diffs) < 200:
    rclpy.spin_once(node, timeout_sec=.1)
node.destroy_node()
rclpy.try_shutdown()
# 受信遅延のぶん時刻印は少し過去になるので、最大値（遅延が最小のもの）をGo2の時計とみなす。
print(f"{max(diffs):.3f}" if len(diffs) >= 10 else "")
EOF
)"
if [[ -z "$offset" ]]; then
    echo "中止: /utlidar/robot_odom を受信できません。Go2の電源・NIC（GO2_NETWORK_INTERFACE）を確認してください。" >&2
    exit 2
fi
echo "Go2の時計はPCより ${offset} 秒 進んでいます（負なら遅れ）。"

# Nav2のTF許容は0.5秒、走行前確認のLaserScanは-0.1〜+0.5秒。遅延も重なるので0.05秒以内に揃える。
if awk -v o="$offset" 'BEGIN { exit !(o < 0.05 && o > -0.05) }'; then
    echo "ずれは小さいので、このまま走行できます。"
    exit 0
fi
if [[ "${1:-}" == "--check" ]]; then
    echo "合わせるには: bash scripts/sync_clock_to_go2.sh"
    exit 1
fi
if [[ "$(timedatectl show -p NTP --value 2>/dev/null)" == "yes" ]]; then
    echo "注意: PCのNTPが有効なので、合わせてもすぐ戻る可能性があります（sudo timedatectl set-ntp false）。" >&2
fi
target="$(awk -v o="$offset" -v now="$(date +%s.%N)" 'BEGIN { printf "%.3f", now + o }')"
echo "PCの時計を合わせます（sudoのパスワードを求められます）。"
sudo date -s "@$target" >/dev/null || exit 2
echo "合わせました: $(date '+%F %T')。Macのスリープ復帰後や、走行時に時刻エラーが出たら再実行してください。"
