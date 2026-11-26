#!/usr/bin/env bash
# step2_connect_go2_from_windows.batから呼ばれる。WSL内でGo2用のNICを特定し、
# ~/unitree_ros2/setup.shを合わせて/sportmodestateの受信を確認する。Go2へ駆動指令は送らない。
set -e

PC_IP=192.168.123.222
GO2_IP=192.168.123.161
SETUP="$HOME/unitree_ros2/setup.sh"

# mirroredモードのNIC名はeth1などの順番で決まり、MACアドレス由来のenx…にならないためIPで探す
NIC=$(ip -o -4 addr show | awk -v ip="$PC_IP/" 'index($4, ip) == 1 {print $2; exit}')
if [[ -z "$NIC" ]]; then
    echo "WSL内に${PC_IP}を持つNICがありません。WSLがmirroredモードで起動しているか確認してください。"
    if command -v wslinfo >/dev/null; then
        echo "現在のネットワークモード: $(wslinfo --networking-mode 2>/dev/null || echo 不明)"
    fi
    ip -br -4 addr
    exit 1
fi
echo "Go2用NIC: $NIC"

if ! ping -c 3 -W 2 "$GO2_IP"; then
    echo "WSLからGo2($GO2_IP)に届きません。WindowsからのpingとWSLのmirroredモードを確認してください。"
    exit 1
fi

if [[ ! -f "$SETUP" ]]; then
    echo "$SETUP がありません。先にWSLで step1_install_unitree_ros2_in_wsl.sh を実行してください。"
    exit 1
fi
if grep -q /opt/ros/foxy "$SETUP" || ! grep -q "NetworkInterface name=\"$NIC\"" "$SETUP"; then
    cp "$SETUP" "$SETUP.bak.$(date +%Y%m%d%H%M%S)"
    sed -i "s#/opt/ros/foxy#/opt/ros/humble#; s#NetworkInterface name=\"[^\"]*\"#NetworkInterface name=\"$NIC\"#" "$SETUP"
    echo "$SETUP をHumble・${NIC}用に更新しました。元のファイルは $SETUP.bak.* です。"
fi
if ! grep -q "NetworkInterface name=\"$NIC\"" "$SETUP"; then
    echo "$SETUP にNetworkInterfaceの設定が見つかりません。CYCLONEDDS_URIを確認してください。"
    exit 1
fi

source "$SETUP"
ros2 daemon stop >/dev/null 2>&1 || true
echo "/sportmodestateの受信を確認しています(最大20秒)..."
if ! timeout 20 ros2 topic echo /sportmodestate --once >/dev/null; then
    echo "Go2のTopicを受信できません。pingは通るため、Hyper-Vファイアウォールとsetup.shを確認してください。"
    exit 1
fi
echo "WSLでGo2のTopicを受信しました。主なTopic:"
ros2 topic list | grep -E '^/(sportmodestate|utlidar/cloud|utlidar/robot_odom)$' || true
echo "WSLの新しいターミナルでは、先に 'source $SETUP' を実行してください。"
