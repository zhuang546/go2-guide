#!/usr/bin/env bash
# Parallels의 Ubuntu 22.04 guest에서 USB-LAN으로 연결한 Go2와 ROS 2 통신을 준비하고 확인한다.
# 로봇에 구동 명령은 보내지 않는다.
# 사용법: bash go2_connect_parallels.sh [NIC]
set -e

# 기본 NIC는 내 USB-LAN 어댑터: Realtek RTL8153(USB 0bda:8153), MAC 00:e0:4c:68:03:d9.
# 2026-11-18에 쓴 어댑터(enx9c69d36cc027)와는 다른 장치다. 어댑터를 바꾸면 인수로 이름을 넘긴다.
NIC="${1:-enx00e04c6803d9}"
PC_ADDR=192.168.123.222/24
GO2_IP=192.168.123.161
SETUP="$HOME/unitree_ros2/setup.sh"

if ! ip link show "$NIC" >/dev/null 2>&1; then
    echo "NIC '$NIC'가 없습니다. Parallels에서 USB-LAN 어댑터를 Ubuntu 쪽에 연결했는지 확인하세요."
    echo "어댑터가 바뀌었다면 아래 목록의 enx... 이름을 인수로 넘기세요: bash $0 <NIC>"
    ip -br link
    exit 1
fi

sudo ip link set "$NIC" up
if ! ip -4 -br addr show dev "$NIC" | grep -qw "$PC_ADDR"; then
    sudo ip addr add "$PC_ADDR" dev "$NIC"
fi
ip -4 -br addr show dev "$NIC"

if ! ping -c 3 -W 2 "$GO2_IP"; then
    echo "Go2($GO2_IP)가 응답하지 않습니다. 전원·부팅 완료·케이블·어댑터 연결 대상을 확인하세요."
    exit 1
fi

if [[ ! -f "$SETUP" ]]; then
    echo "$SETUP 가 없습니다. MANUAL.md의 unitree_ros2 설치(1회)가 먼저 필요합니다."
    exit 1
fi
if grep -q /opt/ros/foxy "$SETUP" || ! grep -q "NetworkInterface name=\"$NIC\"" "$SETUP"; then
    cp "$SETUP" "$SETUP.bak.$(date +%Y%m%d%H%M%S)"
    sed -i "s#/opt/ros/foxy#/opt/ros/humble#; s#NetworkInterface name=\"[^\"]*\"#NetworkInterface name=\"$NIC\"#" "$SETUP"
    echo "$SETUP 를 Humble/$NIC 기준으로 수정했습니다. 원본은 $SETUP.bak.* 입니다."
fi
if ! grep -q "NetworkInterface name=\"$NIC\"" "$SETUP"; then
    echo "$SETUP 에서 NetworkInterface 항목을 찾지 못했습니다. CYCLONEDDS_URI를 직접 확인하세요."
    exit 1
fi

if [[ "${ROS_LOCALHOST_ONLY:-0}" == 1 || "${ROS_DOMAIN_ID:-0}" != 0 ]]; then
    echo "주의: ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-} 상태에서는 Go2 Topic이 보이지 않을 수 있습니다."
fi

source "$SETUP"
ros2 daemon stop >/dev/null 2>&1 || true
echo "/sportmodestate 수신 확인 중(최대 20초)..."
if ! timeout 20 ros2 topic echo /sportmodestate --once >/dev/null; then
    echo "Go2 Topic을 받지 못했습니다. ping은 되므로 setup.sh의 NIC/RMW 설정을 확인하세요."
    exit 1
fi
echo "연결 확인 완료. 주요 Topic:"
ros2 topic list | grep -E '^/(sportmodestate|utlidar/cloud|utlidar/robot_odom)$' || true
echo "새 터미널에서는 먼저 'source $SETUP'를 실행하세요."
