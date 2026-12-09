#!/usr/bin/env bash
# [수업용 머신 / 처음 1번] Go2와 연결한 LAN 어댑터에 IPv4 주소를 고정한다（NetworkManager의 nmcli 사용）。
#   bash scripts/classroom/2_setup_nic.sh          # 현재 설정을 보여 주고 확인 후 변경
#   bash scripts/classroom/2_setup_nic.sh --yes    # 묻지 않고 변경
# NIC 이름은 scripts/go2_local.env의 GO2_NETWORK_INTERFACE에서 읽는다。
# 주소는 192.168.123.222/24（GO2_PC_IP로 변경 가능）。Go2는 192.168.123.161。
# 연결 프로필「go2-lan」으로 저장되어 재부팅·케이블 재연결 후에도 자동으로 적용된다。
# 기본 경로（인터넷）는 이 NIC로 보내지 않으므로 Wi-Fi 등의 인터넷은 그대로 쓸 수 있다。
set -eo pipefail
# shellcheck disable=SC1091
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

yes=0
[[ "${1:-}" == "--yes" ]] && yes=1
nic="$(read_nic)"
profile=go2-lan

say "NIC: $nic（scripts/go2_local.env）"
say "현재 주소:"
ip -br addr show dev "$nic"
if ip -4 -o addr show dev "$nic" | grep -q " ${GO2_PC_IP}/24 "; then
    say "이미 $GO2_PC_IP/24 가 설정되어 있습니다。변경할 필요가 없습니다。"
    exit 0
fi

command -v nmcli >/dev/null 2>&1 || fail "nmcli가 없습니다（NetworkManager）。임시로는 sudo ip addr add $GO2_PC_IP/24 dev $nic"
state="$(nmcli -t -f DEVICE,STATE device status | awk -F: -v n="$nic" '$1 == n {print $2}')"
if [[ "$state" == "unmanaged" || -z "$state" ]]; then
    fail "$nic 는 NetworkManager가 관리하지 않습니다（$state）。임시로는 sudo ip addr add $GO2_PC_IP/24 dev $nic && sudo ip link set $nic up"
fi
say "이 NIC의 기존 연결 프로필:"
nmcli -t -f NAME,DEVICE,TYPE connection show | awk -F: -v n="$nic" '$2 == n {print "  " $1 " (" $3 ")"}'

say "다음과 같이 설정합니다: 프로필 $profile、$nic、$GO2_PC_IP/24 고정、게이트웨이 없음、IPv6 끔、자동 연결"
if (( ! yes )); then
    read -r -p "진행할까요? [y/N] " answer
    [[ "$answer" =~ ^[Yy] ]] || { say "취소했습니다。"; exit 1; }
fi

if nmcli -t -f NAME connection show | grep -qx "$profile"; then
    sudo nmcli connection delete "$profile" >/dev/null
fi
sudo nmcli connection add type ethernet ifname "$nic" con-name "$profile" \
    ipv4.method manual ipv4.addresses "$GO2_PC_IP/24" ipv4.never-default yes \
    ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 100 >/dev/null
if sudo nmcli connection up "$profile"; then
    say "설정했습니다:"
    ip -br addr show dev "$nic"
    if ping -c 2 -W 1 192.168.123.161 >/dev/null 2>&1; then
        say "Go2（192.168.123.161）가 응답합니다。다음: bash scripts/classroom/3_build_image.sh"
    else
        say "Go2가 응답하지 않습니다。Go2 전원과 LAN 케이블을 확인해 주세요（설정은 저장되었습니다）。"
    fi
else
    say "프로필은 저장했지만 지금 활성화하지 못했습니다（케이블 미연결 등）。LAN 케이블을 Go2에 연결하면 자동으로 적용됩니다。"
    say "확인: ip -br addr show dev $nic"
fi
