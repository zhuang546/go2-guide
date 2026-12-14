#!/usr/bin/env bash
# [수업용 머신 / 처음 1번] Go2와 연결한 LAN 어댑터에 IPv4 주소를 고정한다（NetworkManager의 nmcli 사용）。
#   bash scripts/classroom/2_setup_nic.sh          # 현재 설정을 보여 주고 확인 후 변경
#   bash scripts/classroom/2_setup_nic.sh --yes    # 묻지 않고 변경（인터넷에 쓰는 NIC면 거부）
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
ip_re="${GO2_PC_IP//./\\.}"   # 정규식에서 점을 글자 그대로 비교

say "NIC: $nic（scripts/go2_local.env）"
say "현재 주소:"
ip -br addr show dev "$nic"

# Wi-Fi 어댑터는 Go2의 유선 LAN이 아니다
if [[ -e "/sys/class/net/$nic/wireless" ]]; then
    fail "$nic 는 Wi-Fi 어댑터입니다。scripts/go2_local.env에 Go2와 케이블로 연결한 LAN 어댑터 이름을 적어 주세요（ip -br link）。"
fi

addrs="$(ip -4 -o addr show dev "$nic" 2>/dev/null || true)"
has_ip=0
grep -Eq "[[:space:]]${ip_re}/24([[:space:]]|$)" <<<"$addrs" && has_ip=1

if ! command -v nmcli >/dev/null 2>&1; then
    if (( has_ip )); then
        say "이미 $GO2_PC_IP/24 가 설정되어 있습니다（nmcli가 없어 재부팅 후에도 유지되는지는 확인하지 못했습니다）。"
        exit 0
    fi
    fail "nmcli가 없습니다（NetworkManager）。임시로는 sudo ip addr add $GO2_PC_IP/24 dev $nic"
fi

# 이미 go2-lan 프로필이 이 NIC에 묶여 있고 주소도 있으면 할 일이 없다
profiles="$(nmcli -t -f NAME connection show 2>/dev/null || true)"
has_profile=0
if grep -Fqx "$profile" <<<"$profiles"; then
    bound="$(nmcli -g connection.interface-name connection show "$profile" 2>/dev/null || true)"
    [[ "$bound" == "$nic" ]] && has_profile=1
fi
if (( has_ip && has_profile )); then
    say "이미 $GO2_PC_IP/24 가 프로필 $profile 로 설정되어 있습니다。변경할 필요가 없습니다。"
    exit 0
fi
if (( has_ip )); then
    say "$GO2_PC_IP/24 는 있지만 이 NIC에 저장된 프로필 $profile 이 없습니다（재부팅하면 사라질 수 있음）。프로필을 만듭니다。"
fi

state="$(nmcli -t -f DEVICE,STATE device status | awk -F: -v n="$nic" '$1 == n {print $2}')"
if [[ "$state" == "unmanaged" || -z "$state" ]]; then
    fail "$nic 는 NetworkManager가 관리하지 않습니다（$state）。임시로는 sudo ip addr add $GO2_PC_IP/24 dev $nic && sudo ip link set $nic up"
fi
say "이 NIC의 기존 연결 프로필:"
nmcli -t -f NAME,DEVICE,TYPE connection show | awk -F: -v n="$nic" '$2 == n {print "  " $1 " (" $3 ")"}'

say "다음과 같이 설정합니다: 프로필 $profile、$nic、$GO2_PC_IP/24 고정、게이트웨이 없음、IPv6 끔、자동 연결"

# 이 NIC가 지금 인터넷（기본 경로）에 쓰이고 있으면、바꾸는 순간 이 머신의 인터넷이 끊긴다
default_route="$(ip route show default dev "$nic" 2>/dev/null || true)"
if [[ -n "$default_route" ]]; then
    printf '[classroom] 경고: %s 는 지금 이 머신의 인터넷 연결（기본 경로）에 쓰이고 있습니다:\n' "$nic" >&2
    printf '[classroom]   %s\n' "$default_route" >&2
    printf '[classroom]   Go2용 USB LAN 어댑터가 아니라 머신 본체의 유선 랜일 수 있습니다。계속하면 이 NIC의 인터넷이 끊깁니다。\n' >&2
    printf '[classroom]   scripts/go2_local.env의 GO2_NETWORK_INTERFACE가 맞는지 ip -br link 로 확인해 주세요。\n' >&2
    if (( yes )); then
        [[ "${GO2_FORCE_NIC:-0}" == 1 ]] \
            || fail "--yes 로는 진행하지 않습니다。정말 이 NIC가 맞다면 GO2_FORCE_NIC=1 을 붙여 실행해 주세요。"
    else
        read -r -p "그래도 이 NIC를 Go2용으로 바꾸려면 YES 를 입력해 주세요: " answer
        [[ "$answer" == YES ]] || { say "취소했습니다。"; exit 1; }
        yes=1   # 위에서 확인했으므로 다시 묻지 않는다
    fi
fi

if (( ! yes )); then
    read -r -p "진행할까요? [y/N] " answer
    [[ "$answer" =~ ^[Yy] ]] || { say "취소했습니다。"; exit 1; }
fi

if grep -Fqx "$profile" <<<"$profiles"; then
    sudo nmcli connection delete "$profile" >/dev/null
fi
sudo nmcli connection add type ethernet ifname "$nic" con-name "$profile" \
    ipv4.method manual ipv4.addresses "$GO2_PC_IP/24" ipv4.never-default yes \
    ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 100 >/dev/null
if sudo nmcli connection up "$profile"; then
    say "설정했습니다:"
    ip -br addr show dev "$nic"
    if ping -c 2 -W 1 192.168.123.161 >/dev/null 2>&1; then
        say "Go2（192.168.123.161）가 응답합니다。다음: 이미지 준비（docker load -i <SSD의 이미지 파일> 또는 bash scripts/classroom/3_build_image.sh、README 3번）"
    else
        say "Go2가 응답하지 않습니다。Go2 전원과 LAN 케이블을 확인해 주세요（설정은 저장되었습니다）。"
    fi
else
    say "프로필은 저장했지만 지금 활성화하지 못했습니다（케이블 미연결 등）。LAN 케이블을 Go2에 연결하면 자동으로 적용됩니다。"
    say "확인: ip -br addr show dev $nic"
fi
