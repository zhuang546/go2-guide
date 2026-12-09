#!/usr/bin/env bash
# [수업용 머신 / 시연할 때마다] 컨테이너 안에서 Go2 안내（scripts/run_guide.sh）를 실행한다。
#   bash scripts/classroom/4_run_guide.sh G07 G03 --plan-only   # 경로 계산·RViz만（기체는 움직이지 않음）
#   bash scripts/classroom/4_run_guide.sh G07 G03 --speed 0.3   # 실제 주행
#   GO2_SOFTWARE_GL=1 bash scripts/classroom/4_run_guide.sh ... # RViz 화면이 깨지거나 뜨지 않을 때
# 옵션은 run_guide.sh와 같다（--help）。종료는 Ctrl+C。
# 레포 폴더를 그대로 연결하므로 interaction/go2_voice/.env、scripts/go2_local.env를 그대로 쓴다。
set -eo pipefail
# shellcheck disable=SC1091
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

need_docker
need_image
nic="$(read_nic)"
if ! ip -4 -o addr show dev "$nic" | grep -q ' 192\.168\.123\.'; then
    ip -br addr show dev "$nic" >&2
    fail "$nic 에 192.168.123.x 주소가 없습니다。먼저 bash scripts/classroom/2_setup_nic.sh 를 실행하고、LAN 케이블이 Go2에 연결되어 있는지 확인해 주세요。"
fi
[[ -f "$REPO/interaction/go2_voice/.env" ]] \
    || say "경고: interaction/go2_voice/.env가 없습니다。음성 없이 실행하려면 --voice none 을 붙여 주세요。"
allow_display
make_docker_args go2-guide "$nic"
say "컨테이너에서 실행합니다: scripts/run_guide.sh $*（NIC $nic）"
# Go2에 ping이 닿는지、음성 접속구가 열렸는지는 컨테이너 안의 run_guide.sh가 확인한다。
exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" \
    bash -c "$CONTAINER_PREP"'; exec bash scripts/run_guide.sh "$@"' run_guide "$@"
