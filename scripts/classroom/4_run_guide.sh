#!/usr/bin/env bash
# [수업용 머신 / 시연할 때마다] 컨테이너 안에서 Go2 안내（scripts/run_guide.sh）를 실행한다。
#   bash scripts/classroom/4_run_guide.sh G07 G03 --plan-only   # 경로 계산·RViz만（기체는 움직이지 않음）
#   bash scripts/classroom/4_run_guide.sh G07 G03               # 실제 주행
#   bash scripts/classroom/4_run_guide.sh G07 G03 --dry-run    # Go2 없이 확인（실행할 명령만 표시）
#   GO2_SOFTWARE_GL=1 bash scripts/classroom/4_run_guide.sh ... # RViz 화면이 깨지거나 뜨지 않을 때
# 옵션은 run_guide.sh와 같다（--help）。종료는 Ctrl+C。
# 터미널 창을 닫아도 컨테이너에 Ctrl+C와 같은 신호를 보내 안내 프로그램（로봇）을 멈춘다。
# 레포 폴더를 그대로 연결하므로 interaction/go2_voice/.env、scripts/go2_local.env를 그대로 쓴다。
set -eo pipefail
# shellcheck disable=SC1091
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

NAME=go2-guide

# --dry-run·--help는 Go2·LAN 없이 실행할 수 있다（로봇을 움직이지 않음）。
offline=0
for arg in "$@"; do
    case "$arg" in -h|--help|--dry-run) offline=1 ;; esac
done

need_docker
need_image
if (( offline )); then
    nic="$(nic_name)"   # NIC가 없거나 미설정이어도 진행（이름만 넘긴다）
else
    nic="$(read_nic)"
    addrs="$(ip -4 -o addr show dev "$nic" 2>/dev/null || true)"
    if [[ "$addrs" != *" 192.168.123."* ]]; then
        ip -br addr show dev "$nic" >&2
        fail "$nic 에 192.168.123.x 주소가 없습니다。먼저 bash scripts/classroom/2_setup_nic.sh 를 실행하고、LAN 케이블이 Go2에 연결되어 있는지 확인해 주세요。Go2 없이 확인하려면 --dry-run 을 붙여 주세요。"
    fi
fi
[[ -f "$REPO/interaction/go2_voice/.env" ]] \
    || say "경고: interaction/go2_voice/.env가 없습니다。음성 없이 실행하려면 --voice none 을 붙여 주세요。"
check_leftover_container "$NAME"
allow_display
make_docker_args "$NAME" "$nic"
[[ "$(gl_mode)" == software && -z "${GO2_SOFTWARE_GL:-}" ]] \
    && say "NVIDIA 드라이버가 있어 RViz를 CPU로 그립니다（그래픽 카드로 그리려면 GO2_SOFTWARE_GL=0）。"
say "컨테이너에서 실행합니다: scripts/run_guide.sh $*（NIC ${nic:-없음}）"

# 터미널 창을 닫거나（SIGHUP）종료 신호를 받으면 docker 클라이언트만 끝나고 컨테이너（로봇 주행）는 남는다。
# 그때 컨테이너에 Ctrl+C와 같은 SIGINT를 보내 정상 종료시킨다。창이 닫힌 뒤이므로 출력하지 않는다。
on_hangup() {
    trap '' HUP INT TERM
    exec >/dev/null 2>&1
    stop_container "$NAME" 15
    exit 129
}
trap on_hangup HUP TERM

# Go2에 ping이 닿는지、음성 접속구가 열렸는지는 컨테이너 안의 run_guide.sh가 확인한다。
# exec 하지 않는다（위의 trap이 동작하도록）。
set +e
docker run "${DOCKER_ARGS[@]}" "$IMAGE" \
    bash -c "$CONTAINER_PREP"'; exec bash scripts/run_guide.sh "$@"' run_guide "$@"
status=$?
exit "$status"
