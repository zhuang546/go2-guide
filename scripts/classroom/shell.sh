#!/usr/bin/env bash
# [수업용 머신 / 필요할 때] 같은 컨테이너 환경의 bash를 연다（ROS 환경은 읽어 둔 상태）。
#   bash scripts/classroom/shell.sh
# 안에서 예: ros2 topic list、ros2 run go2_guide guide --help、테스트 실행（scripts/classroom/README.md）。
# exit로 나온다。4_run_guide.sh와 동시에 열어도 된다（같은 네트워크·같은 레포）。
set -eo pipefail
# shellcheck disable=SC1091
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

need_docker
need_image
nic="$(read_nic)"
allow_display
make_docker_args "go2-guide-shell-$$" "$nic"
exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" \
    bash -c "$CONTAINER_PREP"'; exec bash --rcfile scripts/classroom/container_bashrc -i'
