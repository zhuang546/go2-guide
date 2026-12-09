#!/usr/bin/env bash
# [수업용 머신 / 처음 1번] Docker Engine을 설치하고、sudo 없이 docker를 쓸 수 있게 한다。
#   bash scripts/classroom/1_install_docker.sh
# 이미 Docker가 있으면 설치는 건너뛰고 docker 그룹 추가와 xhost 확인만 한다。
# 끝나면 한 번 로그아웃 후 다시 로그인한다（docker 그룹이 적용되도록）。
set -eo pipefail
# shellcheck disable=SC1091
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if command -v docker >/dev/null 2>&1; then
    say "Docker가 이미 있습니다: $(docker --version 2>/dev/null || echo '버전 확인 실패')"
else
    say "Docker 공식 저장소에서 Docker Engine을 설치합니다（sudo 비밀번호가 필요합니다）。"
    sudo apt-get update
    sudo apt-get install -y ca-certificates curl
    sudo install -m 0755 -d /etc/apt/keyrings
    sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
    sudo chmod a+r /etc/apt/keyrings/docker.asc
    codename="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")"
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $codename stable" \
        | sudo tee /etc/apt/sources.list.d/docker.list >/dev/null
    sudo apt-get update
    sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin
fi

# RViz 창을 띄울 때 쓰는 xhost
if ! command -v xhost >/dev/null 2>&1; then
    say "xhost를 설치합니다（RViz 창 표시용）。"
    sudo apt-get install -y x11-xserver-utils
fi

if id -nG "$USER" | tr ' ' '\n' | grep -qx docker; then
    say "이미 docker 그룹입니다。"
    docker info >/dev/null 2>&1 && say "sudo 없이 docker를 쓸 수 있습니다。다음: bash scripts/classroom/2_setup_nic.sh" \
        || say "docker 그룹은 있지만 아직 적용되지 않았습니다。로그아웃 후 다시 로그인해 주세요。"
else
    sudo usermod -aG docker "$USER"
    say "docker 그룹에 추가했습니다。**로그아웃 후 다시 로그인**한 다음 bash scripts/classroom/2_setup_nic.sh 로 진행해 주세요。"
fi
