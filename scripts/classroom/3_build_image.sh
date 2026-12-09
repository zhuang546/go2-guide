#!/usr/bin/env bash
# [수업용 머신 / 처음 1번、의존 패키지를 바꿨을 때 다시] Docker 이미지 go2-guide:humble을 만든다。
#   bash scripts/classroom/3_build_image.sh
# 인터넷이 필요하고 10〜20분 걸린다。ROS 2 Humble・Nav2・RViz・unitree_ros2・Python 패키지가 모두 이미지 안에 들어간다。
# 레포의 코드는 이미지에 넣지 않으므로、git pull로 코드만 바뀐 경우에는 다시 만들 필요가 없다。
set -eo pipefail
# shellcheck disable=SC1091
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

need_docker
say "이미지 $IMAGE 를 만듭니다（$(uname -m)、10〜20분）。"
started=$SECONDS
docker build -t "$IMAGE" -f "$CLASSROOM_DIR/Dockerfile" "$CLASSROOM_DIR"
say "완료했습니다（$(( (SECONDS - started) / 60 ))분）。다음: bash scripts/classroom/4_run_guide.sh G07 G03 --plan-only"
