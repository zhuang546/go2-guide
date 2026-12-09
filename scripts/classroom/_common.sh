# scripts/classroom/의 스크립트들이 공통으로 쓰는 함수（source해서 사용。직접 실행하지 않음）。

CLASSROOM_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd -- "$CLASSROOM_DIR/../.." && pwd)"
IMAGE="${GO2_DOCKER_IMAGE:-go2-guide:humble}"
LOCAL_ENV="$REPO/scripts/go2_local.env"
GO2_PC_IP="${GO2_PC_IP:-192.168.123.222}"

say() { printf '[classroom] %s\n' "$*"; }
fail() { printf '[classroom] 중지: %s\n' "$*" >&2; exit 2; }

# scripts/go2_local.env（또는 환경변수）의 GO2_NETWORK_INTERFACE를 읽는다。
read_nic() {
    local nic="${GO2_NETWORK_INTERFACE:-}"
    if [[ -z "$nic" && -f "$LOCAL_ENV" ]]; then
        nic="$(sed -n 's/^[[:space:]]*GO2_NETWORK_INTERFACE[[:space:]]*=[[:space:]]*["'\'']\{0,1\}\([A-Za-z0-9_.:-]*\).*/\1/p' "$LOCAL_ENV" | tail -n 1)"
    fi
    [[ -n "$nic" ]] || fail "scripts/go2_local.env에 GO2_NETWORK_INTERFACE=<LAN 어댑터의 NIC 이름>을 적어 주세요（ip -br link로 확인）。"
    ip link show dev "$nic" >/dev/null 2>&1 \
        || fail "NIC「$nic」가 이 머신에 없습니다。LAN 어댑터를 꽂았는지、ip -br link의 이름과 같은지 확인해 주세요。"
    printf '%s' "$nic"
}

# sudo 없이 docker를 쓸 수 있는지 확인한다。
need_docker() {
    command -v docker >/dev/null 2>&1 || fail "Docker가 없습니다。먼저 bash scripts/classroom/1_install_docker.sh 를 실행해 주세요。"
    if ! docker info >/dev/null 2>&1; then
        fail "sudo 없이 docker를 쓸 수 없습니다。1_install_docker.sh 실행 후 로그아웃·로그인했는지 확인해 주세요（임시로는 newgrp docker）。"
    fi
}

need_image() {
    docker image inspect "$IMAGE" >/dev/null 2>&1 \
        || fail "이미지 $IMAGE 가 없습니다。먼저 bash scripts/classroom/3_build_image.sh 를 실행해 주세요。"
}

# 컨테이너 실행 옵션을 DOCKER_ARGS 배열에 만든다。$1=컨테이너 이름、$2=NIC
make_docker_args() {
    local name="$1" nic="$2" group
    DOCKER_ARGS=(
        --rm -it --name "$name"
        --network host --ipc host
        # 레포 폴더에 생기는 파일（빌드 결과·로그·음성 WAV）이 내 계정 소유가 되도록 같은 uid/gid로 실행
        --user "$(id -u):$(id -g)"
        -e HOME=/tmp/go2home -e USER="${USER:-go2}" -e XDG_RUNTIME_DIR=/tmp/go2home/runtime
        -v "$REPO:/workspace" -w /workspace
        -e GO2_NETWORK_INTERFACE="$nic"
        # 호스트에서 직접 빌드한 결과（navigation/ros2_ws/install）와 섞이지 않게 컨테이너 전용 위치에 빌드
        -e GO2_COLCON_BASE=/workspace/navigation/.docker_colcon
    )
    # RViz 창（X11）。Ubuntu 24.04의 Wayland에서도 XWayland로 표시된다。
    if [[ -n "${DISPLAY:-}" ]]; then
        DOCKER_ARGS+=(-e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
    fi
    if [[ -e /dev/dri ]]; then
        DOCKER_ARGS+=(--device /dev/dri)
        for group in video render; do
            getent group "$group" >/dev/null && DOCKER_ARGS+=(--group-add "$(getent group "$group" | cut -d: -f3)")
        done
    fi
    if [[ "${GO2_SOFTWARE_GL:-0}" == 1 ]]; then
        DOCKER_ARGS+=(-e LIBGL_ALWAYS_SOFTWARE=1)
    fi
}

# 컨테이너의 RViz가 이 화면에 창을 띄울 수 있게 허용한다。
allow_display() {
    if [[ -z "${DISPLAY:-}" ]]; then
        say "경고: DISPLAY가 없습니다（SSH 접속 등）。RViz 창은 뜨지 않습니다。머신의 화면에서 터미널을 열어 실행해 주세요。"
        return 0
    fi
    if command -v xhost >/dev/null 2>&1; then
        xhost +local: >/dev/null 2>&1 || say "경고: xhost +local: 실패。RViz 창이 뜨지 않으면 화면의 터미널에서 실행해 주세요。"
    else
        say "경고: xhost가 없습니다（sudo apt install x11-xserver-utils）。RViz 창이 뜨지 않을 수 있습니다。"
    fi
}

# 컨테이너 안에서 먼저 실행할 준비（홈 폴더、YOLO 가중치）
CONTAINER_PREP='mkdir -p "$HOME" "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR"; [ -f yolo11n.pt ] || cp /opt/go2/yolo11n.pt .'
