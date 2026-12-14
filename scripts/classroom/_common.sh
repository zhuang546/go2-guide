# scripts/classroom/의 스크립트들이 공통으로 쓰는 함수（source해서 사용。직접 실행하지 않음）。

CLASSROOM_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd -- "$CLASSROOM_DIR/../.." && pwd)"
IMAGE="${GO2_DOCKER_IMAGE:-go2-guide:humble}"
LOCAL_ENV="$REPO/scripts/go2_local.env"
GO2_PC_IP="${GO2_PC_IP:-192.168.123.222}"

say() { printf '[classroom] %s\n' "$*"; }
fail() { printf '[classroom] 중지: %s\n' "$*" >&2; exit 2; }

# scripts/go2_local.env（또는 환경변수）의 GO2_NETWORK_INTERFACE 값을 출력한다（없으면 빈 문자열）。
nic_name() {
    local nic="${GO2_NETWORK_INTERFACE:-}"
    if [[ -z "$nic" && -f "$LOCAL_ENV" ]]; then
        nic="$(sed -n 's/^[[:space:]]*GO2_NETWORK_INTERFACE[[:space:]]*=[[:space:]]*["'\'']\{0,1\}\([A-Za-z0-9_.:-]*\).*/\1/p' "$LOCAL_ENV")"
        nic="${nic%%$'\n'*}"   # 여러 줄이면 첫 줄（scripts/env_go2.sh와 같은 규칙）
    fi
    printf '%s' "$nic"
}

# NIC 이름을 읽고、설정되어 있으며 이 머신에 있는지 확인한다。
read_nic() {
    local nic
    nic="$(nic_name)"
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
        || fail "이미지 $IMAGE 가 없습니다。미리 빌드한 파일이 있으면 docker load -i <파일>.tar.gz、없으면 bash scripts/classroom/3_build_image.sh 를 실행해 주세요（README 3번）。"
}

# 컨테이너 실행 옵션을 DOCKER_ARGS 배열에 만든다。$1=컨테이너 이름、$2=NIC
make_docker_args() {
    local name="$1" nic="$2" group
    DOCKER_ARGS=(
        --rm -it --name "$name"
        # tini를 PID 1로 두고、받은 신호（Ctrl+C·종료）를 안내 프로그램의 프로세스 그룹 전체에 전달
        --init -e TINI_KILL_PROCESS_GROUP=1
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
    if [[ "$(gl_mode)" == software ]]; then
        # 컨테이너에는 NVIDIA 드라이버의 OpenGL 라이브러리가 없으므로 Mesa（CPU 렌더링）를 쓰게 한다
        DOCKER_ARGS+=(-e LIBGL_ALWAYS_SOFTWARE=1 -e __GLX_VENDOR_LIBRARY_NAME=mesa)
    fi
}

# RViz의 그리기 방식: software（CPU）또는 hardware（그래픽 카드）。
#   GO2_SOFTWARE_GL=1 → software 고정、GO2_SOFTWARE_GL=0 → hardware 고정、
#   미설정 → NVIDIA 독점 드라이버가 있으면 software（컨테이너에서 NVIDIA 가속을 쓸 수 없음）、없으면 hardware。
gl_mode() {
    case "${GO2_SOFTWARE_GL:-}" in
        1) echo software ;;
        0) echo hardware ;;
        *) if [[ -e /proc/driver/nvidia/version ]]; then echo software; else echo hardware; fi ;;
    esac
}

# 시연용 컨테이너가 이전 실행에서 남아 있는지 확인한다。$1=컨테이너 이름
#   실행 중이면 로봇이 아직 움직이고 있을 수 있으므로 멈추는 방법을 안내하고 중지、
#   멈춘 채 남아 있으면 지운다。
check_leftover_container() {
    local name="$1" running
    running="$(docker container inspect -f '{{.State.Running}}' "$name" 2>/dev/null)" || return 0
    if [[ "$running" == true ]]; then
        printf '[classroom] 중지: 이전 실행의 컨테이너「%s」가 아직 실행 중입니다（터미널 창을 닫았을 때 등）。
' "$name" >&2
        printf '[classroom]   로봇이 아직 움직이고 있을 수 있습니다。리모컨으로 먼저 정지시키고、다음을 실행해 주세요:
' >&2
        printf '[classroom]   docker kill --signal INT %s   # 안내 프로그램을 정상 종료（로봇 정지·설정 복원）
' "$name" >&2
        printf '[classroom]   （15초쯤 기다려도 남아 있으면）docker rm -f %s
' "$name" >&2
        exit 2
    fi
    say "이전 실행에서 남은 컨테이너「$name」（정지 상태）를 지웁니다。"
    docker rm -f "$name" >/dev/null
}

# 컨테이너에 SIGINT（Ctrl+C와 같음）를 보내 정상 종료시키고、끝나지 않으면 강제로 멈춘다。
# 터미널 창이 닫혀도 동작하도록 출력은 하지 않는다。$1=컨테이너 이름、$2=기다릴 초（기본 15）
stop_container() {
    local name="$1" wait_s="${2:-15}" i running
    docker kill --signal INT "$name" >/dev/null 2>&1 || return 0
    for (( i = 0; i < wait_s * 2; i++ )); do
        running="$(docker container inspect -f '{{.State.Running}}' "$name" 2>/dev/null)" || return 0
        [[ "$running" == true ]] || return 0
        sleep 0.5
    done
    docker kill "$name" >/dev/null 2>&1 || true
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
CONTAINER_PREP='mkdir -p "$HOME" "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR"; [ -f yolo11n-seg.pt ] || cp /opt/go2/yolo11n-seg.pt .'
