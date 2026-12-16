# Go2案内ロボットの実行環境を今の端末に読み込む（sourceで使う。bashで実行しない）。
#
#   source scripts/env_go2.sh
#   ros2 run go2_guide guide D10 F03                  # 以後この端末で続けて使える
#   go2_build_if_needed                                  # ソースを変えたら（未ビルド・古い場合だけビルド）
#
# 読み込む順：ローカル設定（scripts/go2_local.env）→ ROS 2 Humble → unitree_ros2 → navigation/.venv
#             → Cyclone DDSのNIC設定 → navigation/ros2_ws/install
# NIC名は環境変数GO2_NETWORK_INTERFACE、scripts/go2_local.env、192.168.123.xのアドレスを持つNICの順に決める。
# 成功で0、ROS・venvがない場合は1を返す（NICが見つからないだけなら警告して0）。
# 環境変数で場所を変えられる（Docker用。scripts/classroom/）：GO2_VENV（既定 navigation/.venv）、
# GO2_COLCON_BASE（build/install/logを置く場所。既定 navigation/ros2_ws）。

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "このファイルは source scripts/env_go2.sh で読み込んでください。" >&2
    exit 2
fi

_go2_say() { printf '[go2] %s\n' "$*" >&2; }

# KEY=VALUE形式のローカル設定を読む。既に環境変数にある値は上書きしない。~と$HOMEだけ展開する。
_go2_load_local() {
    local file="$1" line key value
    [[ -f "$file" ]] || return 0
    while IFS= read -r line || [[ -n "$line" ]]; do
        line="${line%%#*}"
        line="${line#"${line%%[![:space:]]*}"}"
        line="${line%"${line##*[![:space:]]}"}"
        [[ "$line" == *=* ]] || continue
        key="${line%%=*}"
        value="${line#*=}"
        [[ "$key" =~ ^[A-Za-z_][A-Za-z0-9_]*$ ]] || continue
        value="${value#[\"\']}"
        value="${value%[\"\']}"
        value="${value/#\~/$HOME}"
        value="${value//\$HOME/$HOME}"
        if [[ -z "${!key:-}" && -n "$value" ]]; then
            export "$key=$value"
        fi
    done < "$file"
}

# Go2と接続したNICを決め、Cyclone DDSをそのNICに限定する。
_go2_resolve_nic() {
    local nic="${GO2_NETWORK_INTERFACE:-}" prefix="${GO2_SUBNET_PREFIX:-192.168.123.}"
    if [[ -z "$nic" ]]; then
        nic="$(ip -4 -o addr show 2>/dev/null | awk -v p="$prefix" 'index($4, p) == 1 {print $2; exit}')"
        if [[ -n "$nic" ]]; then
            _go2_say "Go2のNICを自動検出しました: $nic（${prefix}x のアドレス）"
        fi
    fi
    if [[ -z "$nic" ]]; then
        unset GO2_NETWORK_INTERFACE
        _go2_say "警告: Go2と接続したNICが分かりません。scripts/go2_local.env の GO2_NETWORK_INTERFACE に設定するか、"
        _go2_say "      export GO2_NETWORK_INTERFACE=<NIC名> を実行してください（ip -br link で確認）。"
        return 0
    fi
    if [[ ! "$nic" =~ ^[A-Za-z0-9_.:-]+$ ]] || ! ip link show dev "$nic" >/dev/null 2>&1; then
        unset GO2_NETWORK_INTERFACE
        _go2_say "警告: NIC「$nic」がこのPCにありません。USB-LANの接続（Parallelsの接続先）と名前を確認してください。"
        ip -br link >&2
        return 0
    fi
    export GO2_NETWORK_INTERFACE="$nic"
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${nic}\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
}

# go2_perception・go2_guideが未ビルド、またはソースがビルドより新しければcolconでビルドする。
go2_build_if_needed() {
    local ws="$GO2_GUIDE_REPO/navigation/ros2_ws" py="$GO2_VENV_DIR/bin/python"
    local base="${GO2_COLCON_BASE:-$GO2_GUIDE_REPO/navigation/ros2_ws}" pkg stamp started need=() paths=()
    if [[ -n "${GO2_COLCON_BASE:-}" ]]; then
        paths=(--build-base "$base/build" --install-base "$base/install")
    fi
    for pkg in go2_perception go2_guide; do
        stamp="$base/install/$pkg/.go2_build_stamp"
        if [[ ! -f "$stamp" ]] || [[ -n "$(find "$ws/src/$pkg" -type f -newer "$stamp" \
                ! -path '*/__pycache__/*' ! -path '*/.pytest_cache/*' ! -name '*.pyc' -print -quit)" ]]; then
            need+=("$pkg")
        fi
    done
    (( ${#need[@]} == 0 )) && return 0
    if ! "$py" -c 'import colcon_core' 2>/dev/null; then
        _go2_say "colconがありません: sudo apt install python3-colcon-common-extensions"
        return 1
    fi
    _go2_say "ビルドします: ${need[*]}"
    started="$(mktemp)"
    # 仮想環境のPythonでビルドし、ros2 run/launchがultralytics等を使えるようにする。
    if ! (cd "$ws" && "$py" -m colcon ${GO2_COLCON_BASE:+--log-base "$base/log"} build --symlink-install \
            "${paths[@]}" --packages-select "${need[@]}"); then
        rm -f "$started"
        _go2_say "ビルドに失敗しました。上の出力と ${base}/log/latest_build を確認してください。"
        return 1
    fi
    for pkg in "${need[@]}"; do
        touch -r "$started" "$base/install/$pkg/.go2_build_stamp"
    done
    rm -f "$started"
    # shellcheck disable=SC1091
    source "$base/install/setup.bash"
}

_go2_env_main() {
    local script_dir repo unitree
    script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
    repo="$(cd -- "$script_dir/.." && pwd)"
    export GO2_GUIDE_REPO="$repo"
    _go2_load_local "$script_dir/go2_local.env"

    if [[ ! -f /opt/ros/humble/setup.bash ]]; then
        _go2_say "ROS 2 Humbleがありません（/opt/ros/humble）。公式手順で先にインストールしてください。"
        return 1
    fi
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash

    unitree="${UNITREE_ROS2_DIR:-$HOME/unitree_ros2}/cyclonedds_ws/install/setup.bash"
    if [[ -f "$unitree" ]]; then
        # shellcheck disable=SC1090
        source "$unitree"
    else
        _go2_say "警告: unitree_ros2がありません（$unitree）。Go2のTopic型が使えません。bash scripts/setup_once.sh を実行してください。"
    fi

    export GO2_VENV_DIR="${GO2_VENV:-$repo/navigation/.venv}"
    if [[ ! -x "$GO2_VENV_DIR/bin/python" ]]; then
        _go2_say "$GO2_VENV_DIR がありません。先に bash scripts/setup_once.sh を実行してください。"
        return 1
    fi
    if [[ "${VIRTUAL_ENV:-}" != "$GO2_VENV_DIR" ]]; then
        # shellcheck disable=SC1091
        source "$GO2_VENV_DIR/bin/activate"
    fi

    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_LOCALHOST_ONLY=0
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
    _go2_resolve_nic

    # HTTPプロキシが設定されたPC（大学のネットワーク。WSLはWindowsの設定を引き継ぐ）では、Go2への接続要求
    # （http://<Go2>:9991/con_notify）までプロキシへ送られ、503で失敗する。Go2と自分のPCはプロキシを通さない。
    local direct="${GO2_ROBOT_IP:-192.168.123.161},${GO2_SUBNET_PREFIX:-192.168.123.}0/24,127.0.0.1,localhost"
    export NO_PROXY="${NO_PROXY:+$NO_PROXY,}$direct"
    export no_proxy="${no_proxy:+$no_proxy,}$direct"

    local install="${GO2_COLCON_BASE:-$repo/navigation/ros2_ws}/install"
    if [[ -f "$install/setup.bash" ]]; then
        # shellcheck disable=SC1091
        source "$install/setup.bash"
    fi
    _go2_say "環境を読み込みました（NIC: ${GO2_NETWORK_INTERFACE:-未設定}、ROS_DOMAIN_ID: $ROS_DOMAIN_ID）。"
}

_go2_env_main
