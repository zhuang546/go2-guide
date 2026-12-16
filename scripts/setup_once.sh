#!/usr/bin/env bash
# cloneした後に一度だけ実行する（何度実行しても、済んでいる手順は飛ばす）。
#   bash scripts/setup_once.sh            # 足りないaptパッケージは確認してから入れる
#   bash scripts/setup_once.sh --yes      # 確認せずに入れる
#   bash scripts/setup_once.sh --no-apt   # aptは確認だけ（sudoを使わない）
# 行うこと：aptパッケージ → unitree_ros2 → navigation/.venv と依存 → 各自の設定（NIC）
#           → interaction/go2_voice/.env の確認 → YOLOの重み → ビルド → 日本語の案内音声
# 終わったら：bash scripts/run_guide.sh D10 F03
set -eo pipefail

assume_yes=0
use_apt=1
for arg in "$@"; do
    case "$arg" in
        -y|--yes) assume_yes=1 ;;
        --no-apt) use_apt=0 ;;
        -h|--help) sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "不明な引数: $arg（--yes / --no-apt）" >&2; exit 2 ;;
    esac
done

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$script_dir/.." && pwd)"
venv="$repo/navigation/.venv"
local_env="$script_dir/go2_local.env"
voice_env="$repo/interaction/go2_voice/.env"
warnings=()

step() { printf '\n==== %s ====\n' "$*"; }
note() { printf '  %s\n' "$*"; }
warn() { printf '  注意: %s\n' "$*"; warnings+=("$*"); }
ask() {  # ask "質問" → 0=はい
    (( assume_yes )) && return 0
    [[ -t 0 ]] || return 1
    local reply
    read -r -p "  $1 [y/N] " reply
    [[ "$reply" =~ ^[Yy] ]]
}

# 仮想環境が有効な端末から実行しても、システムのPythonでunitree_ros2をビルドできるようにする。
if [[ -n "${VIRTUAL_ENV:-}" ]]; then
    PATH="${PATH//$VIRTUAL_ENV\/bin:/}"
    unset VIRTUAL_ENV
fi

step "1/8 OSとROS 2 Humble"
# shellcheck disable=SC1091
source /etc/os-release
note "Ubuntu ${VERSION_ID:-?} / $(uname -m)"
[[ "${VERSION_ID:-}" == "22.04" ]] || warn "Ubuntu 22.04を前提にしています（現在 ${VERSION_ID:-不明}）"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ROS 2 Humbleが見つかりません。公式手順で先にインストールしてください:" >&2
    echo "  https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html" >&2
    exit 1
fi
note "ROS 2 Humble: OK"

step "2/8 aptパッケージ"
apt_packages=(
    git python3-venv python3-pip python3-colcon-common-extensions python3-yaml python3-pil
    ros-humble-rmw-cyclonedds-cpp ros-humble-rosidl-generator-dds-idl libyaml-cpp-dev
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-pointcloud-to-laserscan ros-humble-rviz2
    gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav
    python3-gi gir1.2-gst-plugins-base-1.0
    ffmpeg alsa-utils fonts-noto-cjk portaudio19-dev python3-dev
)
missing=()
for package in "${apt_packages[@]}"; do
    dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -q "install ok installed" || missing+=("$package")
done
if (( ${#missing[@]} == 0 )); then
    note "すべて導入済み"
else
    note "未導入: ${missing[*]}"
    if (( use_apt )) && ask "sudo apt installで導入しますか？"; then
        sudo apt update
        sudo apt install -y "${missing[@]}"
    else
        warn "aptパッケージが未導入です: sudo apt install ${missing[*]}"
    fi
fi

step "3/8 unitree_ros2（Go2のTopic型）"
unitree_dir="${UNITREE_ROS2_DIR:-}"
if [[ -z "$unitree_dir" && -f "$local_env" ]]; then
    unitree_dir="$(sed -n 's/^[[:space:]]*UNITREE_ROS2_DIR=//p' "$local_env" | tail -1)"
    unitree_dir="${unitree_dir/#\~/$HOME}"
fi
unitree_dir="${unitree_dir:-$HOME/unitree_ros2}"
if [[ -f "$unitree_dir/cyclonedds_ws/install/setup.bash" ]]; then
    note "導入済み: $unitree_dir"
else
    if [[ ! -d "$unitree_dir" ]]; then
        git clone https://github.com/unitreerobotics/unitree_ros2 "$unitree_dir"
    fi
    note "ビルドします（数分かかります）: $unitree_dir/cyclonedds_ws"
    (source /opt/ros/humble/setup.bash && cd "$unitree_dir/cyclonedds_ws" && colcon build) \
        || warn "unitree_ros2のビルドに失敗しました。navigation/MANUAL.mdの手順を確認してください"
fi

step "4/8 Pythonの仮想環境（navigation/.venv）"
if [[ ! -x "$venv/bin/python" ]]; then
    # ROS 2のrclpyを使うため、システムのPython 3.10と--system-site-packagesで作る。
    if command -v uv >/dev/null 2>&1; then
        uv venv --python /usr/bin/python3 --system-site-packages "$venv"
    else
        /usr/bin/python3 -m venv --system-site-packages "$venv"
    fi
    note "作成しました: $venv"
else
    note "既存: $venv"
fi
if ! grep -qi '^include-system-site-packages *= *true' "$venv/pyvenv.cfg"; then
    warn "navigation/.venvが--system-site-packagesなしで作られています。削除して再実行してください（rm -rf navigation/.venv）"
fi
requirements=(-r "$repo/navigation/requirements.txt" -r "$repo/interaction/go2_voice/requirements.txt"
              -r "$repo/interaction/LLM/requirements.txt")
if command -v uv >/dev/null 2>&1; then
    uv pip install --python "$venv/bin/python" "${requirements[@]}"
else
    "$venv/bin/python" -m pip install "${requirements[@]}"
fi
# rclpyはROS 2（/opt/ros/humble）から読むので、ROSの環境を読み込んで確認する。
(source /opt/ros/humble/setup.bash && "$venv/bin/python" -c 'import rclpy, ultralytics, unitree_webrtc_connect, dotenv') \
    && note "rclpy・ultralytics・unitree_webrtc_connect: OK" \
    || warn "仮想環境のPythonで必要なモジュールを読み込めません（上のエラーを確認）"

step "5/8 各自の設定（scripts/go2_local.env、Gitに入らない）"
if [[ ! -f "$local_env" ]]; then
    cp "$script_dir/go2_local.env.example" "$local_env"
    note "作成しました: $local_env"
fi
current_nic="$(sed -n 's/^[[:space:]]*GO2_NETWORK_INTERFACE=//p' "$local_env" | tail -1)"
if [[ -n "${GO2_NETWORK_INTERFACE:-}" ]]; then
    note "環境変数のNICを使います: $GO2_NETWORK_INTERFACE"
elif [[ -n "$current_nic" ]]; then
    note "NIC: $current_nic"
else
    detected="$(ip -4 -o addr show 2>/dev/null | awk 'index($4, "192.168.123.") == 1 {print $2; exit}')"
    detected="${detected:-$(ip -br link 2>/dev/null | awk '$1 ~ /^enx/ {print $1; exit}')}"
    note "Go2と有線接続したNIC（USB-LANは通常 enx...）:"
    ip -br link | sed 's/^/    /'
    nic=""
    if [[ -t 0 ]] && (( ! assume_yes )); then
        read -r -p "  NIC名を入力（Enterで「${detected:-空欄}」）: " nic
    fi
    nic="${nic:-$detected}"
    if [[ -n "$nic" ]]; then
        sed -i "s/^[[:space:]]*GO2_NETWORK_INTERFACE=.*/GO2_NETWORK_INTERFACE=$nic/" "$local_env"
        note "保存しました: GO2_NETWORK_INTERFACE=$nic"
    else
        warn "NIC名が未設定です。$local_env の GO2_NETWORK_INTERFACE に書いてください（Go2接続後は自動検出もします）"
    fi
fi

step "6/8 Go2の接続・音声の設定（interaction/go2_voice/.env、Gitに入らない）"
if [[ ! -f "$voice_env" ]]; then
    cp "$repo/interaction/go2_voice/.env.example" "$voice_env"
    note "作成しました: $voice_env"
fi
for key in UNITREE_AES_128_KEY OPENROUTER_API_KEY; do
    if ! grep -Eq "^[[:space:]]*$key=[^[:space:]]+" "$voice_env"; then
        warn "$voice_env の $key が空です。チームで共有された値を記入してください"
    fi
done

step "7/8 YOLOの重み（yolo11n-seg.pt）"
if [[ -f "$repo/yolo11n-seg.pt" ]]; then
    note "既存: $repo/yolo11n-seg.pt"
else
    (cd "$repo" && "$venv/bin/python" -c "from ultralytics import YOLO; YOLO('yolo11n-seg.pt')") \
        && note "ダウンロードしました: $repo/yolo11n-seg.pt" \
        || warn "yolo11n-seg.ptをダウンロードできませんでした（初回実行時に再試行されます。ネットワークを確認）"
fi

step "8/8 ビルドと日本語の案内音声"
set +e
# shellcheck disable=SC1091
source "$script_dir/env_go2.sh"
env_status=$?
if (( env_status == 0 )) && go2_build_if_needed; then
    note "ビルド: OK（go2_perception・go2_guide）"
else
    warn "環境の読み込みまたはビルドに失敗しました（上の出力を確認）"
fi
if (cd "$repo" && python -B -m integration.guide_voice check >/dev/null 2>&1); then
    note "案内音声: 作成済み"
elif grep -Eq "^[[:space:]]*OPENROUTER_API_KEY=[^[:space:]]+" "$voice_env" && command -v ffmpeg >/dev/null 2>&1; then
    note "案内音声を作成します（OpenRouter TTS）"
    (cd "$repo" && python -B -m integration.guide_voice prepare) \
        || warn "案内音声を作成できませんでした。キーとネットワークを確認し、ros2 run go2_guide guide_voice prepare を実行してください"
else
    warn "案内音声が未作成です。.envにOPENROUTER_API_KEYを記入し、ffmpegを入れてから bash scripts/setup_once.sh を再実行してください"
    warn "（音声なしで走る場合は bash scripts/run_guide.sh D10 F03 --voice none）"
fi
set -e

printf '\n==== 完了 ====\n'
if (( ${#warnings[@]} )); then
    echo "確認が必要な項目:"
    printf '  - %s\n' "${warnings[@]}"
fi
cat <<'EOF'
次の手順:
  1. Go2と有線で接続する（Parallels: bash scripts/go2_connect_parallels.sh <NIC名>）
  2. Go2の基準点を出発マットの中心に置き、向きを合わせて止める（既定は図の右向き=0度）
  3. bash scripts/run_guide.sh D10 F03
     まず --plan-only で経路計算だけ試すと安全です。同じ端末で続けて使う場合は source scripts/env_go2.sh
EOF
