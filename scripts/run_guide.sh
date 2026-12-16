#!/usr/bin/env bash
# Go2案内ロボットの統合起動を1コマンドで行う。
#   bash scripts/run_guide.sh D10                       # D10で待機し、行き先は音声対話で決める（全体の流れのデモ）
#   bash scripts/run_guide.sh D10 --plan-only           # 同じ流れで経路計算だけ（機体は動かない）
#   bash scripts/run_guide.sh D10 F03                   # 対話なしでD10からF03へ
#   bash scripts/run_guide.sh --help
# 環境の読み込み（scripts/env_go2.sh）→ 未ビルド・ソース更新時だけビルド → ros2 run go2_guide guide "$@"。
# 初めての場合は先に bash scripts/setup_once.sh を実行する。
set -o pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$script_dir/env_go2.sh" || exit 2
go2_build_if_needed || exit 2

needs_nic=1
for arg in "$@"; do
    case "$arg" in
        -h|--help|--dry-run|--network-interface|--network-interface=*) needs_nic=0 ;;
    esac
done
if (( needs_nic )) && [[ -z "${GO2_NETWORK_INTERFACE:-}" ]]; then
    echo "中止: Go2と接続したNICが分かりません。次のどれかで指定してください。" >&2
    echo "  echo 'GO2_NETWORK_INTERFACE=<NIC名>' >> scripts/go2_local.env   # 各自のPCに保存（Gitに入らない）" >&2
    echo "  GO2_NETWORK_INTERFACE=<NIC名> bash scripts/run_guide.sh $*" >&2
    echo "NIC名は ip -br link で確認します（Parallelsでは先に bash scripts/go2_connect_parallels.sh <NIC名>）。" >&2
    exit 2
fi

# 案内音声（WAV）が無い・文言が変わった場合は、キーとffmpegがあればここで作る（初回clone後や文言変更後）。
# 作れない場合はそのまま guide に進み、guide が不足内容と対処法を表示して止まる。
voice=go2
auto_voice=1
prev=""
for arg in "$@"; do
    case "$arg" in
        -h|--help|--dry-run) auto_voice=0 ;;
        --voice=*) voice="${arg#--voice=}" ;;
    esac
    [[ "$prev" == "--voice" ]] && voice="$arg"
    prev="$arg"
done
# Go2に届くかを先に確かめる（USB-LANが固まると、LiDAR無受信・音声のWebRTC接続失敗で途中中止になるため）。
# Go2のIPは GO2_ROBOT_IP → interaction/go2_voice/.env の UNITREE_ROBOT_IP → 192.168.123.161 の順。
go2_reachable() {
    local i
    for i in 1 2 3; do
        ping -c 1 -W 1 "$1" >/dev/null 2>&1 && return 0
    done
    return 1
}
go2_port_open() {
    timeout 2 bash -c "exec 3<>/dev/tcp/$1/$2" >/dev/null 2>&1
}
if (( needs_nic )) && [[ "${GO2_SKIP_LINK_CHECK:-0}" != 1 ]]; then
    robot_ip="${GO2_ROBOT_IP:-}"
    if [[ -z "$robot_ip" && -f "$GO2_GUIDE_REPO/interaction/go2_voice/.env" ]]; then
        robot_ip="$(sed -n 's/^[[:space:]]*UNITREE_ROBOT_IP=[[:space:]]*\([0-9.]*\).*/\1/p' \
            "$GO2_GUIDE_REPO/interaction/go2_voice/.env" | tail -n 1)"
    fi
    robot_ip="${robot_ip:-192.168.123.161}"
    if ! go2_reachable "$robot_ip"; then
        echo "中止: Go2（$robot_ip）に ping が届きません（NIC: $GO2_NETWORK_INTERFACE）。" >&2
        echo "  USB-LANアダプタが固まっている・VMから外れている可能性があります。次を確認してください。" >&2
        echo "  1) Parallels のメニュー「デバイス → USB と Bluetooth」でUSB-LANをUbuntuに接続し直す（抜き差しでも可）" >&2
        echo "  2) ip -br addr で $GO2_NETWORK_INTERFACE に 192.168.123.x のアドレスがあるか確認" >&2
        echo "  3) sudo dmesg | grep -iE 'r8152|xhci|timed out' | tail でUSB-LANのエラーを確認" >&2
        echo "  この確認を飛ばす場合: GO2_SKIP_LINK_CHECK=1 bash scripts/run_guide.sh $*" >&2
        exit 2
    fi
    if [[ "$voice" == "go2" || "$voice" == "go2-upload" ]] \
            && ! go2_port_open "$robot_ip" 9991 && ! go2_port_open "$robot_ip" 8081; then
        echo "中止: Go2（$robot_ip）にpingは届きますが、音声用のWebRTC接続口（9991/8081）が開いていません。" >&2
        echo "  Go2の起動直後なら1分ほど待って再実行してください。スマホのUnitreeアプリが接続中なら切断してください" >&2
        echo "  （Go2のWebRTCは同時に1つだけ）。音声なしで走る場合は --voice none を付けます。" >&2
        exit 2
    fi
fi

if (( auto_voice )) && [[ "$voice" != "none" ]] \
        && ! (cd "$GO2_GUIDE_REPO" && python -B -m integration.guide_voice check >/dev/null 2>&1); then
    # OpenRouterのキーは、環境変数・interaction/go2_voice/.env・interaction/LLM/.env のどれにあってもよい。
    has_key=0
    [[ -n "${OPENROUTER_API_KEY:-}" ]] && has_key=1
    for key_env in "$GO2_GUIDE_REPO/interaction/go2_voice/.env" "$GO2_GUIDE_REPO/interaction/LLM/.env"; do
        [[ -f "$key_env" ]] && grep -Eq "^[[:space:]]*OPENROUTER_API_KEY=[^[:space:]]+" "$key_env" && has_key=1
    done
    if (( has_key )) && command -v ffmpeg >/dev/null 2>&1; then
        echo "[go2] 案内音声が無い、または文言が変わっています。OpenRouter TTSで作成します（初回のみ）。"
        (cd "$GO2_GUIDE_REPO" && python -B -m integration.guide_voice prepare) \
            || echo "[go2] 案内音声を作成できませんでした（キー・ネットワークを確認）。" >&2
    else
        echo "[go2] 案内音声を自動作成できません: OPENROUTER_API_KEY（interaction/LLM/.env か interaction/go2_voice/.env）と ffmpeg が必要です。" >&2
    fi
fi

exec ros2 run go2_guide guide "$@"
