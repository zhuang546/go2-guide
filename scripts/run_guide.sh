#!/usr/bin/env bash
# Go2案内ロボットの統合起動を1コマンドで行う。
#   bash scripts/run_guide.sh D10 F03 --speed 0.15
#   bash scripts/run_guide.sh D10 F03 --plan-only       # 経路計算だけ（機体は動かない）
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

exec ros2 run go2_guide guide "$@"
