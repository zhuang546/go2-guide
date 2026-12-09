"""Go2案内ロボットの統合起動。出発マットと目的地マットを指定すると、1つのコマンドで次をまとめて起動する。

- 経路生成・走行（go2_mat_navigation）：LiDAR TF・Scan・Odometry TF、初期位置、Nav2、GO2移動変換
- 障害物（go2_perception）：カメラ・YOLO、人の前での一時停止、人以外の障害物の手前での減速、進行方向の判定
- 表示：RViz（地図・経路・LiDAR・YOLO映像・「直進」「左折」などの日本語の案内バナー）
- 音声：進行方向・障害物・到着の日本語の案内をGo2のスピーカーで読み上げ（WebRTCは1接続）

例:
  ros2 run go2_guide guide D10 F03                  # D10の中心・図の右向き(0度)から出発しF03へ
  ros2 run go2_guide guide D10 F03 --speed 0.15     # 前進速度の上限0.15 m/s
  ros2 run go2_guide guide D10 F03 --start-yaw 90   # 出発時に図の上向き
  ros2 run go2_guide guide D10 F03 --plan-only      # 経路計算だけ（機体は動かない）

終了はCtrl+C（停止・取消してから全プロセスを終了する）。リモコンで停止できる人を必ず配置すること。
"""

import argparse
import os
import sys

from go2_guide.repo import find_repo, import_paths, mat_dir, python_for


def parser():
    p = argparse.ArgumentParser(prog="ros2 run go2_guide guide", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("start", help="出発するマット番号（例 D10）。Go2の基準点をこのマットの中心に置いて止めておく")
    p.add_argument("goal", help="目的地のマット番号（例 F03）")
    p.add_argument("--speed", type=float,
                   help="前進速度の上限[m/s]（0.05〜1.2）。省略時は既定値（0.23）。GO2は0.2未満では歩き出さないため、"
                        "前進指令は0.2（上限が0.2未満なら上限）まで持ち上げる")
    p.add_argument("--start-yaw", type=float, default=0.0,
                   help="出発時のGo2の向き[度]。0=図の右、90=図の上、180=図の左（既定0）")
    p.add_argument("--plan-only", action="store_true", help="経路計算・表示だけ行い、機体は動かさない")
    p.add_argument("--voice", choices=("go2", "local", "none"), default="go2",
                   help="案内の読み上げ先（go2=Go2スピーカー、local=PC、none=読み上げない）")
    p.add_argument("--no-rviz", action="store_true", help="RVizを開かない")
    p.add_argument("--camera", choices=("gst", "sdk2", "none"), default="gst",
                   help="カメラ映像の取得方法（probe_go2_camera.shの推奨。none=既存の/camera/image_raw）")
    p.add_argument("--network-interface", default=os.environ.get("GO2_NETWORK_INTERFACE", ""),
                   help="Go2に接続した有線NIC名（既定は環境変数GO2_NETWORK_INTERFACE）")
    p.add_argument("--keep-builtin-avoid", action="store_true", help="Go2内蔵の障害物回避を無効にしない")
    p.add_argument("--use-existing-inputs", action="store_true",
                   help="既存のScanとOdometry TFを使う（別機体・別構成の場合）")
    p.add_argument("--ready-timeout", type=float, default=120.0,
                   help="Nav2・カメラ・音声の準備を待つ秒数（既定120）")
    p.add_argument("--dry-run", action="store_true", help="実行するコマンドを表示するだけ")
    return p


def build_command(args, repo, python):
    """mat_navigate.pyへ渡すコマンド。マットの番号・速度は先に検査する。"""
    import_paths(repo)
    from map_model import DestinationRegistry
    from mat_navigate import CONFIG
    from motion_guard import MAX_LINEAR_MPS, checked_speed

    registry = DestinationRegistry(CONFIG)
    for label, name in (("出発", args.start), ("目的地", args.goal)):
        if name not in registry.destinations:
            raise ValueError(f"{label}のマット番号「{name}」は登録されていません"
                             "（例 D10。一覧: python3 mat_navigate.py --list）")
    if args.start == args.goal:
        raise ValueError("出発と目的地が同じです")
    speed = checked_speed(MAX_LINEAR_MPS if args.speed is None else args.speed)
    command = [python, "-u", str(mat_dir(repo) / "mat_navigate.py"),
               "--initial-mat", args.start, "--initial-yaw-deg", str(args.start_yaw),
               "--initial-position-verified", "--goal", args.goal, "--max-speed", str(speed),
               "--with-perception", "--camera", args.camera, "--ready-timeout", str(args.ready_timeout)]
    if args.network_interface:
        command += ["--network-interface", args.network_interface]
    if not args.no_rviz:
        command.append("--rviz")
    if args.voice != "none":
        command += ["--voice", args.voice]
    if args.keep_builtin_avoid:
        command.append("--keep-builtin-avoid")
    if args.use_existing_inputs:
        command.append("--use-existing-inputs")
    if not args.plan_only:
        command += ["--live", "--map-verified"]
    return command, speed


def check_voice(args, repo):
    """読み上げに必要な音声ファイルと接続設定を、ロボットを動かす前に確認する。"""
    if args.voice == "none":
        return
    import_paths(repo)
    from integration.guide_voice import missing_audio
    missing = missing_audio()
    if missing:
        raise ValueError("案内音声がない、または文言が変わっています。一度だけ次を実行してください"
                         "（OpenRouterのキーとffmpegが必要）:\n  ros2 run go2_guide guide_voice prepare\n"
                         "読み上げずに走る場合は --voice none。不足: " + ", ".join(missing))
    if args.voice == "go2":
        try:
            from interaction.go2_voice.config import load_settings
            load_settings()
        except Exception as exc:
            raise ValueError("Go2のWebRTC接続設定（interaction/go2_voice/.env）を確認してください: "
                             f"{exc}\n読み上げずに走る場合は --voice none") from exc


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        repo = find_repo()
        python = python_for(repo)
        command, speed = build_command(args, repo, python)
        check_voice(args, repo)
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        print("中止: " + str(exc), file=sys.stderr)
        return 2
    mode = "経路計算のみ（機体は動きません）" if args.plan_only else "実機走行"
    print(f"Go2案内: {args.start}（向き{args.start_yaw:g}度）→ {args.goal}、前進上限 {speed:g} m/s、{mode}\n"
          f"  音声: {args.voice}、RViz: {'なし' if args.no_rviz else 'あり'}、カメラ: {args.camera}", flush=True)
    import_paths(repo)
    from motion_guard import MIN_WALK_MPS
    if speed < MIN_WALK_MPS:
        print(f"  注意: {speed:g} m/sはGO2が歩き出す速度（約{MIN_WALK_MPS:g} m/s）より遅く、前に進まない場合があります。", flush=True)
    if speed > 0.5:
        print(f"  注意: {speed:g} m/sは速く、障害物の手前の減速（前端から0.3 m）や停止が間に合わない場合があります。"
              "広い場所で、リモコンですぐ止められる状態で走らせてください。", flush=True)
    if not args.plan_only:
        print("  Go2の基準点を出発マットの中心に置き、指定の向きで停止させてあること、"
              "通路の安全とリモコンで停止できる人を確認してください。", flush=True)
    if os.environ.get("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp":
        print("  注意: RMW_IMPLEMENTATIONがrmw_cyclonedds_cppではありません。"
              "先にgo2_mat_navigation/source_go2_humble.bashを読み込んでください。", flush=True)
    if args.dry_run:
        print(" ".join(command))
        return 0
    sys.stdout.flush()
    os.chdir(mat_dir(repo))
    # 子プロセスの起動・停止・Ctrl+Cの処理はmat_navigate.py（navigate.py）が行う。
    os.execv(python, command)


if __name__ == "__main__":
    sys.exit(main())
