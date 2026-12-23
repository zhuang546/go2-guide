"""Go2案内ロボットの統合起動。出発マットを指定すると、1つのコマンドで次をまとめて起動する。

- 経路生成・走行（go2_mat_navigation）：LiDAR TF・Scan・Odometry TF、初期位置、走行エンジン、GO2移動変換
  走行エンジンはgo2_local_nav.py（LiDARで避ける・止まる）。GO2_NAV_ENGINE=nav2で以前のNav2に戻す
- 障害物（go2_perception）：カメラ・YOLO（「人がいるため一時停止」などの案内に使う）、進行方向の判定
- 表示：RViz（地図・経路・LiDAR・YOLO映像・「直進」「左折」などの日本語の案内バナー）
- 音声：進行方向・障害物・到着の日本語の案内をGo2のスピーカーで読み上げ（WebRTCは1接続）
- 音声対話（目的地を付けない場合）：画面でマイクを有効にして「Hey Jarvis」と呼びかけ、行き先を話して確認すると案内を始める。
  到着後は待機に戻る。行き先の名前とマットは integration/guide_places.json。

例:
  ros2 run go2_guide guide D10                      # D10で待機し、行き先は音声対話で決める（全体の流れのデモ）
  ros2 run go2_guide guide D10 --plan-only          # 同じ流れで経路計算だけ（機体は動かない）
  ros2 run go2_guide guide D10 F03                  # 対話なし。D10の中心・図の右向き(0度)から出発しF03へ
  ros2 run go2_guide guide D10 F03 --start-yaw 90   # 出発時に図の上向き

走行速度はCLIでは指定しない（go2_mat_navigation/local_nav.pyのNavConfig。上限はmotion_guard.py）。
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
    p.add_argument("goal", nargs="?",
                   help="目的地のマット番号（例 F03）。省略すると待機し、行き先を音声対話で決める"
                        "（--voice noneでは端末に入力）")
    p.add_argument("--start-yaw", type=float, default=0.0,
                   help="出発時のGo2の向き[度]。0=図の右、90=図の上、180=図の左（既定0）")
    p.add_argument("--plan-only", action="store_true", help="経路計算・表示だけ行い、機体は動かさない")
    p.add_argument("--voice", choices=("go2", "local", "none"), default="go2",
                   help="案内の読み上げ先（go2=Go2スピーカー、local=PC。音声対話では対話の画面で再生、none=読み上げない）")
    p.add_argument("--dialogue-port", type=int, default=8765,
                   help="音声対話の画面（http://127.0.0.1:このポート）のポート（既定8765）")
    p.add_argument("--no-rviz", action="store_true", help="RVizを開かない")
    p.add_argument("--camera", choices=("gst", "sdk2", "none"), default="gst",
                   help="カメラ映像の取得方法（probe_go2_camera.shの推奨。none=既存の/camera/image_raw）")
    p.add_argument("--network-interface", default=os.environ.get("GO2_NETWORK_INTERFACE", ""),
                   help="Go2に接続した有線NIC名（既定は環境変数GO2_NETWORK_INTERFACE）")
    p.add_argument("--use-existing-inputs", action="store_true",
                   help="既存のScanとOdometry TFを使う（別機体・別構成の場合）")
    p.add_argument("--ready-timeout", type=float, default=120.0,
                   help="Nav2・カメラ・音声の準備を待つ秒数（既定120）")
    p.add_argument("--dry-run", action="store_true", help="実行するコマンドを表示するだけ")
    return p


def build_command(args, repo, python):
    """mat_navigate.pyへ渡すコマンド。マットの番号は先に検査する。"""
    import_paths(repo)
    from map_model import DestinationRegistry
    from mat_navigate import CONFIG

    registry = DestinationRegistry(CONFIG)
    for label, name in (("出発", args.start), ("目的地", args.goal)):
        if name is None:
            continue
        if name not in registry.destinations:
            raise ValueError(f"{label}のマット番号「{name}」は登録されていません"
                             "（例 D10。一覧: python3 mat_navigate.py --list）")
    if args.start == args.goal:
        raise ValueError("出発と目的地が同じです")
    command = [python, "-u", str(mat_dir(repo) / "mat_navigate.py"),
               "--initial-mat", args.start, "--initial-yaw-deg", str(args.start_yaw),
               "--initial-position-verified",
               "--with-perception", "--camera", args.camera, "--ready-timeout", str(args.ready_timeout)]
    if args.goal is not None:
        command += ["--goal", args.goal]
    elif args.voice != "none":
        # 目的地なしの待機：行き先は音声対話で決め、走行中の案内も同じプログラムが読み上げる。
        command += ["--dialogue", "--dialogue-port", str(args.dialogue_port)]
    if args.network_interface:
        command += ["--network-interface", args.network_interface]
    if not args.no_rviz:
        command.append("--rviz")
    if args.voice != "none":
        command += ["--voice", args.voice]
    if args.use_existing_inputs:
        command.append("--use-existing-inputs")
    if not args.plan_only:
        command += ["--live", "--map-verified"]
    return command


def check_voice(args, repo):
    """読み上げ・音声対話に必要な音声ファイル・キー・接続設定を、ロボットを動かす前に確認する。"""
    if args.voice == "none":
        return
    import_paths(repo)
    if args.goal is None:
        from integration.guide_session import problems
        found = problems(args.voice)
        if found:
            raise ValueError("音声対話を始められません。\n  " + "\n  ".join(found)
                             + "\n対話を使わず端末で目的地を入力する場合は --voice none")
        return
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
        command = build_command(args, repo, python)
        check_voice(args, repo)
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        print("中止: " + str(exc), file=sys.stderr)
        return 2
    import_paths(repo)
    from navigation_config import nav_engine
    engine = nav_engine()
    if engine == "local":
        from local_nav import NavConfig
        speed, turn = NavConfig.max_speed, NavConfig.max_turn
    else:
        from motion_guard import MAX_LINEAR_MPS as speed, MAX_YAW_RAD_S as turn
    mode = "経路計算のみ（機体は動きません）" if args.plan_only else "実機走行"
    goal = args.goal or ("音声対話で決める" if args.voice != "none" else "端末に入力")
    print(f"Go2案内: {args.start}（向き{args.start_yaw:g}度）→ {goal}、前進 {speed:g} m/s・旋回 {turn:g} rad/s（最大）、走行エンジン {engine}、{mode}\n"
          f"  音声: {args.voice}、RViz: {'なし' if args.no_rviz else 'あり'}、カメラ: {args.camera}", flush=True)
    if args.goal is None and args.voice != "none":
        print(f"  音声対話の画面: http://127.0.0.1:{args.dialogue_port} （準備ができたらChromeかEdgeで開き、"
              "「マイクを有効にする」を押す）", flush=True)
    if speed > 0.5:
        print(f"  注意: {speed:g} m/sは速く、障害物の手前の減速（前端から0.8 m）や人の前の停止（0.65 m）が間に合わない場合があります。"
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
