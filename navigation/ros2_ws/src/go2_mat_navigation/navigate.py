#!/usr/bin/env python3
"""目的地を入力し、現在地から経路計画・GO2移動を実行する窓口。"""
import argparse
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
import uuid

from go2_restamp import RESTAMPED_CLOUD, RESTAMPED_ODOM
from map_model import DestinationRegistry, parse_request
from navigation_config import import_editor_config, nav_engine

ROOT = Path(__file__).resolve().parent
REPO_ROOT = ROOT.parents[3]
FIELD_PROFILE = ROOT.parent / 'go2_perception' / 'config' / 'go2_field.yaml'
HOLD_TOPIC, SPEED_SCALE_TOPIC = '/navigation/hold', '/navigation/speed_scale'
STOP_WORDS = {'stop', 'cancel', '停止', '止まって', '止めて', 'ストップ', '取消'}
QUIT_WORDS = {'quit', 'exit', '終了'}
TERMINAL = {'arrived', 'plan_complete', 'failed', 'canceled', 'rejected', 'rejected_by_server', 'cancel_unconfirmed'}
STATUS_NAMES = {'ready': '待機', 'planning': '経路を計画中', 'planned': '経路を計算しました',
                'plan_complete': '経路計画が完了しました（移動なし）', 'arrived': '目的地に到着しました',
                'navigating': '目的地に向かっています', 'failed': '目的地に到着できませんでした',
                'canceled': 'ナビゲーションを中止しました',
                'canceling': '停止・取消中', 'rejected': '指示を実行できません',
                'rejected_by_server': 'Nav2が指示を受け付けませんでした',
                'rejected_busy': '処理中のため新しい指示を受け付けません',
                'cancel_unconfirmed': '停止確認が必要です。実機の停止後に再起動してください'}


class ClockWatch:
    """PCの時計の巻き戻しを見つけて知らせる。

    WSLの時計が速く進むと、Windowsとの同期で約30秒ごとに1秒巻き戻される（2026-12-16に実測：約4%速い）。
    そのたびにROSのタイマーが1秒止まり、障害物監視の入力が途切れて案内が中止され、Sportリースも失効する。
    Go2へ送る音声も実時間より速く送られ、Go2の声が次第に遅れる。
    """
    def __init__(self):
        self.offset = time.time() - time.monotonic()
        self.warned = False

    def check(self):
        offset = time.time() - time.monotonic()
        stepped, self.offset = offset - self.offset, offset
        if stepped < -.3 and not self.warned:
            self.warned = True
            print(f'警告: このPCの時計が{-stepped:.1f}秒巻き戻されました（WSLの時計のずれ）。案内が途中で中止されたり、'
                  'Go2の声が遅れたりします。終了して、WindowsのPowerShellで「wsl --shutdown」を実行してから'
                  '起動し直してください。', flush=True)


class Spinner:
    """指定した秒数だけ、届いているメッセージをまとめて処理する。

    rclpy.spin_onceは1回に1件しか処理しない。TFは毎秒200件以上届くので、PCが忙しいときに
    ほかの仕事と交互に1件ずつ処理すると受信が遅れ続け、現在位置が「古い」と判定されて走行が止まる。
    """

    def __init__(self, node):
        from rclpy.executors import SingleThreadedExecutor
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)

    def __call__(self, seconds=.03):
        until = time.monotonic() + seconds
        while (left := until - time.monotonic()) > 0:
            self.executor.spin_once(timeout_sec=left)


class Children:
    def __init__(self, shutdown_timeout=5):
        self.items, self.logs = [], []
        self.shutdown_timeout = shutdown_timeout

    def start(self, name, arguments):
        return self.start_command(name, [sys.executable, '-u', str(ROOT / name), *arguments])

    def start_command(self, name, command, cwd=ROOT):
        folder = Path(os.environ.get('GO2_NAV_LOG_DIR') or ROOT / 'logs')     # シミュレーションの記録は別の場所に置く
        folder.mkdir(parents=True, exist_ok=True)
        log = (folder / (name + '_' + str(time.time_ns()) + '.log')).open('w', encoding='utf8')
        process = subprocess.Popen(command,
                                   cwd=cwd, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=(os.name == 'posix'))
        self.items.append((process, log.name))
        self.logs.append(log)
        return process

    def check(self):
        for process, log in self.items:
            if process.poll() is not None:
                raise RuntimeError('補助プログラムが終了しました。記録を確認してください: ' + log)

    def close(self):
        for process, _ in reversed(self.items):
            if process.poll() is not None:
                continue
            try:
                if os.name == 'posix':
                    os.killpg(process.pid, signal.SIGINT)
                else:
                    process.terminate()
                process.wait(timeout=self.shutdown_timeout)
            except subprocess.TimeoutExpired:
                if os.name == 'posix':
                    os.killpg(process.pid, signal.SIGKILL)
                else:
                    process.kill()
                process.wait(timeout=2)
            except ProcessLookupError:
                pass
        for stream in self.logs:
            stream.close()


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', default=str(ROOT / 'config' / 'destinations.json'))
    p.add_argument('--import-config', metavar='FILE', help='編集画面から保存したJSONを取り込む')
    group = p.add_mutually_exclusive_group()
    group.add_argument('--goal', help='区画番号・登録名。省略時は対話入力')
    group.add_argument('--xy', nargs=2, type=float, metavar=('X', 'Y'), help='地図座標で目的地を指定')
    p.add_argument('--yaw-deg', type=float, default=0., help='--xyの到着時の向き（度）')
    p.add_argument('--live', action='store_true', help='実機へ移動指令を送る。省略時は計画のみ')
    p.add_argument('--map-verified', action='store_true', help='地図と実機の座標整合を現場で確認済みの場合に指定')
    p.add_argument('--list', action='store_true', help='登録されている目的地を表示（ROS不要）')
    p.add_argument('--resolve-only', action='store_true', help='目的地の座標変換のみ確認（ROS不要）')
    p.add_argument('--offline-start', nargs=2, type=float, metavar=('X', 'Y'), help='指定始点から静的地図で計画（ROS不要）')
    p.add_argument('--output', help='座標変換・静的経路のJSON保存先')
    p.add_argument('--check', action='store_true', help='ROSのトピック・アクションを表示し終了。移動なし')
    p.add_argument('--start-nav2', action='store_true', help='既存Nav2がない場合だけ、同梱地図で起動')
    initial = p.add_mutually_exclusive_group()
    initial.add_argument('--initial-mat', help='起動時に機体を合わせたマット番号')
    initial.add_argument('--initial-xy', nargs=2, type=float, metavar=('X', 'Y'), help='起動時の機体位置[m]')
    p.add_argument('--initial-yaw-deg', type=float, help='起動時の向き（右0度、上90度）')
    p.add_argument('--initial-position-verified', action='store_true', help='現場で機体の初期位置と向きを確認済み')
    p.add_argument('--use-existing-inputs', action='store_true', help='既存のScanとOdometry TFを使用する')
    p.add_argument('--external-bridge', action='store_true', help='別端末で起動した同梱GO2 bridgeを使う')
    p.add_argument('--sport-lease', action='store_true', help='同梱bridgeでUnitree Sportのリースを取得する')
    p.add_argument('--speak-result', action='store_true', help='1回の実機移動の結果をGo2で日本語で読み上げる')
    p.add_argument('--with-perception', action='store_true',
                   help='障害物担当（go2_perception）のカメラ・YOLO・人の前での停止・人以外での減速・進行方向案内を同時起動')
    p.add_argument('--camera', choices=('none', 'gst', 'sdk2'), default='gst',
                   help='--with-perceptionのカメラ映像の取得方法（none=既存の/camera/image_rawを使う）')
    p.add_argument('--network-interface', default=os.environ.get('GO2_NETWORK_INTERFACE', ''),
                   help='Go2に接続したNIC名（--camera gst/sdk2。既定は環境変数GO2_NETWORK_INTERFACE）')
    p.add_argument('--yolo-model', default='', help='YOLOの重み。省略時はリポジトリ直下のyolo11n-seg.pt')
    p.add_argument('--rviz', action='store_true', help='地図・経路・YOLO映像・案内表示のRVizを開く（--with-perception）')
    p.add_argument('--voice', choices=('go2', 'local', 'none'),
                   help='進行方向・障害物・到着の案内を日本語で読み上げる（go2=Go2スピーカー、local=PC、none=表示のみ）。'
                        '--with-perceptionが必要。WebRTCは1接続にまとめる')
    p.add_argument('--dialogue', action='store_true',
                   help='目的地を音声対話で受け付ける（integration/guide_session.py）。--voice go2/localが必要で、'
                        '--goalを付けずに待機する。経路・障害物・到着の案内も同じプログラムが読み上げる')
    p.add_argument('--dialogue-port', type=int, default=8765, help='音声対話の画面（ブラウザー）のポート（既定8765）')
    p.add_argument('--state-topic', default='/sportmodestate')
    p.add_argument('--scan-topic', default='/scan')
    p.add_argument('--odom-topic', default='/odom')
    p.add_argument('--cmd-topic', default='/cmd_vel')
    p.add_argument('--ready-timeout', type=float, default=30.)
    return p


def main(argv=None):
    p = parser()
    args, ros_args = p.parse_known_args(argv)
    setup_mat = bool(args.initial_mat or args.initial_xy)
    if setup_mat:
        if args.initial_yaw_deg is None or not math.isfinite(args.initial_yaw_deg) or not args.initial_position_verified:
            p.error('初期位置には有限の--initial-yaw-degと--initial-position-verifiedが必要です')
        if args.start_nav2 or args.check or args.list or args.resolve_only or args.offline_start:
            p.error('初期位置を指定する場合は同じコマンドでマット用Nav2を起動します')
        if args.live and not args.external_bridge:
            args.sport_lease = True
    elif args.initial_yaw_deg is not None or args.initial_position_verified or args.use_existing_inputs:
        p.error('初期位置の設定には--initial-matまたは--initial-xyが必要です')
    if args.sport_lease and (not args.live or args.external_bridge):
        p.error('--sport-leaseには--liveと同梱bridgeの起動が必要です')
    if args.speak_result and (not args.live or not (args.goal or args.xy)
                              or args.list or args.check or args.resolve_only or args.offline_start):
        p.error('--speak-resultには--liveと1件の目的地が必要です')
    if not math.isfinite(args.ready_timeout) or args.ready_timeout <= 0:
        p.error('準備待ち時間は正の数値にしてください')
    if (args.rviz or args.voice) and not args.with_perception:
        p.error('--rviz/--voiceには--with-perceptionが必要です')
    if args.dialogue and (not args.voice or args.voice == 'none' or args.goal or args.xy):
        p.error('--dialogueには--voice go2またはlocalが必要です。目的地は対話で決めるので--goal/--xyは付けません')
    if not 1 <= args.dialogue_port <= 65535:
        p.error('--dialogue-portは1〜65535にしてください')
    if args.voice and args.speak_result:
        p.error('--voiceは到着・中止も読み上げます。Go2のWebRTCは1接続なので--speak-resultと同時に使えません')
    if args.with_perception and args.camera != 'none' and not args.network_interface:
        p.error('--camera gst/sdk2には--network-interface（または環境変数GO2_NETWORK_INTERFACE）が必要です')
    try:
        if args.import_config:
            import_editor_config(args.import_config, args.config)
            print('編集済みの目的地設定を取り込みました。', flush=True)
        registry = DestinationRegistry(args.config)
        if setup_mat and registry.config.get('localization_mode') != 'initial_pose_odometry':
            raise ValueError('初期位置指定方式のマット用地図が必要です')
        if args.map_verified:
            registry.config['map_coordinates_verified'] = True
        if args.list:
            for name in registry.destinations:
                point = registry.resolve(name)
                aliases = ' / '.join(registry.destinations[name].get('aliases', []))
                print(f"{name:10s} x={point['x']:7.2f} m  y={point['y']:7.2f} m  {aliases}")
            return 0
        request = json.dumps(dict(x=args.xy[0], y=args.xy[1], yaw=math.radians(args.yaw_deg))) if args.xy else args.goal
        if request is not None:
            destination, _ = parse_request(request)
            point = registry.resolve(destination)
        if args.resolve_only or args.offline_start:
            if request is None:
                p.error('--goalまたは--xyで目的地を指定してください')
            result = dict(destination=point, frame_id=registry.config.get('frame_id', 'map'), robot_commands_sent=False)
            if args.offline_start:
                result['path_xy'] = registry.map.plan(args.offline_start, (point['x'], point['y']))
                result['length_m'] = sum(math.dist(a, b) for a, b in zip(result['path_xy'], result['path_xy'][1:]))
            data = json.dumps(result, ensure_ascii=False, indent=2)
            if args.output:
                Path(args.output).write_text(data, encoding='utf8')
            print(data)
            return 0
        if args.check:
            from inspect_robot import main as inspect
            inspect()
            return 0
        if args.live and not registry.config.get('map_coordinates_verified', False):
            raise ValueError('地図と実機の位置が一致していることを確認し、--map-verifiedを指定してください')
        result_code = run_ros(args, ros_args, registry, request)
    except (ValueError, OSError, KeyError, ImportError, RuntimeError) as exc:
        print('中止: ' + str(exc), file=sys.stderr)
        if isinstance(exc, ImportError):
            print('GO2に接続したROS 2 Humble環境で実行し、先にsource_go2_humble.bashを読み込んでください。', file=sys.stderr)
        result_code = 2
    if args.speak_result:
        # 先に走行ブリッジを終了し、音声処理で停止を遅らせない。
        voice = 'arrived' if result_code == 0 else 'interrupted'
        try:
            subprocess.run([sys.executable, '-B', '-m', 'integration.mat_result_voice', voice],
                           cwd=ROOT.parents[3], timeout=25, check=True)
        except (OSError, subprocess.SubprocessError, KeyboardInterrupt):
            print('音声案内を完了できませんでした。走行結果は上のログを確認してください。', file=sys.stderr)
    return result_code


def run_ros(args, ros_args, registry, one_request):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from destination_node import create_node_class
    setup_mat = bool(args.initial_mat or args.initial_xy)
    children, node = Children(shutdown_timeout=30 if setup_mat else 5), None
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    previous = {}
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
        sig = getattr(signal, name, None)
        if sig is not None:
            previous[sig] = signal.signal(sig, interrupt)
    try:
        node = create_node_class()(registry, args.live,
                                   hold_topic=HOLD_TOPIC if args.with_perception else '')
        spin = Spinner(node)
        voice = None
        if args.with_perception:
            from perception_monitor import PerceptionMonitor, VoiceMonitor
            # カメラ・YOLOの停止判定が正常なことを移動の条件にする（途絶したら中止）。
            node.perception_ready_reason = PerceptionMonitor(node, require_guard=True).ready_reason
            if args.voice:
                voice = VoiceMonitor(node)
        lifecycle, lifecycle_call = None, None
        next_lifecycle_check = 0.
        if setup_mat or args.start_nav2:
            from std_srvs.srv import Trigger
            lifecycle = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
            node.lifecycle_ready = False
        # Discover before choosing whether to start another navigation/command process.
        spin(1.)
        if args.with_perception and any(node.count_publishers(topic) for topic in (
                '/navigation/proximity', '/navigation/navigation_state', HOLD_TOPIC)):
            raise RuntimeError('障害物・方向通知が既に起動しています。重複起動せず既存の構成を確認してください')
        if setup_mat or args.start_nav2:
            if node.planner.server_is_ready() or node.navigator.server_is_ready():
                raise RuntimeError('Nav2が既に起動しています。先に既存のNav2を終了してください')
            # 人の通過待ちの間もNav2がgoalを中断しないよう、進捗の判定を長くする。
            input_args = ['--config', str(registry.path), '--scan-topic', args.scan_topic,
                          '--progress-timeout', '30' if args.with_perception else '15']
            if setup_mat:
                initial_args = (['--initial-mat', args.initial_mat] if args.initial_mat
                                else ['--initial-xy', *map(str, args.initial_xy)])
                input_args += (['--odom-topic', args.odom_topic] if args.use_existing_inputs
                               else ['--prepare-go2-inputs'])
                children.start('start_mat_navigation.py', [
                    *input_args, *initial_args, '--yaw-deg', str(args.initial_yaw_deg), '--initial-position-verified'])
            else:
                children.start('start_nav2.py', [*input_args, '--odom-topic', args.odom_topic])
        if args.live and not args.external_bridge:
            if node.count_publishers('/go2_nav/bridge_status') or (
                    not args.sport_lease and node.count_publishers('/api/sport/request')):
                raise RuntimeError('既存の移動指令送信元があります。同梱bridgeを別起動している場合は--external-bridgeを指定してください')
            bridge_args = ['--live', '--state-topic', args.state_topic, '--scan-topic', args.scan_topic, '--cmd-topic', args.cmd_topic]
            if args.sport_lease:
                bridge_args.append('--sport-lease')
            if args.with_perception:
                bridge_args += ['--hold-topic', HOLD_TOPIC]
                # 走行エンジンlocalは障害物までの空きに合わせて自分で減速する（前進だけ半分にすると曲がり方が狂う）。
                if not (setup_mat and nav_engine() == 'local'):
                    bridge_args += ['--speed-scale-topic', SPEED_SCALE_TOPIC]
            children.start('go2_velocity_bridge.py', bridge_args)
        if args.with_perception:
            children.start_command('perception', perception_command(args, setup_mat))
        if voice is not None:
            # 案内の読み上げはこの1プロセスだけがGo2のWebRTCに接続する。
            # --dialogueでは、目的地を決める音声対話も同じプロセス（guide_session）が行う。
            if args.dialogue:
                children.start_command('guide_session', [
                    sys.executable, '-u', '-B', '-m', 'integration.guide_session', 'run', '--sink', args.voice,
                    '--port', str(args.dialogue_port), '--navigation', 'live' if args.live else 'plan'],
                    cwd=REPO_ROOT)
            else:
                children.start_command('guide_voice', [sys.executable, '-u', '-B', '-m', 'integration.guide_voice',
                                                       'run', '--sink', args.voice], cwd=REPO_ROOT)
        deadline, last_reason, nav2_hint = time.monotonic() + args.ready_timeout, None, False
        print('現在地・地図・経路計画機能の準備を確認しています。', flush=True)
        while rclpy.ok():
            children.check()
            spin()
            if lifecycle is not None and not node.lifecycle_ready:
                if lifecycle_call is not None and lifecycle_call.done():
                    response = lifecycle_call.result()
                    node.lifecycle_ready = bool(response and response.success)
                    lifecycle_call = None
                    next_lifecycle_check = time.monotonic() + .25
                if not node.lifecycle_ready and lifecycle_call is None and time.monotonic() >= next_lifecycle_check:
                    if lifecycle.service_is_ready():
                        lifecycle_call = lifecycle.call_async(Trigger.Request())
            reason = node.ready_reason() or (voice.ready_reason() if voice is not None else None)
            if reason is None:
                break
            if reason != last_reason:
                print('準備待ち: ' + reason, flush=True)
                last_reason = reason
            if (lifecycle is not None and not node.lifecycle_ready and not nav2_hint
                    and time.monotonic() > deadline - args.ready_timeout + 20.):
                # bt_navigator等の起動失敗ではlifecycle managerが起動を中止し、待っても有効にならない。
                nav2_hint = True
                print('注意: 走行エンジンの準備が20秒以上終わりません。起動に失敗している可能性があります。'
                      'logs/go2_local_nav.py_*.log（GO2_NAV_ENGINE=nav2ならlogs/start_nav2.py_*.log）の最後を確認し、'
                      'Ctrl+Cで止めて起動し直してください。', flush=True)
            if time.monotonic() >= deadline:
                raise RuntimeError('準備が完了しませんでした: ' + reason)
        print('実機移動モード' if args.live else '経路計画モード（実機は移動しません）', flush=True)
        if args.dialogue:
            print(f'音声対話の画面: http://127.0.0.1:{args.dialogue_port} （ChromeかEdgeで開き、マイクを有効にする）',
                  flush=True)
        inbox = queue.Queue(maxsize=16)
        stop, quit_event = threading.Event(), threading.Event()
        def read_input():
            while True:
                try:
                    example = next(iter(registry.destinations), '目的地名')
                    line = input(f'目的地（例 {example}／停止／終了）> ').strip()
                except EOFError:
                    quit_event.set()
                    stop.set()
                    return
                key = line.lower()
                if key in QUIT_WORDS:
                    quit_event.set()
                    stop.set()
                    return
                if key in STOP_WORDS:
                    stop.set()
                elif line:
                    try:
                        inbox.put_nowait(line)
                    except queue.Full:
                        print('入力が多すぎるため破棄しました。', flush=True)
        submitted = False
        if one_request is None:
            threading.Thread(target=read_input, daemon=True).start()
        previous_status = None
        clock = ClockWatch()
        while rclpy.ok():
            children.check()
            clock.check()
            spin()
            if stop.is_set():
                stop.clear()
                node.cancel('console_stop')
            if quit_event.is_set():
                break
            if one_request is not None and not submitted:
                line, submitted = one_request, True
            else:
                try:
                    line = inbox.get_nowait()
                except queue.Empty:
                    line = None
            if line is not None:
                try:
                    destination, _ = parse_request(line)
                    resolved = registry.resolve(destination)
                    print(f"目的地 {resolved['id']}: x={resolved['x']:.2f} m, y={resolved['y']:.2f} m", flush=True)
                    payload = json.dumps(dict(destination=destination, request_id='console-' + uuid.uuid4().hex), ensure_ascii=False)
                    node.on_request(String(data=payload))
                except ValueError as exc:
                    print('指示を確認してください: ' + str(exc), flush=True)
                    if one_request is not None:
                        return 2
            status = node.last_status
            signature = json.dumps(status, ensure_ascii=False, sort_keys=True)
            if signature != previous_status:
                label = STATUS_NAMES.get(status['state'], status['state'])
                if status['state'] == 'planned' and args.live:
                    label += f"（経路 {status['path_length_m']:.2f} m）"
                print(label + (': ' + str(status['reason']) if status.get('reason') else ''), flush=True)
                previous_status = signature
            if one_request is not None and submitted and status['state'] in TERMINAL:
                if voice is not None and args.live:
                    # 機体は既に停止済み（移動許可を取り消した後）。到着・中止の読み上げを終えてから終了する。
                    wait_for_final_voice(spin, children, voice)
                return 0 if status['state'] in ('arrived', 'plan_complete') else 1
        return 1 if one_request is not None else 0
    except KeyboardInterrupt:
        print('\n停止・終了します。', flush=True)
        return 130
    finally:
        # Keep the bridge alive while requesting Nav2 cancellation, then stop managed children.
        for sig in previous:
            signal.signal(sig, signal.SIG_IGN)
        if node is not None:
            node.cancel('shutdown')
            until = time.monotonic() + 1.0
            while node.phase == 'canceling' and time.monotonic() < until and rclpy.ok():
                spin(.02)
        children.close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def perception_command(args, setup_mat):
    """障害物担当のgo2_field.launch.pyの起動コマンド。LiDAR TFとScanはマット側が配信する。"""
    import yaml
    profile = yaml.safe_load(FIELD_PROFILE.read_text(encoding='utf-8'))
    # マット側がGO2入力を起動する場合は、PCの時計へ直した点群・オドメトリ（go2_restamp.py）を使う。
    restamped = setup_mat and not args.use_existing_inputs
    odom = RESTAMPED_ODOM if restamped else args.odom_topic
    cloud = RESTAMPED_CLOUD if restamped else profile['cloud_topic']
    model = args.yolo_model or (str(REPO_ROOT / 'yolo11n-seg.pt') if (REPO_ROOT / 'yolo11n-seg.pt').is_file() else '')
    command = ['ros2', 'launch', 'go2_perception', 'go2_field.launch.py',
               'cloud_topic:=' + cloud, 'odom_topic:=' + odom,
               'cmd_vel_topic:=' + args.cmd_topic, 'state_topic:=' + args.state_topic,
               'publish_lidar_tf:=false', 'enable_detector:=true', 'enable_hud:=true',
               'camera:=' + args.camera, 'rviz:=' + str(args.rviz).lower(),
               # Go2内蔵の障害物回避は安全装置として常に有効のまま（実機走行中も無効にしない）。
               'disable_builtin_avoid:=false']
    if args.network_interface:
        command.append('network_interface:=' + args.network_interface)
    if model:
        command.append('model:=' + model)
    return command


def wait_for_final_voice(spin, children, voice, timeout=20.):
    import rclpy
    baseline = voice.played_count()
    print('到着・中止の音声案内を再生しています。', flush=True)
    until = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < until:
        spin()
        if voice.finished_after(baseline):
            return True
        try:
            children.check()
        except RuntimeError:
            return False
    print('音声案内の完了を確認できませんでした。', file=sys.stderr, flush=True)
    return False


if __name__ == '__main__':
    raise SystemExit(main())
