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

from map_model import DestinationRegistry, parse_request
from navigation_config import import_editor_config

ROOT = Path(__file__).resolve().parent
STOP_WORDS = {'stop', 'cancel', '停止', '止まって', '止めて', 'ストップ', '取消'}
QUIT_WORDS = {'quit', 'exit', '終了'}
TERMINAL = {'arrived', 'plan_complete', 'failed', 'canceled', 'rejected', 'rejected_by_server', 'cancel_unconfirmed'}
STATUS_NAMES = {'ready': '待機', 'planning': '経路を計画中', 'planned': '経路を計算しました',
                'plan_complete': '経路計画が完了しました（移動なし）', 'arrived': '目的地に到着しました',
                'failed': '移動または計画に失敗しました', 'canceled': '取り消しました',
                'canceling': '停止・取消中', 'rejected': '指示を実行できません',
                'rejected_by_server': 'Nav2が指示を受け付けませんでした',
                'rejected_busy': '処理中のため新しい指示を受け付けません',
                'cancel_unconfirmed': '停止確認が必要です。実機の停止後に再起動してください'}


class Children:
    def __init__(self):
        self.items, self.logs = [], []

    def start(self, name, arguments, *, command=None):
        folder = ROOT / 'logs'
        folder.mkdir(exist_ok=True)
        log = (folder / (name + '_' + str(time.time_ns()) + '.log')).open('w', encoding='utf8')
        command = command if command is not None else [sys.executable, '-u', str(ROOT / name)]
        process = subprocess.Popen(command + arguments,
                                   cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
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
                process.wait(timeout=5)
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
    p.add_argument('--external-bridge', action='store_true', help='別端末で起動した同梱GO2 bridgeを使う')
    p.add_argument('--state-topic', default='/sportmodestate')
    p.add_argument('--scan-topic', default='/scan')
    p.add_argument('--odom-topic', default='/odom')
    p.add_argument('--cmd-topic', default='/cmd_vel')
    p.add_argument('--with-perception', action='store_true', help='LiDAR近接・進行方向通知を同時起動する')
    p.add_argument('--cloud-topic', default='/utlidar/cloud')
    p.add_argument('--publish-lidar-tf', action='store_true', help='既存のLiDAR TFがない場合だけ記録済み変換を配信する')
    p.add_argument('--enable-detector', action='store_true', help='校正済みカメラ入力を使うYOLO通知も起動する')
    p.add_argument('--image-topic', default='/camera/image_raw')
    p.add_argument('--camera-info-topic', default='/camera/camera_info')
    p.add_argument('--calibration-file', default='')
    p.add_argument('--image-is-rectified', action='store_true')
    p.add_argument('--camera', choices=('none', 'gst', 'sdk2'), default='none',
                   help='カメラ映像の取得方法（none=既存Topicを使う）。probe_go2_camera.shの推奨に従う')
    p.add_argument('--network-interface', default='', help='Go2に接続したNIC名（--camera gst/sdk2）')
    p.add_argument('--rviz', action='store_true', help='地図・経路・YOLO映像のRVizを開く')
    p.add_argument('--keep-builtin-avoid', action='store_true',
                   help='Go2内蔵の障害物回避を無効にしない（既定は--live --enable-detectorの起動中だけ無効にし終了時に戻す）')
    p.add_argument('--start-scan', action='store_true', help='既存LaserScanがない場合だけ点群から変換する')
    p.add_argument('--scan-min-height', type=float, help='base_link基準の最小障害物高さ[m]')
    p.add_argument('--scan-max-height', type=float, help='base_link基準の最大障害物高さ[m]')
    p.add_argument('--ready-timeout', type=float, default=30.)
    return p


def main(argv=None):
    p = parser()
    args, ros_args = p.parse_known_args(argv)
    if not math.isfinite(args.ready_timeout) or args.ready_timeout <= 0:
        p.error('準備待ち時間は正の数値にしてください')
    if args.start_scan and (args.scan_min_height is None or args.scan_max_height is None
                           or not all(math.isfinite(v) for v in (args.scan_min_height, args.scan_max_height))
                           or args.scan_min_height >= args.scan_max_height):
        p.error('--start-scanには有効な--scan-min-height < --scan-max-heightが必要です')
    if (args.enable_detector or args.publish_lidar_tf or args.camera != 'none' or args.rviz) \
            and not args.with_perception:
        p.error('--enable-detector/--publish-lidar-tf/--camera/--rvizには--with-perceptionが必要です')
    if args.camera != 'none' and not args.network_interface:
        p.error('--camera gst/sdk2には--network-interface（Go2に接続したNIC名）が必要です')
    try:
        if args.import_config:
            import_editor_config(args.import_config, args.config)
            print('編集済みの目的地設定を取り込みました。', flush=True)
        registry = DestinationRegistry(args.config)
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
        return run_ros(args, ros_args, registry, request)
    except (ValueError, OSError, KeyError, ImportError, RuntimeError) as exc:
        print('中止: ' + str(exc), file=sys.stderr)
        if isinstance(exc, ImportError):
            print('GO2に接続したROS 2 Humble環境で実行し、先にunitree_ros2/setup.shを読み込んでください。', file=sys.stderr)
        return 2


def run_ros(args, ros_args, registry, one_request):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from destination_node import create_node_class
    children, node = Children(), None
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    previous = {}
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
        sig = getattr(signal, name, None)
        if sig is not None:
            previous[sig] = signal.signal(sig, interrupt)
    try:
        node = create_node_class()(registry, args.live)
        if args.with_perception:
            from perception_monitor import PerceptionMonitor
            # YOLOを使う場合は、人の前での停止判定が正常なことも移動の条件にする。
            monitor = PerceptionMonitor(node, require_guard=args.enable_detector)
            node.perception_ready_reason = monitor.ready_reason
        # Discover before choosing whether to start another navigation/command process.
        until = time.monotonic() + 1
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        if args.with_perception:
            if any(node.count_publishers(topic) for topic in ('/navigation/proximity', '/navigation/navigation_state')):
                raise RuntimeError('障害物・方向通知が既に起動しています。重複起動せず既存の構成を確認してください')
            children.start('perception', [
                'launch', 'go2_perception', 'go2_field.launch.py',
                'cloud_topic:=' + args.cloud_topic, 'odom_topic:=' + args.odom_topic,
                'cmd_vel_topic:=' + args.cmd_topic, 'state_topic:=' + args.state_topic,
                'publish_lidar_tf:=' + str(args.publish_lidar_tf).lower(),
                'enable_detector:=' + str(args.enable_detector).lower(),
                'image_topic:=' + args.image_topic, 'camera_info_topic:=' + args.camera_info_topic,
                'image_is_rectified:=' + str(args.image_is_rectified).lower(),
                'camera:=' + args.camera, 'rviz:=' + str(args.rviz).lower(),
                # この入口はカメラでの停止を前提に内蔵回避を切るので、perception.yamlの既定によらず有効にする。
                'person_stop:=true',
                # 内蔵回避を切るのは、こちらが実機を動かし人の前での停止判定もある場合だけ。
                'disable_builtin_avoid:=' + str(args.live and args.enable_detector
                                                and not args.keep_builtin_avoid).lower(),
            ] + (['calibration_file:=' + args.calibration_file] if args.calibration_file else [])
              + (['network_interface:=' + args.network_interface] if args.network_interface else []),
                command=['ros2'])
        if args.start_scan:
            if node.count_publishers(args.scan_topic):
                raise RuntimeError('LaserScanが既に配信されています。--start-scanを外してください')
            children.start('start_scan.py', ['--cloud-topic', args.cloud_topic, '--scan-topic', args.scan_topic,
                           '--min-height', str(args.scan_min_height), '--max-height', str(args.scan_max_height)])
        if args.start_nav2:
            if node.planner.server_is_ready() or node.navigator.server_is_ready():
                raise RuntimeError('Nav2が既に起動しています。--start-nav2を外してください')
            children.start('start_nav2.py', ['--config', str(registry.path), '--scan-topic', args.scan_topic, '--odom-topic', args.odom_topic])
        if args.live and not args.external_bridge:
            if node.count_publishers('/go2_nav/bridge_status') or node.count_publishers('/api/sport/request'):
                raise RuntimeError('既存の移動指令送信元があります。同梱bridgeを別起動している場合は--external-bridgeを指定してください')
            children.start('go2_velocity_bridge.py', ['--live', '--state-topic', args.state_topic, '--scan-topic', args.scan_topic, '--cmd-topic', args.cmd_topic])
        deadline, last_reason = time.monotonic() + args.ready_timeout, None
        print('現在地・地図・経路計画機能の準備を確認しています。', flush=True)
        while rclpy.ok():
            children.check()
            rclpy.spin_once(node, timeout_sec=.05)
            reason = node.ready_reason()
            if reason is None:
                break
            if reason != last_reason:
                print('準備待ち: ' + reason, flush=True)
                last_reason = reason
            if time.monotonic() >= deadline:
                raise RuntimeError('準備が完了しませんでした: ' + reason)
        print('実機移動モード' if args.live else '経路計画モード（実機は移動しません）', flush=True)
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
        while rclpy.ok():
            children.check()
            rclpy.spin_once(node, timeout_sec=.05)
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
                print(label + (': ' + str(status['reason']) if status.get('reason') else ''), flush=True)
                previous_status = signature
            if one_request is not None and submitted and status['state'] in TERMINAL:
                return 0 if status['state'] in ('arrived', 'plan_complete') else 1
        return 0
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
                rclpy.spin_once(node, timeout_sec=.02)
        children.close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
