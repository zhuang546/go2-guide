#!/usr/bin/env python3
"""マット地図とNav2を起動し、実機の初期位置にオドメトリを合わせる。"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

from map_model import DestinationRegistry
from mat_navigate import CONFIG
from go2_restamp import RESTAMPED_CLOUD, RESTAMPED_ODOM
from navigate import Children
from navigation_config import nav_engine

ROOT = Path(__file__).resolve().parent
FIELD_PROFILE = ROOT.parent / 'go2_perception' / 'config' / 'go2_field.yaml'


def commands(args):
    registry = DestinationRegistry(args.config)
    if registry.config.get('localization_mode') != 'initial_pose_odometry':
        raise ValueError('初期位置指定方式のマット用設定を指定してください')
    point = registry.resolve(args.initial_mat if args.initial_mat else dict(x=args.initial_xy[0], y=args.initial_xy[1]))
    if not math.isfinite(args.yaw_deg):
        raise ValueError('向きは有限の数値にしてください')
    initial = [str(point['x']), str(point['y']), str(math.radians(args.yaw_deg))]
    anchor = ('initial_pose_anchor.py', ['--initial', *initial])
    if nav_engine() == 'local':
        if not args.prepare_go2_inputs:
            raise ValueError('走行エンジンlocalにはGO2の点群が必要です。既存のScanを使う場合はGO2_NAV_ENGINE=nav2にしてください')
        return [anchor, ('go2_local_nav.py', ['--config', str(Path(args.config).resolve()), '--odom-topic', args.odom_topic])]
    return [anchor,
            ('start_nav2.py', ['--config', str(Path(args.config).resolve()), '--scan-topic', args.scan_topic, '--odom-topic', args.odom_topic,
                               '--progress-timeout', str(args.progress_timeout)])]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    initial = p.add_mutually_exclusive_group(required=True)
    initial.add_argument('--initial-mat', help='GO2を置いたマット番号。中心へ機体の基準点を合わせる')
    initial.add_argument('--initial-xy', nargs=2, type=float, metavar=('X', 'Y'))
    p.add_argument('--yaw-deg', required=True, type=float, help='右向き0度、上向き90度')
    p.add_argument('--initial-position-verified', action='store_true', help='実際の位置・向きに機体を合わせ、停止中であることを確認済み')
    p.add_argument('--scan-topic', default='/scan')
    p.add_argument('--odom-topic')
    p.add_argument('--prepare-go2-inputs', action='store_true', help='実機設定のLiDAR・Scan・Odometry TFも起動する')
    p.add_argument('--config', default=str(CONFIG))
    p.add_argument('--progress-timeout', type=float, default=15.0, help='Nav2が進捗なしで中止するまでの秒数')
    p.add_argument('--dry-run', action='store_true', help='起動内容を表示するだけ。ROS不要')
    args = p.parse_args(argv)
    children, previous = Children(), {}
    try:
        profile = None
        if args.prepare_go2_inputs:
            import yaml
            profile = yaml.safe_load(FIELD_PROFILE.read_text(encoding='utf-8'))
        # 実機入力を起動する場合、GO2の時刻をPCの時計へ直した点群・オドメトリ（go2_restamp.py）を使う。
        args.odom_topic = RESTAMPED_ODOM if profile else (args.odom_topic or '/odom')
        items = commands(args)
        if args.dry_run:
            print(json.dumps(items, ensure_ascii=False, indent=2))
            return 0
        if not args.initial_position_verified:
            raise ValueError('機体を指定した位置・向きに合わせて停止させ、--initial-position-verifiedを指定してください')
        from robot_preflight import check_navigation_start
        def interrupt(signum, frame):
            raise KeyboardInterrupt
        for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
            sig = getattr(signal, name, None)
            if sig is not None:
                previous[sig] = signal.signal(sig, interrupt)
        if profile:
            frame = profile['lidar_frame']
            if profile['base_frame'] != 'base_link':
                raise ValueError('実機設定のbase_frameがbase_linkではありません')
            transform = profile['translation_m'] + profile['quaternion_xyzw']
            if len(transform) != 7 or not all(math.isfinite(v) for v in transform):
                raise ValueError('実機設定のLiDAR TFが不正です')
            check_navigation_start(args.scan_topic, before_inputs_lidar_frame=frame)
            tf_args = [item for option, value in zip(('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'), transform)
                       for item in ('--' + option, str(value))]
            children.start_command('lidar_tf', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                                               *tf_args, '--frame-id', 'base_link', '--child-frame-id', frame])
            children.start('go2_restamp.py', ['--cloud-topic', profile['cloud_topic'], '--odom-topic', profile['odom_topic']])
            children.start('native_odometry_tf.py', ['--odom-topic', RESTAMPED_ODOM])
            # 現場で調整できるよう、床からの高さの下限と機体自身を除く距離は環境変数で替えられる
            # （scripts/go2_local.env に書ける）。既定は床（z≈-0.365）+約0.10 mと0.15 m。
            children.start('start_scan.py', ['--cloud-topic', RESTAMPED_CLOUD, '--scan-topic', args.scan_topic,
                                             '--min-height', os.environ.get('GO2_SCAN_MIN_HEIGHT', '-0.26'),
                                             '--max-height', '0.60',
                                             '--range-min', os.environ.get('GO2_SCAN_RANGE_MIN', '0.15')])
        check_navigation_start(args.scan_topic)
        for name, arguments in items:
            children.start(name, arguments)
        print(f'マット地図・初期位置の対応付け・走行エンジン（{nav_engine()}）を起動しています。\n'
              'この端末は起動したままにし、別端末でmat_navigate.pyを実行してください。\n'
              '機体を持ち上げたりオドメトリをリセットした場合は、停止して初期位置を再設定してください。', flush=True)
        while True:
            children.check()
            time.sleep(.2)
    except KeyboardInterrupt:
        return 130
    except (ValueError, OSError, ImportError, RuntimeError, KeyError) as exc:
        print('中止: ' + str(exc), file=sys.stderr)
        return 2
    finally:
        for sig in previous:
            signal.signal(sig, signal.SIG_IGN)
        children.close()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    sys.exit(main())
