#!/usr/bin/env python3
"""Start the mat map and align odometry to a physical initial pose. No Move publisher."""
import argparse
import json
import math
from pathlib import Path
import signal
import sys
import time

from map_model import DestinationRegistry
from mat_navigate import CONFIG
from navigate import Children

ROOT = Path(__file__).resolve().parent


def commands(args):
    registry = DestinationRegistry(args.config)
    if registry.config.get('localization_mode') != 'initial_pose_odometry':
        raise ValueError('初期位置指定方式のマット用設定を指定してください')
    point = registry.resolve(args.initial_mat if args.initial_mat else dict(x=args.initial_xy[0], y=args.initial_xy[1]))
    if not math.isfinite(args.yaw_deg):
        raise ValueError('向きは有限の数値にしてください')
    initial = [str(point['x']), str(point['y']), str(math.radians(args.yaw_deg))]
    return [('initial_pose_anchor.py', ['--initial', *initial]),
            ('start_nav2.py', ['--config', str(Path(args.config).resolve()), '--scan-topic', args.scan_topic, '--odom-topic', args.odom_topic])]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    initial = p.add_mutually_exclusive_group(required=True)
    initial.add_argument('--initial-mat', help='GO2を置いたマット番号。中心へ機体の基準点を合わせる')
    initial.add_argument('--initial-xy', nargs=2, type=float, metavar=('X', 'Y'))
    p.add_argument('--yaw-deg', required=True, type=float, help='右向き0度、上向き90度')
    p.add_argument('--initial-position-verified', action='store_true', help='実際の位置・向きに機体を合わせ、停止中であることを確認済み')
    p.add_argument('--scan-topic', default='/scan')
    p.add_argument('--odom-topic', default='/odom')
    p.add_argument('--config', default=str(CONFIG))
    p.add_argument('--dry-run', action='store_true', help='起動内容を表示するだけ。ROS不要')
    args = p.parse_args(argv)
    children, previous = Children(), {}
    try:
        items = commands(args)
        if args.dry_run:
            print(json.dumps(items, ensure_ascii=False, indent=2))
            return 0
        if not args.initial_position_verified:
            raise ValueError('機体を指定した位置・向きに合わせて停止させ、--initial-position-verifiedを指定してください')
        from robot_preflight import check_navigation_start
        check_navigation_start(args.scan_topic)
        def interrupt(signum, frame):
            raise KeyboardInterrupt
        for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
            sig = getattr(signal, name, None)
            if sig is not None:
                previous[sig] = signal.signal(sig, interrupt)
        for name, arguments in items:
            children.start(name, arguments)
        print('マット地図・初期位置の対応付け・Nav2を起動しています。移動指令は送信しません。\n'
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
        children.close()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    sys.exit(main())
