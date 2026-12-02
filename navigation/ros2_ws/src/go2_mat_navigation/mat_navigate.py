#!/usr/bin/env python3
"""Use the mat map with the existing goal/planning/navigation interface."""
from pathlib import Path
import argparse
import sys

import navigate
from map_model import DestinationRegistry

CONFIG = Path(__file__).resolve().parent / 'mat_map' / 'config' / 'destinations.json'


def main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    if any(a == '--config' or a.startswith('--config=') or a == '--import-config' or a.startswith('--import-config=') for a in arguments):
        print('マット用地図を使用します。別地図や編集JSONの指定にはnavigate.pyを使ってください。', file=sys.stderr)
        return 2
    helper = argparse.ArgumentParser(add_help=False)
    helper.add_argument('--offline-start-mat', help='静的な計画確認用の始点。実機の初期位置設定ではありません')
    extra, arguments = helper.parse_known_args(arguments)
    if extra.offline_start_mat:
        if '--offline-start' in arguments:
            print('始点の指定方法は1つだけにしてください。', file=sys.stderr)
            return 2
        try:
            start = DestinationRegistry(CONFIG).resolve(extra.offline_start_mat)
        except (ValueError, OSError, KeyError) as exc:
            print('中止: ' + str(exc), file=sys.stderr)
            return 2
        arguments += ['--offline-start', str(start['x']), str(start['y'])]
    return navigate.main(['--config', str(CONFIG)] + arguments)


if __name__ == '__main__':
    sys.exit(main())
