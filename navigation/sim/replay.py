#!/usr/bin/env python3
"""走行の記録（logs/nav_record_*.pkl）を再生し、エンジンに何が見えていたか・なぜ止まったかを調べる。実機には何も送らない。

  python navigation/sim/replay.py                    # 最新の記録。経過の表と、同じ名前の.pngを出す
  python navigation/sim/replay.py <記録.pkl> --at 23.5   # 目的地の指示から23.5秒後の地図を描く
  python navigation/sim/replay.py --reached I23    # 実際に着いたマットがI23なら、次に指定する --start-yaw を計算する
図：黒=障害物、薄赤=通れない範囲、緑=歩いた跡、青=経路、赤枠=機体、赤丸=目的地。
記録は点群と姿勢の生データなので、今のlocal_nav.pyの設定でもう一度判断し直した結果も出る（「再計算」の列）。
"""
import argparse
import collections
import math
from pathlib import Path
import pickle
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
NAV = HERE.parent / 'ros2_ws/src/go2_mat_navigation'
sys.path[:0] = [str(HERE), str(NAV)]
from go2_local_nav import FIELD_PROFILE, quat_matrix, quaternion_yaw, static_cells, yaw_matrix  # noqa: E402
from local_nav import LocalNavigator, wrap  # noqa: E402
from map_model import DestinationRegistry  # noqa: E402
from mat_navigate import CONFIG  # noqa: E402


def load(path):
    items = []
    with open(path, 'rb') as stream:
        while True:
            try:
                items.append(pickle.load(stream))
            except (EOFError, pickle.UnpicklingError):   # 強制終了で最後の1件が欠けることがある
                return items


def draw(path, nav, trail, pose, goal, scale=4):
    import cv2
    h, w = nav.grid.height, nav.grid.width
    image = np.full((h, w, 3), 255, np.uint8)
    image[nav.planner.distances(nav.blocked) < nav.cfg.hard_clearance] = (215, 215, 255)
    image[nav.blocked] = (50, 50, 50)
    image = cv2.resize(image[::-1], (w * scale, h * scale), interpolation=cv2.INTER_NEAREST)
    res = nav.grid.res
    px = lambda x, y: (int(x / res * scale), int((h * res - y) / res * scale))
    for i in range(0, int(w * res) + 1):
        cv2.line(image, px(i, 0), px(i, h * res), (235, 235, 235), 1)
    for i in range(0, int(h * res) + 1):
        cv2.line(image, px(0, i), px(w * res, i), (235, 235, 235), 1)
        cv2.putText(image, str(i), px(.05, i), cv2.FONT_HERSHEY_SIMPLEX, .35, (150, 150, 150), 1)
    for a, b in zip(trail, trail[1:]):
        cv2.line(image, px(*a[:2]), px(*b[:2]), (0, 160, 0), 2)
    if nav.path is not None:
        for a, b in zip(nav.path, nav.path[1:]):
            cv2.line(image, px(*a), px(*b), (255, 80, 0), 2)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    body = [px(x + c * u - s * v, y + s * u + c * v) for u, v in ((.35, .155), (.35, -.155), (-.35, -.155), (-.35, .155))]
    cv2.polylines(image, [np.array(body)], True, (0, 0, 255), 2)
    cv2.line(image, px(x, y), px(x + .35 * c, y + .35 * s), (0, 0, 255), 2)
    if goal is not None:
        cv2.circle(image, px(*goal), 7, (0, 0, 255), 2)
    cv2.imwrite(str(path), image)


def corrected_start(start, believed, actual):
    """地図上で着いたつもりの位置believedと、実際の位置actualから、出発時の本当の向き[度]と、歩いた距離の比を求める。

    行き先のずれの大半は、置いたときの向きの誤差（7 m先では1度で約12 cm）。同じ置き方なら次も同じだけずれる。
    """
    a, b = [(p[0] - start[0], p[1] - start[1]) for p in (believed, actual)]
    turn = wrap(math.atan2(b[1], b[0]) - math.atan2(a[1], a[0]))
    return math.degrees(wrap(start[2] + turn)), math.hypot(*b) / max(1e-6, math.hypot(*a))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('record', nargs='?', help='省略時は、最後に目的地へ走った記録')
    p.add_argument('--at', type=float, help='この秒数（目的地の指示から）の地図を描く。省略時は最後')
    p.add_argument('--reached', metavar='マット', help='実際に着いたマット番号（例 I23）か「x,y」。向きの補正値を計算する')
    p.add_argument('--out', help='図の保存先（既定は記録と同じ場所の.png）')
    p.add_argument('--config', default=str(CONFIG))
    args = p.parse_args()
    if args.record:
        record = Path(args.record)
        items = load(record)
        if not items:
            sys.exit(f'記録が空です（走行中か、始まる前に終わった）: {record}')
    else:
        # 起動して待っていただけの記録は飛ばす。
        files = sorted((NAV / 'logs').glob('nav_record_*.pkl'), key=lambda f: f.stat().st_mtime, reverse=True)
        record, items = next(((f, items) for f, items in ((f, load(f)) for f in files)
                              if any(item[0] == 'goal' for item in items)), (None, None))
        if record is None:
            sys.exit('目的地へ走った記録がありません: ' + str(NAV / 'logs'))
    import yaml
    profile = yaml.safe_load(FIELD_PROFILE.read_text(encoding='utf-8'))
    lidar_r, lidar_t = quat_matrix(*profile['quaternion_xyzw']), np.asarray(profile['translation_m'], float)
    registry = DestinationRegistry(args.config)
    model = registry.map
    nav = LocalNavigator(model.width, model.height, model.resolution, model.origin[:2], static_cells(model))
    goal, start, last_print, trail, pose, placed = None, None, -math.inf, [], None, None
    turned, states, clouds, near = 0., collections.Counter(), 0, collections.Counter()
    first = items[0][1] if items else 0.
    print(f'{record}  {len(items)}件')
    for item in items:
        kind, now = item[0], item[1]
        if start is not None and args.at is not None and now - start > args.at:
            break
        if kind == 'cloud':
            _, _, points, odom, offset = item
            ox, oy, angle = offset
            c, s = math.cos(angle), math.sin(angle)
            pose = (ox + c * odom[0] - s * odom[1], oy + s * odom[0] + c * odom[1], wrap(angle + quaternion_yaw(odom[2])))
            placed = placed or pose
            base = points.astype(np.float32) @ lidar_r.T + lidar_t
            nav.on_cloud(base, yaw_matrix(angle) @ quat_matrix(*odom[2]), pose, lidar_t, now)
            clouds += 1
            close = base[(np.abs(base[:, 0]) < .7) & (np.abs(base[:, 1]) < .6) & (base[:, 2] > -.27) & (base[:, 2] < .3)]
            near.update({tuple(v) for v in np.round(close[:, :2] / .05).astype(int)})
        elif kind == 'goal':
            goal, start = item[2], now
            nav.set_goal(goal)
            trail, turned, states = [], 0., collections.Counter()
            print(f'目的地=({goal[0]:.2f}, {goal[1]:.2f})  指示までの点群={clouds}  床={np.round(nav.floor.plane, 3).tolist()}')
            print('   秒  状態     位置(x, y, 向き)       指令(前, 左, 旋回)     | 再計算 状態   前方の空き  妨げている物')
        elif kind == 'step' and start is not None:
            _, _, pose, command = item
            if trail:
                turned += abs(wrap(pose[2] - trail[-1][2]))
            trail.append(pose)
            states[command[3]] += 1
            again = nav.step(now, pose)
            if now - last_print >= 1.:
                last_print = now
                block = '' if again.blocked_xy is None else f'({again.blocked_xy[0]:.2f}, {again.blocked_xy[1]:.2f})'
                print(f'{now - start:6.1f} {command[3]:7s} ({pose[0]:5.2f},{pose[1]:6.2f},{math.degrees(pose[2]):+5.0f})  '
                      f'({command[0]:+.2f},{command[1]:+.2f},{command[2]:+.2f})  | {again.state:7s} {again.free:.2f} {block}')
        elif kind == 'end' and start is not None:
            print(f'{now - start:6.1f} 終了: {item[2]}')
    if len(trail) > 1:
        path = np.asarray(trail)
        walked = float(np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1])).sum())
        print(f'移動 {walked:.1f} m、回転 {math.degrees(turned):.0f}度、' + '、'.join(f'{k} {v / 10:.0f}秒' for k, v in states.most_common()))
    if args.reached and placed and pose:
        if ',' in args.reached:
            actual = tuple(float(v) for v in args.reached.split(','))
        else:
            point = registry.resolve(args.reached)
            actual = (point['x'], point['y'])
        yaw, scale = corrected_start(placed, pose, actual)
        print(f'出発 ({placed[0]:.2f}, {placed[1]:.2f}, {math.degrees(placed[2]):.1f}度) → 地図上の到着 ({pose[0]:.2f}, {pose[1]:.2f})、'
              f'実際 ({actual[0]:.2f}, {actual[1]:.2f})')
        print(f'★ 同じ置き方をするなら、次は --start-yaw {yaw:.1f} を指定する（今回 {math.degrees(placed[2]):.1f}）。'
              f'実際の移動距離はオドメトリの{scale:.2f}倍')
    # 機体と一緒に動く点（ケーブル・脚など）。多い升が障害物から除く範囲（local_nav.pyのbody_*）の外にあれば広げる。
    c = nav.cfg
    sticky = [(ix * .05, iy * .05, n / max(1, clouds)) for (ix, iy), n in near.most_common(40) if n > .25 * clouds]
    outside = [f'(前{x:+.2f},左{y:+.2f}) {r:.0%}' for x, y, r in sticky
               if not (c.body_back < x < c.body_front and c.body_right < y < c.body_left)]
    print(f'点群 {clouds}回（{clouds / max(1e-6, items[-1][1] - first):.1f}回/秒）。機体のすぐ近くにいつもある点: {len(sticky)}か所'
          + ('、うち除外範囲の外: ' + ' '.join(outside) if outside else '（すべて除外範囲の中）'))
    if pose is not None:
        if nav.goal is None:
            nav.blocked = nav.grid.occupied() | nav.static
        out = Path(args.out) if args.out else record.with_suffix('.png')
        draw(out, nav, trail, pose, goal)
        print('図:', out)


if __name__ == '__main__':
    main()
