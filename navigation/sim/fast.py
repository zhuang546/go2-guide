#!/usr/bin/env python3
"""local_nav.pyを教室モデルの中で早送りで走らせる（ROS不要・実機には何も送らない）。

  python fast.py --kind aisle --seeds 0-19          # 20通りの教室で走らせ、到着・接触・旋回量を表示
  python fast.py --kind stagger --seeds 3 --plot out.png --verbose
"""
import argparse
import json
import math
from multiprocessing import Pool
import os
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
# NAV_DIR：別の版のlocal_nav.pyと比べるときに、その置き場所を指定する
sys.path.insert(0, os.environ.get('NAV_DIR') or str(Path(__file__).resolve().parent.parent / 'ros2_ws/src/go2_mat_navigation'))
from local_nav import LocalNavigator, NavConfig, wrap  # noqa: E402
from world import (LIDAR_R, LIDAR_XYZ, Go2Motion, L1Scanner, body_gap, classroom, rpy_matrix)  # noqa: E402

RES, W, H = .05, 140, 270


def static_border():
    edge = np.zeros((H, W), bool)
    edge[0], edge[-1], edge[:, 0], edge[:, -1] = True, True, True, True
    return edge


def run(job):
    kind, seed, options = job
    rng = np.random.default_rng(seed + 1000)
    world, start, goal = classroom(kind, seed, crossing=options.get('crossing', False))
    robot = Go2Motion(*start, rng=rng, odom_yaw_drift=options.get('yaw_drift', 0.) * rng.choice([-1, 1]))
    scanner = L1Scanner(rng=rng)
    nav = LocalNavigator(W, H, RES, static=static_border(), config=options.get('config', NavConfig()))
    limit = options.get('timeout', 150.)
    dt, t, go = .02, 0., 3.
    clouds, trace, states = [], [], {}
    min_gap, contact_time = math.inf, 0.
    result, last_state, next_cloud, next_control = 'timeout', None, 0., 0.
    offset = start      # オドメトリの原点を出発点に合わせる（initial_pose_anchorと同じ）
    def estimate():
        c, s = math.cos(offset[2]), math.sin(offset[2])
        return (offset[0] + c * robot.ox - s * robot.oy, offset[1] + s * robot.ox + c * robot.oy, wrap(offset[2] + robot.oyaw))
    cpu = 0.
    while t < limit:
        robot.step(dt)
        t += dt
        if t >= next_cloud:
            next_cloud += 1 / 15.
            k = options.get('harsh', 0.)
            points = scanner.scan(world, t, robot.x, robot.y, robot.yaw, robot.roll, robot.pitch,
                                  dropout=.12 + .25 * k, noise=.015 + .015 * k, stray=2 + 6 * k)
            pose = estimate()
            wobble = rng.normal(0, .004 + .008 * options.get('harsh', 0.), 2)     # 姿勢推定の誤差
            clouds.append((t + .08, points @ LIDAR_R.T + LIDAR_XYZ, rpy_matrix(robot.roll + wobble[0], robot.pitch + wobble[1], pose[2]), pose))
        c0 = time.perf_counter()
        while clouds and clouds[0][0] <= t:
            _, points, rotation, pose = clouds.pop(0)
            nav.on_cloud(points, rotation, pose, LIDAR_XYZ, t)
        if t >= next_control:
            next_control += .1
            if t >= go and nav.goal is None:
                nav.set_goal(goal)
            if nav.goal is not None:
                cmd = nav.step(t, estimate())
                robot.move(cmd.vx, cmd.vy, cmd.wz)
                states[cmd.state] = states.get(cmd.state, 0) + .1
                if options.get('verbose') and (cmd.state != last_state or int(t * 10) % 10 == 0):
                    p = estimate()
                    print(f'{t:6.1f} {cmd.state:7s} v=({cmd.vx:.2f},{cmd.vy:+.2f},{cmd.wz:+.2f}) pos=({p[0]:.2f},{p[1]:.2f},{math.degrees(p[2]):+.0f}) '
                          f'free={cmd.free:.2f} gap={body_gap(world, t, robot.x, robot.y, robot.yaw):.2f} cost={nav.planner.cost_to_go(p[0], p[1]):.1f}'
                          f' block={None if cmd.blocked_xy is None else tuple(round(v, 2) for v in cmd.blocked_xy)}')
                last_state = cmd.state
                trace.append((robot.x, robot.y, robot.yaw))
                if cmd.state in ('arrived', 'failed'):
                    result = cmd.state
                    break
        cpu += time.perf_counter() - c0
        if t >= go and int(t / dt) % 5 == 0:
            gap = body_gap(world, t, robot.x, robot.y, robot.yaw)
            min_gap = min(min_gap, gap)
            if gap <= 0:
                contact_time += dt * 5
    summary = dict(kind=kind, seed=seed, result=result, seconds=round(t - go, 1), min_gap=round(min_gap, 3),
                   contact_s=round(contact_time, 1), travelled=round(robot.travelled, 1), turned_deg=round(math.degrees(robot.turned)),
                   backed_off=nav.stuck, to_goal=round(math.hypot(robot.x - goal[0], robot.y - goal[1]), 2),
                   states={k: round(v, 1) for k, v in states.items()}, cpu_load=round(cpu / t, 2))
    if options.get('plot'):
        plot(options['plot'], world, nav, trace, goal, t)
    return summary


def plot(path, world, nav, trace, goal, t):
    import cv2
    k = 8
    image = np.full((H, W, 3), 255, np.uint8)
    image[nav.planner.clearance < nav.cfg.hard_clearance] = (225, 225, 255)
    image[nav.grid.occupied()] = (60, 60, 60)
    image = cv2.resize(image[::-1], (W * k // 2, H * k // 2), interpolation=cv2.INTER_NEAREST)
    to_px = lambda x, y: (int(x / RES * k / 2), int((H * RES - y) / RES * k / 2))
    cyl, box = world.primitives(t)
    for b in box:
        cv2.rectangle(image, to_px(b[0], b[1]), to_px(b[3], b[4]), (200, 140, 60) if b[2] > .4 else (0, 140, 255), 1)
    for c in cyl:
        cv2.circle(image, to_px(c[0], c[1]), max(1, int(c[2] / RES * k / 2)), (200, 0, 200), 1)
    for a, b in zip(trace, trace[1:]):
        cv2.line(image, to_px(*a[:2]), to_px(*b[:2]), (0, 160, 0), 2)
    if nav.path is not None:
        for a, b in zip(nav.path, nav.path[1:]):
            cv2.line(image, to_px(*a), to_px(*b), (255, 0, 0), 1)
    if trace:
        x, y, yaw = trace[-1]
        c, s = math.cos(yaw), math.sin(yaw)
        corners = [to_px(x + c * u - s * v, y + s * u + c * v) for u, v in ((.35, .155), (.35, -.155), (-.35, -.155), (-.35, .155))]
        cv2.polylines(image, [np.array(corners)], True, (0, 0, 255), 2)
    cv2.circle(image, to_px(*goal), 6, (0, 0, 255), 2)
    cv2.imwrite(path, image)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--kind', default='aisle', choices=('aisle', 'narrow', 'blocked', 'goalbusy', 'crowd', 'stagger', 'open'))
    p.add_argument('--seeds', default='0-7')
    p.add_argument('--crossing', action='store_true', help='途中で人が横切る')
    p.add_argument('--timeout', type=float, default=150.)
    p.add_argument('--yaw-drift', type=float, default=0., help='1 m進むごとの向きのずれ[rad]')
    p.add_argument('--harsh', type=float, default=0., help='点の欠け・雑音・孤立点・傾きの誤差を増やす（1で大きめ）')
    p.add_argument('--plot')
    p.add_argument('--verbose', action='store_true')
    p.add_argument('--jobs', type=int, default=12)
    args = p.parse_args()
    if '-' in args.seeds:
        a, b = map(int, args.seeds.split('-'))
        seeds = list(range(a, b + 1))
    else:
        seeds = [int(s) for s in args.seeds.split(',')]
    options = dict(crossing=args.crossing, timeout=args.timeout, yaw_drift=args.yaw_drift, harsh=args.harsh, verbose=args.verbose)
    jobs = [(args.kind, s, dict(options, plot=(args.plot if len(seeds) == 1 else args.plot.replace('.png', f'_{s}.png')) if args.plot else None)) for s in seeds]
    if len(jobs) == 1:
        results = [run(jobs[0])]
    else:
        with Pool(min(args.jobs, len(jobs))) as pool:
            results = pool.map(run, jobs, chunksize=1)
    for r in results:
        print(json.dumps(r, ensure_ascii=False))
    n = len(results)
    ok = [r for r in results if r['result'] == 'arrived']
    print(f"arrived {len(ok)}/{n}  no-contact {sum(r['contact_s'] == 0 for r in results)}/{n}  "
          f"median {np.median([r['seconds'] for r in results]):.0f}s  turned(median) {np.median([r['turned_deg'] for r in results]):.0f}deg")


if __name__ == '__main__':
    main()
