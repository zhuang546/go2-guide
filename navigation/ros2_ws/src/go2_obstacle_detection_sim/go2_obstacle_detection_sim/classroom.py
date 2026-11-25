"""テスト専用：架空の教室データの読み込み、仮想スキャン点群の生成、仮想LiDARの計算。

ROSに依存しない。障害物はすべて床に置いた直方体（箱）として扱い、
箱は[x_min, y_min, x_max, y_max, 高さ]の5要素で表す。単位はm。
"""

from dataclasses import dataclass

import numpy as np
import yaml

CHAIR_SIZE = 0.45
CHAIR_HEIGHT = 0.9
WALL_THICKNESS = 0.1


@dataclass
class World:
    boxes: np.ndarray  # (N, 5)：壁・机・椅子
    width: float
    depth: float
    start: dict        # {x, y, yaw}
    goal: dict         # {x, y, yaw}


def chair_box(x, y):
    """中心(x, y)の椅子の箱。"""
    half = CHAIR_SIZE / 2.0
    return [x - half, y - half, x + half, y + half, CHAIR_HEIGHT]


def load_world(path):
    """教室データ（YAML）を読み込む。壁は部屋の外周に厚さ0.1mの箱として加える。"""
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    width, depth = data["room"]["width"], data["room"]["depth"]
    height, t = data["room"]["wall_height"], WALL_THICKNESS
    walls = [
        [-t, -t, width + t, 0.0, height],      # 下
        [-t, depth, width + t, depth + t, height],  # 上
        [-t, 0.0, 0.0, depth, height],         # 左
        [width, 0.0, width + t, depth, height],  # 右
    ]
    boxes = walls + data["desks"] + [chair_box(x, y) for x, y in data["chairs"]]
    return World(np.array(boxes, dtype=float), width, depth, data["start"], data["goal"])


def scan_points(world, spacing=0.05):
    """教室全体をLiDARでスキャンしたような点群(N, 3)を作る。

    床（z=0）全面と、各箱の4つの側面・上面に点を置く。spacingは地図の格子の大きさに合わせる。
    経路担当が受け取る「スキャン点群」の代わりとして、build_mapの入力に使う。
    """
    half = spacing / 2.0
    # 箱の面の水平方向はspacingの1/3間隔にする。格子と同じ間隔だと、浮動小数点の丸めで
    # 点が隣の格子に寄り、点が1つもない格子（壁の穴・机の縞模様）ができるため。
    fine = spacing / 3.0
    xs, ys = np.meshgrid(np.arange(half, world.width, spacing),
                         np.arange(half, world.depth, spacing))
    parts = [np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])]
    for x0, y0, x1, y1, h in world.boxes:
        bx = np.arange(x0, x1 + fine / 2.0, fine)
        by = np.arange(y0, y1 + fine / 2.0, fine)
        bz = np.arange(0.0, h + half, spacing)
        for fixed_y in (y0, y1):  # x方向に伸びる2つの側面
            gx, gz = np.meshgrid(bx, bz)
            parts.append(np.column_stack([gx.ravel(), np.full(gx.size, fixed_y), gz.ravel()]))
        for fixed_x in (x0, x1):  # y方向に伸びる2つの側面
            gy, gz = np.meshgrid(by, bz)
            parts.append(np.column_stack([np.full(gy.size, fixed_x), gy.ravel(), gz.ravel()]))
        gx, gy = np.meshgrid(bx, by)  # 上面
        parts.append(np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, h)]))
    return np.vstack(parts)


def lidar_points(boxes, x, y, yaw, beams, heights, max_range):
    """位置(x, y)・向きyawにある仮想LiDARの反射点を、ロボット座標系の(N, 3)で返す。

    水平な光線をbeams本、heightsの各高さで飛ばし、その高さより背の高い箱のうち
    最も近い面で反射させる。max_range以内に箱がない光線は点を作らない。
    """
    angles = np.linspace(-np.pi, np.pi, beams, endpoint=False)  # ロボット正面からの角度
    dx, dy = np.cos(angles + yaw), np.sin(angles + yaw)
    dx = np.where(np.abs(dx) < 1e-9, 1e-9, dx)  # 0除算を避ける
    dy = np.where(np.abs(dy) < 1e-9, 1e-9, dy)
    x0, y0, x1, y1, h = (boxes[:, i][None, :] for i in range(5))
    # 光線と箱（x・yの帯の重なり）の交差をslab法で一度に求める。形状は(光線, 箱)。
    tx0, tx1 = (x0 - x) / dx[:, None], (x1 - x) / dx[:, None]
    ty0, ty1 = (y0 - y) / dy[:, None], (y1 - y) / dy[:, None]
    near = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
    far = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
    hit = (far >= near) & (near > 0.0)
    parts = []
    for z in heights:
        distance = np.where(hit & (h >= z), near, np.inf).min(axis=1)
        ok = distance <= max_range
        r, a = distance[ok], angles[ok]
        parts.append(np.column_stack([r * np.cos(a), r * np.sin(a), np.full(r.size, z)]))
    return np.vstack(parts)


def blocked(boxes, x, y, radius):
    """点(x, y)から水平距離radius未満に箱があればTrue。仮想ロボットの接触判定に使う。"""
    dx = np.maximum(np.maximum(boxes[:, 0] - x, x - boxes[:, 2]), 0.0)
    dy = np.maximum(np.maximum(boxes[:, 1] - y, y - boxes[:, 3]), 0.0)
    return bool((np.hypot(dx, dy) < radius).any())

