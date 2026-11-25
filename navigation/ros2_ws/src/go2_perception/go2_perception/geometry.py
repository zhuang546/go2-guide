"""LiDAR点群とカメラ画素を同じロボット座標系で扱うための純粋な幾何計算。

ROSに依存しないため、Macでも単体テストできる。
座標系はREP 103に従い、ロボット座標系はx前方・y左・z上、
カメラのoptical frameはx右・y下・z前方とする。距離はm、角度はrad。
"""

from math import atan2

import numpy as np


def quaternion_matrix(x, y, z, w):
    """四元数(x, y, z, w)を3x3回転行列に変換する。長さ0・非有限は不正として拒否する。"""
    q = np.array([x, y, z, w], dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm == 0.0:
        raise ValueError("四元数の長さが0または非有限です。")
    x, y, z, w = q / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_points(points, rotation, translation):
    """(N, 3)の点をp' = R p + tで別の座標系へ移す。"""
    points = np.asarray(points, dtype=float)
    return points @ np.asarray(rotation).T + np.asarray(translation)


def crop_obstacles(points, min_z, max_z, max_range, self_box):
    """ロボット座標系の点から床・高すぎる点・遠方・自分の体を除き、障害物候補を残す。

    self_boxは(x_min, x_max, y_min, y_max)。その柱状領域の点は高さに関係なく
    自分の脚や胴体とみなして捨てる。床は平らでz < min_zにあると仮定する。
    """
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    x_min, x_max, y_min, y_max = self_box
    keep = (z >= min_z) & (z <= max_z) & (np.hypot(x, y) <= max_range)
    keep &= ~((x >= x_min) & (x <= x_max) & (y >= y_min) & (y <= y_max))
    return points[keep]


def pixel_bearing(u, v, k, rotation):
    """画素(u, v)を通る視線の水平方位を返す。正は左、負は右。

    kはCameraInfo.k（3x3内部行列を行優先に並べた9要素）。
    rotationはoptical frameからロボット座標系への回転。
    カメラとロボット中心の位置ずれ（視差）は数cm程度として無視する。
    """
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    ray = np.asarray(rotation) @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    return atan2(ray[1], ray[0])


def locate_box(box, k, rotation, points, translation=(0.0, 0.0, 0.0)):
    """点群を歪み補正済み画像へ投影し、枠内の最近点の水平距離・方位を返す。

    boxは(x1, y1, x2, y2)画素、pointsはcrop_obstacles済みのロボット座標系の点。
    点がない、または内部パラメータが未校正（fx/fy <= 0）なら(None, None)。
    rotation/translationはoptical frame→base_frameの外部パラメーター。
    前後関係が重なる物体の分離・追跡は行わない。
    """
    if points is None or len(points) == 0 or k[0] <= 0.0 or k[4] <= 0.0:
        return None, None
    x1, y1, x2, y2 = box
    camera = (np.asarray(points) - np.asarray(translation)) @ np.asarray(rotation)
    front = camera[:, 2] > 0.0
    uv = np.full((len(camera), 2), np.nan)
    uv[front, 0] = k[0] * camera[front, 0] / camera[front, 2] + k[2]
    uv[front, 1] = k[4] * camera[front, 1] / camera[front, 2] + k[5]
    inside = (front & (uv[:, 0] >= x1) & (uv[:, 0] <= x2)
              & (uv[:, 1] >= y1) & (uv[:, 1] <= y2))
    if not inside.any():
        return None, None
    candidates = np.asarray(points)[inside]
    distances = np.hypot(candidates[:, 0], candidates[:, 1])
    nearest = candidates[int(np.argmin(distances))]
    return float(distances.min()), atan2(nearest[1], nearest[0])
