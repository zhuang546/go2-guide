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


def project_points(points, k, rotation, translation=(0.0, 0.0, 0.0)):
    """ロボット座標系の点を画像へ投影する。(N, 2)の画素座標を返し、カメラの後ろの点はNaN。

    rotation/translationはoptical frame→base_frameの外部パラメーター。kは行優先の9要素。
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    camera = (points - np.asarray(translation)) @ np.asarray(rotation)
    front = camera[:, 2] > 0.0
    uv = np.full((len(camera), 2), np.nan)
    uv[front, 0] = k[0] * camera[front, 0] / camera[front, 2] + k[2]
    uv[front, 1] = k[4] * camera[front, 1] / camera[front, 2] + k[5]
    return uv


def nearest_cluster(distances, gap, min_points):
    """距離を昇順に並べ、gapより離れたところで群に分け、min_points以上ある最も近い群の添字を返す。

    枠の中には人の後ろの壁なども写るので、最近点（雑音に弱い）や平均（背景に引っ張られる）ではなく、
    手前の群だけを使う。該当する群がなければ空の配列。
    """
    distances = np.asarray(distances, dtype=float)
    order = np.argsort(distances)
    if len(order) == 0:
        return order
    breaks = np.flatnonzero(np.diff(distances[order]) > gap) + 1
    for group in np.split(order, breaks):
        if len(group) >= min_points:
            return group
    return order[:0]


def measure_box(box, k, rotation, points, translation=(0.0, 0.0, 0.0),
                shrink=(1.0, 1.0), min_points=1, gap=0.3, mask=None):
    """枠内に投影された点から物体の水平距離・方位・使った点の数を返す。求まらなければ(None, None, 0)。

    boxは(x1, y1, x2, y2)画素、pointsはcrop_obstacles済みのロボット座標系の点。
    shrinkは枠の中央だけを使う割合（横, 縦）。人の枠の端は背景が多いため。
    mask（画像と同じ大きさのbool配列。YOLOのセグメンテーション）があれば、枠の代わりに
    マスク上に投影された点だけを使う（枠内でも物体ではない背景・手前の別物体の点を除く）。
    枠内の点を距離で群に分け（nearest_cluster）、min_points以上ある最も近い群の距離・方位の中央値を使う。
    """
    if points is None or len(points) == 0 or k[0] <= 0.0 or k[4] <= 0.0:
        return None, None, 0
    x1, y1, x2, y2 = box
    cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    half_w, half_h = (x2 - x1) * shrink[0] / 2.0, (y2 - y1) * shrink[1] / 2.0
    uv = project_points(points, k, rotation, translation)
    if mask is not None:
        height, width = mask.shape
        with np.errstate(invalid="ignore"):   # カメラの後ろの点はNaN（範囲外として除く）
            valid = (uv[:, 0] >= 0) & (uv[:, 0] < width) & (uv[:, 1] >= 0) & (uv[:, 1] < height)
        inside = np.zeros(len(uv), dtype=bool)
        inside[valid] = mask[uv[valid, 1].astype(int), uv[valid, 0].astype(int)]
    else:
        with np.errstate(invalid="ignore"):
            inside = ((np.abs(uv[:, 0] - cx) <= half_w) & (np.abs(uv[:, 1] - cy) <= half_h))
    if not inside.any():
        return None, None, 0
    candidates = np.asarray(points, dtype=float)[inside]
    distances = np.hypot(candidates[:, 0], candidates[:, 1])
    group = nearest_cluster(distances, gap, min_points)
    if len(group) == 0:
        return None, None, 0
    bearings = np.arctan2(candidates[group, 1], candidates[group, 0])
    return float(np.median(distances[group])), float(np.median(bearings)), int(len(group))


def locate_box(box, k, rotation, points, translation=(0.0, 0.0, 0.0), **options):
    """measure_boxの(距離, 方位)だけを返す。"""
    distance, bearing, _ = measure_box(box, k, rotation, points, translation, **options)
    return distance, bearing
