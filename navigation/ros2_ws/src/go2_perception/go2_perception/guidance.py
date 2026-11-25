"""Nav2の経路とロボットの姿勢から、直進・左折・右折などの現在の進行指示を決める。"""

from math import atan2, cos, sin

import numpy as np


def yaw_from_quaternion(x, y, z, w):
    """四元数からz軸まわりの向き（rad、反時計回りが正）を取り出す。"""
    return atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def classify_turn(path_xy, x, y, yaw, lookahead, turn_angle, arrive_distance):
    """経路上でlookahead[m]先の点が、ロボットの正面から左右にどれだけずれているかで分類する。

    path_xyは経路の(N, 2)座標で、ロボットの位置(x, y)・向きyawと同じframeとする。
    戻り値はNO_PATH / ARRIVING / STRAIGHT / LEFT / RIGHTのいずれか。
    """
    path = np.asarray(path_xy, dtype=float).reshape(-1, 2)
    if len(path) < 2:
        return "NO_PATH"
    # 経路上でロボットに最も近い点から先だけを見る。通過済みの部分は無視する。
    nearest = int(np.argmin(np.hypot(path[:, 0] - x, path[:, 1] - y)))
    steps = np.hypot(*np.diff(path[nearest:], axis=0).T)
    travelled = np.cumsum(steps)
    remaining = np.hypot(path[nearest, 0] - x, path[nearest, 1] - y)
    remaining += travelled[-1] if len(travelled) else 0.0
    if remaining <= arrive_distance:
        return "ARRIVING"
    if len(steps) == 0:
        target = path[-1]
    else:
        ahead = min(int(np.searchsorted(travelled, lookahead)), len(steps) - 1)
        target = path[nearest + 1 + ahead]
    error = atan2(target[1] - y, target[0] - x) - yaw
    error = atan2(sin(error), cos(error))  # -π〜πに正規化する。
    if error > turn_angle:
        return "LEFT"
    if error < -turn_angle:
        return "RIGHT"
    return "STRAIGHT"
