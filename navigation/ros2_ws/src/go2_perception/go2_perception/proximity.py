"""物体名に依存せず、点群の前方・左右の近接状況を通知用に要約する。"""

import numpy as np


def summarize_proximity(points, near_distance=2.0, front_angle_deg=35.0, min_points=3):
    angles = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    distances = np.hypot(points[:, 0], points[:, 1])
    sectors = {"front": np.abs(angles) <= front_angle_deg,
               "left": (angles > front_angle_deg) & (angles <= 90),
               "right": (angles < -front_angle_deg) & (angles >= -90)}
    result = {}
    for name, mask in sectors.items():
        values = distances[mask]
        # 1点だけの反射を最近距離としない。値なしは「安全」ではなく観測不足。
        distance = float(np.partition(values, min_points - 1)[min_points - 1]) if len(values) >= min_points else None
        result[name] = {"point_count": len(values), "distance_m": distance,
                        "near": distance <= near_distance if distance is not None else None}
    return result
