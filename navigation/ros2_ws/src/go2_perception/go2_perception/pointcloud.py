"""Go2の混合型PointCloud2から、Humbleで使える有限なXYZ配列を取り出す。"""

import numpy as np
from sensor_msgs_py import point_cloud2


def read_xyz(message):
    points = point_cloud2.read_points(message, field_names=["x", "y", "z"], skip_nans=True).reshape(-1)
    xyz = np.column_stack([points[name] for name in ("x", "y", "z")])
    return xyz[np.isfinite(xyz).all(axis=1)]
