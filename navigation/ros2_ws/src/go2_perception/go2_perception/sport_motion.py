"""授業コードと同じposition/yawを使う、通知専用の運動推定。odom/TFは生成しない。"""

import json
from math import atan2, cos, isfinite, sin


class PoseVelocity:
    def __init__(self, interval=0.1, timeout=0.5):
        self.interval, self.timeout = interval, timeout
        self.previous = self.velocity = None
        self.updated = float("-inf")

    def update(self, x, y, yaw, now):
        if not all(isfinite(v) for v in (x, y, yaw, now)):
            self.previous = self.velocity = None
            return None
        current = (x, y, yaw, now)
        if self.previous is None:
            self.previous = current
            return None
        px, py, heading, then = self.previous
        dt = now - then
        if dt <= 0 or dt > self.timeout:
            self.previous, self.velocity = current, None
            return None
        if dt < self.interval:
            return self.velocity
        dx, dy = (x - px) / dt, (y - py) / dt
        # positionは固定座標、yawは同じ座標の方位という前提。基準は授業デモと同じ。
        self.velocity = (cos(yaw) * dx + sin(yaw) * dy,
                         -sin(yaw) * dx + cos(yaw) * dy,
                         atan2(sin(yaw - heading), cos(yaw - heading)) / dt)
        self.previous, self.updated = current, now
        return self.velocity


def request_velocity(api_id, parameter):
    """授業のMove/StopMoveだけを解釈する。姿勢指令を移動速度と誤認しない。"""
    if api_id == 1003:
        return (0.0, 0.0, 0.0)
    if api_id != 1008:
        return None
    try:
        data = json.loads(parameter)
        value = tuple(float(data[key]) for key in ("x", "y", "z"))
        return value if all(isfinite(v) for v in value) else None
    except (ValueError, TypeError, KeyError):
        return None
