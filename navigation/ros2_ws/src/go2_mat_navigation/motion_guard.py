"""Pure command checks, shared by the real bridge and tests."""
import math

MAX_LINEAR_MPS = .23
MAX_YAW_RAD_S = .4


def allowed_velocity(now, command, command_time, state_time, scan_time, active_time, active,
                     max_linear=MAX_LINEAR_MPS, max_yaw=MAX_YAW_RAD_S):
    if not active or any(not math.isfinite(v) for v in command):
        return None
    if any(not 0 <= now - stamp <= limit for stamp, limit in ((command_time, .3), (state_time, .5), (scan_time, .5), (active_time, .5))):
        return None
    # Only linear.x and angular.z are supported by this configuration.
    x, y, z, ax, ay, az = command
    if any(abs(v) > 1e-6 for v in (y, z, ax, ay)):
        return None
    return (max(-max_linear, min(max_linear, x)), max(-max_yaw, min(max_yaw, az)))


def route_budget(points, ceiling):
    """経路長と、低速走行・旋回・再計画の余裕を含む移動時間の上限。"""
    length = math.fsum(math.dist(a, b) for a, b in zip(points, points[1:]))
    if not math.isfinite(length) or not math.isfinite(ceiling) or ceiling <= 0:
        raise ValueError('経路長または走行制限時間が不正です')
    return length, min(ceiling, max(45., 40. + length / (MAX_LINEAR_MPS / 3)))
