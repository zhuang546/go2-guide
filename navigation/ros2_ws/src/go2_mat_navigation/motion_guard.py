"""Pure command checks, shared by the real bridge and tests."""
import math


def allowed_velocity(now, command, command_time, state_time, scan_time, active_time, active, max_linear=.2, max_yaw=.4):
    if not active or any(not math.isfinite(v) for v in command):
        return None
    if any(not 0 <= now - stamp <= limit for stamp, limit in ((command_time, .3), (state_time, .5), (scan_time, .5), (active_time, .5))):
        return None
    # Only linear.x and angular.z are supported by this configuration.
    x, y, z, ax, ay, az = command
    if any(abs(v) > 1e-6 for v in (y, z, ax, ay)):
        return None
    return (max(-max_linear, min(max_linear, x)), max(-max_yaw, min(max_yaw, az)))
