"""Pure command checks, shared by the real bridge and tests."""
import math

MAX_LINEAR_MPS = .23        # 既定の前進上限（実機で確認済みの値）
MAX_YAW_RAD_S = .4
MIN_SPEED_MPS, SPEED_CEILING_MPS = .05, 1.2   # --max-speedで指定できる範囲
# GO2はこれより遅い前進指令では歩き出さない（2026-12-09実機：0.12〜0.14 m/sの指令が30秒続いても
# 10 cm未満しか進まず、Nav2が「Failed to make progress」。0.23 m/sでは走行できていた）。推定値。
MIN_WALK_MPS = .2
WALK_FLOOR_FROM_MPS = .05   # これ以上の前進指令だけ持ち上げる（旋回中のごく小さい前進は持ち上げない）


def checked_speed(value):
    """--max-speedの値を検査して返す。範囲外・非数は走行させない。"""
    value = float(value)
    if not math.isfinite(value) or not MIN_SPEED_MPS <= value <= SPEED_CEILING_MPS:
        raise ValueError(f'前進速度は{MIN_SPEED_MPS}〜{SPEED_CEILING_MPS} m/sで指定してください: {value}')
    return value


def scaled_velocity(velocity, hold, speed_scale):
    """人の通過待ち（hold）では止め、人以外の障害物の手前ではspeed_scaleで前進だけ減速する。"""
    if velocity is None or hold:
        return None
    scale = speed_scale if math.isfinite(speed_scale) else 0.
    return (velocity[0] * min(1., max(0., scale)), velocity[1])


def walk_floor(velocity, max_linear):
    """前進指令がGO2の歩き出す速度より遅ければMIN_WALK_MPS（ただしmax_linear以下）へ持ち上げる。"""
    if velocity is None:
        return None
    x, z = velocity
    floor = min(MIN_WALK_MPS, max_linear)
    if WALK_FLOOR_FROM_MPS <= x < floor:
        x = floor
    return (x, z)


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


def route_budget(points, ceiling, max_linear=MAX_LINEAR_MPS):
    """経路長と、低速走行・旋回・再計画の余裕を含む移動時間の上限。"""
    length = math.fsum(math.dist(a, b) for a, b in zip(points, points[1:]))
    if not math.isfinite(length) or not math.isfinite(ceiling) or ceiling <= 0:
        raise ValueError('経路長または走行制限時間が不正です')
    return length, min(ceiling, max(45., 40. + length / (max_linear / 3)))
