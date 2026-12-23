"""Pure command checks, shared by the real bridge and tests."""
import math

# 走行速度（CLIでは変更しない）。前進0.6 m/s。旋回はGO2をリモコンで操作したときの約1.5 rad/sに合わせる。
# Nav2（DWB・velocity_smoother・behavior）の巡航速度・旋回速度に使う。GO2移動変換では上限で切らない。
MAX_LINEAR_MPS = .6
MAX_YAW_RAD_S = 1.5
# GO2はこれより遅い前進指令では歩き出さない（2026-12-09実機：0.12〜0.14 m/sの指令が30秒続いても
# 10 cm未満しか進まず、Nav2が「Failed to make progress」。0.23 m/sでは走行できていた）。推定値。
MIN_WALK_MPS = .2
WALK_FLOOR_FROM_MPS = .05   # これ以上の前進指令だけ持ち上げる（旋回中のごく小さい前進は持ち上げない）
# その場旋回も遅すぎるとGO2が回らない（2026-12-09実機：0.147 rad/sの指令が14秒続いても向きが変わらず）。
# 推定値。実機の「実測 回転」ログで確かめて調整する。
MIN_TURN_RAD_S = .3
TURN_FLOOR_FROM_RAD_S = .05


# 横歩きは、走行エンジン（local_nav.py）が障害物の間から短く抜け出すときだけ使う。
MAX_LATERAL_MPS = .3


def scaled_velocity(velocity, hold, speed_scale):
    """(前後, 左右, 旋回)。人の通過待ち（hold）では止め、人以外の障害物の手前ではspeed_scaleで前後だけ減速する。"""
    if velocity is None or hold:
        return None
    scale = speed_scale if math.isfinite(speed_scale) else 0.
    return (velocity[0] * min(1., max(0., scale)), velocity[1], velocity[2])


def walk_floor(velocity):
    """GO2が反応しない遅い指令を、動き出す最低速度へ持ち上げる。

    前進がWALK_FLOOR_FROM_MPS以上でMIN_WALK_MPS未満ならMIN_WALK_MPSへ。
    その場旋回（前進がWALK_FLOOR_FROM_MPS未満）で旋回がTURN_FLOOR_FROM_RAD_S以上MIN_TURN_RAD_S未満なら、
    同じ向きのMIN_TURN_RAD_Sへ。前進中の小さな向きの修正は変えない。
    """
    if velocity is None:
        return None
    x, y, z = velocity
    if WALK_FLOOR_FROM_MPS <= x < MIN_WALK_MPS:
        x = MIN_WALK_MPS
    if abs(x) < WALK_FLOOR_FROM_MPS and abs(y) < WALK_FLOOR_FROM_MPS and TURN_FLOOR_FROM_RAD_S <= abs(z) < MIN_TURN_RAD_S:
        z = math.copysign(MIN_TURN_RAD_S, z)
    return (x, y, z)


def allowed_velocity(now, command, command_time, state_time, scan_time, active_time, active):
    """新しく有効な指令の(前後, 左右, 旋回)。速度の上限では切らない（速さは指令を出す側の設定で決まる）。"""
    if not active or any(not math.isfinite(v) for v in command):
        return None
    if any(not 0 <= now - stamp <= limit for stamp, limit in ((command_time, .3), (state_time, .5), (scan_time, .5), (active_time, .5))):
        return None
    # Only linear.x, a small linear.y and angular.z are supported by this configuration.
    x, y, z, ax, ay, az = command
    if any(abs(v) > 1e-6 for v in (z, ax, ay)) or abs(y) > MAX_LATERAL_MPS + 1e-6:
        return None
    return (x, y, az)


def route_length(points):
    """経路長[m]。走行の制限時間は設けない（進まない場合はNav2の進捗確認が中止する）。"""
    length = math.fsum(math.dist(a, b) for a, b in zip(points, points[1:]))
    if not math.isfinite(length):
        raise ValueError('経路長が不正です')
    return length


def final_heading(points, min_segment=.1):
    """経路の最後の進行方向[rad]。到着時に向きを変える旋回をさせないため、ゴールの向きに使う。

    終点からmin_segment以上離れた最後の点と終点を結ぶ向き。経路が短すぎればNone。
    """
    if len(points) < 2:
        return None
    end = points[-1]
    for point in reversed(points[:-1]):
        if math.dist(point, end) >= min_segment:
            return math.atan2(end[1] - point[1], end[0] - point[0])
    return None


def nearest_returns(ranges, angle_min, increment, range_min, range_max, front_deg=35.):
    """LaserScanで最も近い点を(距離[m], 向き[度])で返す：(全周, 正面±front_deg)。該当がなければNone（診断ログ用）。

    機体自身・ケーブル・床などの点がNav2のcostmapに入っていないかを、走行ログから確かめるために使う。
    """
    around = front = None
    for index, value in enumerate(ranges):
        if not (math.isfinite(value) and range_min <= value <= range_max):
            continue
        bearing = math.degrees((angle_min + index * increment + math.pi) % (2 * math.pi) - math.pi)
        if around is None or value < around[0]:
            around = (value, bearing)
        if abs(bearing) <= front_deg and (front is None or value < front[0]):
            front = (value, bearing)
    return around, front


def measured_motion(older, newer):
    """2つの(時刻[s], x, y, yaw)から実測の移動速さ[m/s]と旋回速度[rad/s]を求める（診断ログ用）。

    位置の変化量の大きさから求めるので、GO2の速度欄がどの座標系かに左右されない。
    """
    dt = newer[0] - older[0]
    if not dt > 0:
        return None
    speed = math.hypot(newer[1] - older[1], newer[2] - older[2]) / dt
    turn = (newer[3] - older[3] + math.pi) % (2 * math.pi) - math.pi
    return speed, turn / dt
