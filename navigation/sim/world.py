"""教室・L1 LiDAR・Go2の動きの簡易モデル（オフライン確認用。実機には何も送らない）。

L1は1回の点群（約1/15秒・約1500点）で縦の線を二十数本しか走査しない。1回の点群を「全周のスキャン」とみなすと
障害物が見えたり消えたりする。この性質を再現することがこのモデルの目的。
"""
import math

import numpy as np

# go2_field.yaml のLiDAR取付（lidar→base_link）
LIDAR_XYZ = np.array([0.28216003809404777, 0.0, 0.0])
_q = np.array([-0.8713116376770845, 0.4730810141067688, -0.11461848686770093, 0.062233323937798915])


def quat_matrix(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


LIDAR_R = quat_matrix(_q)
BASE_HEIGHT = 0.365     # 床からbase_linkまで[m]（2026-11-18の実測）
ODOM_Z = 0.315          # 実機のオドメトリのz


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rpy_quat(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(yaw / 2), math.sin(yaw / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class World:
    """縦の円柱（脚・人の足）と、軸に平行な箱（天板・かばん・壁）の集まり。長さはm、原点は地図と同じ。"""

    def __init__(self):
        self.cyl, self.box, self.movers, self.visitors = [], [], [], []

    def cylinder(self, x, y, r, z0, z1):
        self.cyl.append((x, y, r, z0, z1))

    def block(self, x0, y0, z0, x1, y1, z1):
        self.box.append((min(x0, x1), min(y0, y1), z0, max(x0, x1), max(y0, y1), z1))

    def walls(self, w, h, margin=0.0, t=0.1):
        a, b = -margin, margin
        self.block(a - t, a - t, 0, a, h + b + t, 2.5)
        self.block(w + b, a - t, 0, w + b + t, h + b + t, 2.5)
        self.block(a - t, a - t, 0, w + b + t, a, 2.5)
        self.block(a - t, h + b, 0, w + b + t, h + b + t, 2.5)

    def table(self, x0, y0, x1, y1, height=.70, leg=.02):
        self.block(x0, y0, height - .03, x1, y1, height)
        n = max(2, int(round((x1 - x0) / 1.8)) + 1)
        for x in np.linspace(x0 + .06, x1 - .06, n):
            for y in (y0 + .06, y1 - .06):
                self.cylinder(x, y, leg, 0, height)

    def chair(self, x, y, size=.42, leg=.013):
        h = size / 2
        for dx in (-h, h):
            for dy in (-h, h):
                self.cylinder(x + dx, y + dy, leg, 0, .43)
        self.block(x - h, y - h, .42, x + h, y + h, .46)

    def seated(self, x, y, direction, rng=None):
        """(x, y)の椅子に座り、direction（±1、y方向）を向く人。"""
        j = (lambda s: 0.) if rng is None else (lambda s: float(rng.normal(0, s)))
        self.chair(x, y)
        for dx in (-.10, .10):
            fx, fy = x + dx + j(.04), y + direction * (.33 + j(.05))
            self.cylinder(fx, fy, .055, 0, .47)
            self.block(fx - .05, fy - .06, 0, fx + .05, fy + direction * .18, .08)
            self.block(x + dx - .07, y, .45, x + dx + .07, fy, .58)
        self.cylinder(x, y - direction * .05, .17, .46, 1.25)

    def standing(self, x, y, t_on=0., t_off=1e9, vx=0., vy=0.):
        """立つ・歩く人。歩く場合は(vx, vy)で動く。"""
        self.movers.append((x, y, vx, vy, t_on, t_off))

    def visitor(self, x, y, t_on, t_off):
        """t_onからt_offまでだけその場に立つ人。"""
        self.visitors.append((x, y, t_on, t_off))

    def primitives(self, t):
        cyl = list(self.cyl)
        for x, y, vx, vy, on, off in self.movers + [(x, y, 0., 0., a, b) for x, y, a, b in self.visitors if a <= t <= b]:
            s = min(max(t - on, 0.), off - on)
            if t > off and (vx or vy):
                s = off - on
            px, py = x + vx * s, y + vy * s
            speed = math.hypot(vx, vy)
            swing = .18 * math.sin(2 * math.pi * .9 * t) if speed > 0 and on <= t <= off else 0.
            ux, uy = (vx / speed, vy / speed) if speed else (1., 0.)
            for side, sg in ((-.10, 1), (.10, -1)):
                cyl.append((px - uy * side + ux * swing * sg, py + ux * side + uy * swing * sg, .065, 0, .85))
            cyl.append((px, py, .19, .85, 1.6))
        return (np.array(cyl, float).reshape(-1, 5), np.array(self.box, float).reshape(-1, 6))


class L1Scanner:
    """Unitree L1の走査（水平約11 Hz・垂直約180 Hz・有効約21600点/秒・360°×90°）。"""

    def __init__(self, rate=15., points_per_second=21600, h_hz=11.03, v_hz=180.7, max_range=12., rng=None):
        self.rate, self.n = rate, int(points_per_second / rate)
        self.h_hz, self.v_hz, self.max_range = h_hz, v_hz, max_range
        self.t = 0.
        self.rng = rng or np.random.default_rng(0)

    def directions(self):
        ts = self.t + np.arange(self.n) / (self.n * self.rate)
        self.t += 1. / self.rate
        az = 2 * math.pi * self.h_hz * ts
        phase = (self.v_hz * ts) % 1.
        el = np.where(phase < .5, phase * 2, 2 - phase * 2) * (math.pi / 2)
        return np.column_stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])

    def scan(self, world, t, x, y, yaw, roll=0., pitch=0., dropout=.12, noise=.015, stray=2, body=True):
        """LiDAR座標の点（N×3）。床・家具・人に当たった点だけ（当たらない光線は点にならない）。"""
        d_l = self.directions()
        base_r = rpy_matrix(roll, pitch, yaw)
        base_t = np.array([x, y, BASE_HEIGHT])
        o = base_r @ LIDAR_XYZ + base_t
        d = d_l @ (base_r @ LIDAR_R).T
        best = np.full(len(d), np.inf)
        down = d[:, 2] < -1e-6
        best[down] = -o[2] / d[down, 2]
        cyl, box = world.primitives(t)
        if len(cyl):
            cyl = cyl[np.hypot(cyl[:, 0] - o[0], cyl[:, 1] - o[1]) < self.max_range]
            fx, fy = cyl[:, 0] - o[0], cyl[:, 1] - o[1]
            a = d[:, 0] ** 2 + d[:, 1] ** 2
            b = d[:, :1] * fx + d[:, 1:2] * fy
            disc = b ** 2 - a[:, None] * (fx ** 2 + fy ** 2 - cyl[:, 2] ** 2)
            with np.errstate(invalid='ignore', divide='ignore'):
                s = (b - np.sqrt(disc)) / a[:, None]
                z = o[2] + s * d[:, 2:3]
                s = np.where((disc >= 0) & (s > .02) & (z >= cyl[:, 3]) & (z <= cyl[:, 4]), s, np.inf)
            if s.shape[1]:
                best = np.minimum(best, s.min(axis=1))
        if len(box):
            with np.errstate(divide='ignore', invalid='ignore'):
                inv = 1. / np.where(np.abs(d) < 1e-9, 1e-9, d)
                lo = (box[None, :, :3] - o) * inv[:, None, :]
                hi = (box[None, :, 3:] - o) * inv[:, None, :]
            near = np.minimum(lo, hi).max(axis=2)
            far = np.maximum(lo, hi).min(axis=2)
            s = np.where((near <= far) & (near > .02), near, np.inf)
            best = np.minimum(best, s.min(axis=1))
        keep = np.isfinite(best) & (best < self.max_range) & (self.rng.random(len(d)) > dropout)
        r = best[keep] + self.rng.normal(0, noise, keep.sum())
        points = d_l[keep] * r[:, None]
        extra = []
        if stray:   # 反射などによる孤立した点
            k = self.rng.poisson(stray)
            v = self.rng.normal(size=(k, 3))
            v /= np.linalg.norm(v, axis=1, keepdims=True) + 1e-9
            v[:, 2] = np.abs(v[:, 2])
            extra.append(v * self.rng.uniform(.3, 4., (k, 1)))
        if body and self.rng.random() < .5:    # 実機の記録：右側面（y=-0.25〜-0.38、z≈-0.2）に繰り返し出る機体・ケーブルの点
            k = self.rng.integers(3, 9)
            p = np.column_stack([self.rng.uniform(-.1, .3, k), self.rng.uniform(-.39, -.24, k), self.rng.normal(-.2, .05, k)])
            extra.append((p - LIDAR_XYZ) @ LIDAR_R)
        return np.vstack([points] + extra) if extra else points


class RollingScanner(L1Scanner):
    """実機と同じく、1回の点群（約66 ms）の間に機体が動く。poses：走査を等分した各区間の(x, y, yaw, roll, pitch)。"""

    def rolling(self, world, t, poses, **options):
        k, n, rate = len(poses), self.n, self.rate
        self.n, self.rate = n // k, rate * k
        try:
            parts = [self.scan(world, t, *pose, stray=options.get('stray', 2) if i == 0 else 0, body=i == 0)
                     for i, pose in enumerate(poses)]
        finally:
            self.n, self.rate = n, rate
        times = np.concatenate([(i + self.rng.random(len(p))) / (k * rate) for i, p in enumerate(parts)])
        return np.vstack(parts), times


class Go2Motion:
    """Moveの指令に対する動き（遅れ・利き・動き出さない低速）。値は2026-12-09と12-16の走行ログから。"""

    def __init__(self, x, y, yaw, rng=None, dead_time=.15, lag=.18, odom_yaw_drift=0., odom_scale=1.):
        self.x, self.y, self.yaw = x, y, yaw
        self.vx = self.vy = self.w = 0.
        self.queue, self.t = [], 0.
        self.command = (0., 0., 0.)
        self.dead_time, self.lag = dead_time, lag
        self.rng = rng or np.random.default_rng(0)
        self.roll = self.pitch = 0.
        self.odom_yaw_drift, self.odom_scale = odom_yaw_drift, odom_scale   # rad/m と距離の倍率
        self.ox, self.oy, self.oyaw = 0., 0., 0.    # オドメトリ（出発点が原点）
        self.turned = self.travelled = 0.

    def move(self, vx, vy, w):
        self.queue.append((self.t + self.dead_time, (vx, vy, w)))

    def step(self, dt):
        self.t += dt
        while self.queue and self.queue[0][0] <= self.t:
            self.command = self.queue.pop(0)[1]
        cx, cy, cw = self.command
        cx = 0. if abs(cx) < .13 else cx * .87       # 約0.13 m/s以下では歩き出さない
        cy = 0. if abs(cy) < .13 else cy * .8
        cw = 0. if abs(cw) < .2 and not cx and not cy else cw * .85
        k = min(1., dt / self.lag)
        ax = (cx - self.vx) * k
        self.vx += ax
        self.vy += (cy - self.vy) * k
        self.w += (cw - self.w) * k
        moving = min(1., (abs(self.vx) + abs(self.vy) + .3 * abs(self.w)) / .3)
        self.pitch = .012 * moving * math.sin(2 * math.pi * 2.2 * self.t) - .05 * ax / max(dt, 1e-3) * .1
        self.roll = .015 * moving * math.sin(2 * math.pi * 1.1 * self.t + 1.)
        dx, dy = self.vx * dt, self.vy * dt
        self.x += dx * math.cos(self.yaw) - dy * math.sin(self.yaw)
        self.y += dx * math.sin(self.yaw) + dy * math.cos(self.yaw)
        self.yaw += self.w * dt
        dist = math.hypot(dx, dy)
        self.oyaw += self.w * dt + self.odom_yaw_drift * dist
        self.ox += self.odom_scale * (dx * math.cos(self.oyaw) - dy * math.sin(self.oyaw))
        self.oy += self.odom_scale * (dx * math.sin(self.oyaw) + dy * math.cos(self.oyaw))
        self.turned += abs(self.w) * dt
        self.travelled += dist


def body_gap(world, t, x, y, yaw, half_length=.35, half_width=.155, height=.42):
    """機体の長方形と、高さheightまでの物との最短距離[m]（重なれば0以下）。実際の形で衝突を判定する。"""
    c, s = math.cos(yaw), math.sin(yaw)
    cyl, box = world.primitives(t)
    best = math.inf
    if len(cyl):
        m = cyl[(cyl[:, 3] < height)]
        dx, dy = m[:, 0] - x, m[:, 1] - y
        bx, by = c * dx + s * dy, -s * dx + c * dy
        ox, oy = np.maximum(np.abs(bx) - half_length, 0), np.maximum(np.abs(by) - half_width, 0)
        g = np.hypot(ox, oy) - m[:, 2]
        best = min(best, float(g.min())) if len(g) else best
    if len(box):
        m = box[(box[:, 2] < height)]
        u = np.linspace(-1, 1, 9)
        outline = np.array([(half_length * a, half_width * b) for a in u for b in (-1, 1)]
                           + [(half_length * a, half_width * b) for a in (-1, 1) for b in u])
        px = x + c * outline[:, 0] - s * outline[:, 1]
        py = y + s * outline[:, 0] + c * outline[:, 1]
        gx = np.maximum(np.maximum(m[:, 0, None] - px, px - m[:, 3, None]), 0)
        gy = np.maximum(np.maximum(m[:, 1, None] - py, py - m[:, 4, None]), 0)
        best = min(best, float(np.hypot(gx, gy).min())) if len(m) else best
    return best


def classroom(kind='aisle', seed=0, people=True, bags=True, crossing=False):
    """教室の配置。aisle=左右の机の間の中央通路、stagger=互い違いの机の間をS字に抜ける。(World, start(x,y,yaw), goal(x,y))"""
    rng = np.random.default_rng(seed)
    w = World()
    w.walls(7.0, 13.5, margin=.25)
    goal_y = 11.25
    if kind in ('aisle', 'narrow', 'blocked', 'goalbusy'):
        # 中央通路の半幅（机の端まで）。narrowは幅0.9〜1.1 m。
        half = rng.uniform(.45, .55) if kind == 'narrow' else rng.uniform(.62, .85)
        cx = 3.5 + rng.uniform(-.2, .2)
        rows = [(3.2, -1), (5.0, 1), (6.9, -1), (8.8, 1)]
        for y, side in rows:
            y += rng.uniform(-.15, .15)
            x0, x1 = (0.3, cx - half) if side < 0 else (cx + half, 6.7)
            w.table(x0, y, x1, y + .6)
            for x in np.arange(x0 + .35, x1 - .2, .62):
                for d, yy in ((1, y - .32), (-1, y + .92)):
                    if rng.random() < .7:
                        px, py = x + rng.normal(0, .05), yy + rng.normal(0, .05)
                        w.seated(px, py, d, rng) if people and rng.random() < .7 else w.chair(px, py)
            if bags and rng.random() < .8:       # 通路にはみ出すかばん
                bx = (x1 if side < 0 else x0) + (-side) * rng.uniform(-.05, .22)
                by = y + rng.uniform(-.2, .8)
                w.block(bx - .13, by - .1, 0, bx + .13, by + .1, rng.uniform(.3, .45))
        start, goal = (cx + rng.uniform(-.2, .2), 1.25, math.pi / 2), (cx + rng.uniform(-.6, .6), goal_y)
        if crossing:
            w.standing(cx - 1.2, 6.2, 9., 13., .7, 0.)
        if kind == 'blocked':                    # 通路いっぱいに2人が立ち、しばらくして立ち去る
            for side in (-1, 1):
                w.visitor(cx + side * .32, 6.1, 0., 40.)
        if kind == 'goalbusy':                   # 目的地に人が立っている
            w.standing(goal[0], goal[1])
    elif kind == 'crowd':                        # 出発点と通り道のまわりに見物人が立つ（通れる隙間は残る）
        start, goal = (1.75, 4.75, 0.), (4.75, 11.25)
        placed = []
        while len(placed) < 16:
            x, y = rng.uniform(.4, 6.6), rng.uniform(3.2, 11.8)
            if math.hypot(x - start[0], y - start[1]) > .85 and math.hypot(x - goal[0], y - goal[1]) > .9 \
                    and all(math.hypot(x - a, y - b) > 1.15 for a, b in placed):
                placed.append((x, y))
                w.standing(x, y)
    elif kind == 'stagger':
        gap = rng.uniform(1.55, 1.8)                 # 机と机の縦の間隔
        y = 2.6
        for side in (1, -1, 1, -1):
            x0, x1 = (0.0, rng.uniform(3.5, 3.9)) if side < 0 else (rng.uniform(3.1, 3.5), 7.0)
            w.table(x0, y, x1, y + .6)
            for x in np.arange(x0 + .4, x1 - .55, .75):
                if rng.random() < .75:
                    px, py = x + rng.normal(0, .05), y - .30 + rng.normal(0, .04)
                    w.seated(px, py, 1, rng) if people and rng.random() < .7 else w.chair(px, py)
            if bags and rng.random() < .5:
                bx = (x1 - .2 if side < 0 else x0 + .2)
                w.block(bx - .13, y + .62, 0, bx + .13, y + .82, .35)
            y += .6 + gap
        start, goal = (2.4, 1.25, math.pi / 2), (4.6, 12.2)
        if crossing:
            w.standing(3.5, 7.5, 14., 18., 0., -.5)
    elif kind == 'open':
        start, goal = (1.75, 4.75, 0.), (4.75, 11.25)
    else:
        raise ValueError(kind)
    return w, start, goal
