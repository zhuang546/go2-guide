"""障害物の記憶・経路計算・追従の本体（ROS非依存）。go2_local_nav.pyとnavigation/sim/が使う。

なぜNav2のcostmapとDWBの代わりに使うか（2026-12-09・12-16の実機ログと、L1の走査を再現した確認から）：
- Go2のL1 LiDARは、1回の点群（約1/15秒・約1500点）で縦の線を二十数本しか走査しない。1回の点群を全周のスキャンと
  みなすと720方向のうち約50方向にしか点がなく、残りが「何も無い」と扱われてcostmapの障害物を消していた。
  静止していても左右の距離が毎回変わり、経路が左右に入れ替わって、その場で向きを変え続けた。
- ここでは点を数秒分ためる。障害物を消すのは、実際に点が返った光線がその場所・その高さを通り抜けたときだけ。
- 経路は必ず求まる（塞がった所は高いコストで通す）。塞がった所の手前で止まり、空けば進む。
- 同じくらいの経路が複数あるときは今の経路を続ける（左右の入れ替わりを防ぐ）。

座標は地図（x右・y上、原点は左下）。高さは床から。長さm・角度rad・速度m/s, rad/s。
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra


@dataclass(frozen=True)
class NavConfig:
    # --- 障害物の記憶 ---
    min_height: float = .10        # 床からこれより低い点は障害物にしない[m]
    height_slope: float = .015     # 遠いほど下限を上げる（姿勢の誤差で床が浮くため）[m/m]
    max_height: float = .90        # これより高い点は無視（天板0.70 mは障害物にして机の下を通らない）
    mark_range: float = 4.5        # これより遠い点は障害物にしない
    clear_range: float = 5.0       # この距離までの光線で障害物を消す
    lidar_rise: float = .27        # LiDARに見える高さの上限の傾き（前方へ1 m進むごとに0.27 m。取付角の約15度）
    leave_s: float = 2.0           # 見える高さから消えて、この秒数だけ点が返らなければ、立ち去ったとみなす
    # 機体・ケーブルとみなす範囲。実機では右側面の y=-0.25〜-0.38 に常に点がある（2026-12-09の記録。LANケーブルの疑い）。
    # 障害物はもっと離れた所で先に記憶しているので、真横のこの範囲で新しく見つけなくても避けられる。
    body_back: float = -.60
    body_front: float = .42
    body_left: float = .28
    body_right: float = -.44
    hit: float = 1.0
    miss: float = .4
    evidence_max: float = 2.5
    protect_s: float = .4          # 直近この秒数に点が返った場所は消さない（細い脚の横を光線が抜けるため）
    occupied: float = 1.9          # 縦の列の証拠の合計がこれ以上なら障害物（孤立した1点では足りない）
    half_life_s: float = 12.0      # 見えなくなった障害物を忘れる速さ
    # --- 経路 ---
    hard_clearance: float = .24    # 中心から障害物までこれ未満は「塞がり」扱い（機体の半幅0.155＋揺れ）
    soft_clearance: float = .60    # これより近い所は避ける
    soft_cost: float = 8.0
    unseen_cost: float = .6        # まだ見ていない所の割増し（見えている通路を優先し、机や椅子の奥へ入り込まない）
    keep_path_factor: float = .75  # 今の経路の近くはコストをこの倍率に下げる（経路の入れ替わり防止）
    keep_path_spinning: float = .3 # 進まずに回り続けているときの倍率（今の経路に固定して、行ったり来たりを断ち切る）
    switch_distance: float = .5    # 今の経路からこれ以上それる新しい経路は「別の道」とみなす
    switch_time: float = 1.2       # 別の道の方が良い状態がこの秒数続いたら乗り換える
    patience: float = 4.0          # 今の経路が塞がれたとき、別の道へ回る前にこの秒数は空くのを待つ（人の通過待ち）。
                                   # 回り道のコストが1 m分増えるごとに、この秒数だけ長く待つ。乗り換えるたびに1.5倍にする
    patience_max: float = 25.0
    settled_s: float = 8.0         # この秒数より前からある障害物が道を塞いでいるなら、遠回りでも長くは待たない
    goal_search: float = 1.2       # 目的地が塞がっているとき、代わりの到着点を探す半径
    near_enough: float = .85       # 目的地が人や物で塞がっているとき、この距離まで来れば到着とする
    # --- 追従 ---
    max_speed: float = .45
    min_speed: float = .22         # Go2はこれより遅いと歩き出さない
    max_turn: float = .9
    min_turn: float = .4
    lookahead: float = .55
    rotate_start: float = math.radians(50)   # これより向きがずれたら、その場で向きを変えてから進む
    rotate_stop: float = math.radians(14)
    half_length: float = .36       # 機体の長方形（中心から前後・左右）
    half_width: float = .17
    side_margin: float = .05
    front_margin: float = .20      # 前の物の手前で止まる余裕。点がまばらで、物のいちばん手前は近づくまで見えないことがある
    turn_margin: float = .03
    goal_tolerance: float = .18
    wait_before_escape: float = 4.5   # 前へ進めない状態がこの秒数続いたら、横・後ろへ少し動いて抜け出す
    turn_wait: float = 1.0            # 向きを変えられないときは、この秒数で抜け出す
    escape_speed: float = .25
    push_timeout: float = 5.0         # 進め・回れの指令でもこの秒数動かなければ、見えない物に引っかかったとみなす
    bump_s: float = 30.0              # 引っかかった場所を避ける秒数
    stuck_timeout: float = 180.0       # 目的地へ近づけないままこの秒数が過ぎたら失敗とする


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class FloorEstimator:
    """床の平面を求めて、点の「床からの高さ」を出す。歩行中の機体の傾き・高さの変化で床が障害物に見えるのを防ぐ。"""

    def __init__(self, nominal=-.365):
        self.nominal = nominal
        self.plane = np.array([0., 0., nominal])   # z = a x + b y + c（水平に直した機体座標）

    def heights(self, points):
        """水平に直した機体座標の点（N×3）→床からの高さ（N）。床の点が足りなければ直前の平面を使う。"""
        plane = self.plane
        r = np.hypot(points[:, 0], points[:, 1])
        near = r < 3.5
        for band in (.10, .06):
            residual = points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])
            pick = near & (np.abs(residual) < band)
            if pick.sum() < 60:
                break
            p = points[pick]
            a = np.column_stack([p[:, :2], np.ones(len(p))])
            if min(np.ptp(p[:, 0]), np.ptp(p[:, 1])) < .8:
                break
            solution = np.linalg.lstsq(a, p[:, 2], rcond=None)[0]
            if np.abs(solution[:2]).max() > .09 or abs(solution[2] - self.nominal) > .10:
                break
            plane = solution
        self.plane = .6 * self.plane + .4 * plane
        return points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])


class ObstacleGrid:
    """縦に層を持つ格子に、点が当たった証拠と光線が通り抜けた証拠をためる。"""

    LAYER = .10

    def __init__(self, width, height, resolution, origin=(0., 0.), config=NavConfig()):
        self.width, self.height, self.res, self.origin, self.cfg = width, height, resolution, origin, config
        self.layers = int(math.ceil(config.max_height / self.LAYER))
        self.size = width * height
        self.evidence = np.zeros(self.layers * self.size, np.float32)
        self.hit_time = np.full(self.size, -np.inf, np.float32)
        self.stood = np.zeros(self.size, bool)      # 低い所（0.4 m未満）にも障害物があった列（天板だけの所と区別する）
        self.last_decay = None
        self._flag = np.zeros(self.layers * self.size, bool)
        self._x = np.tile(origin[0] + (np.arange(width, dtype=np.float32) + .5) * resolution, height)      # 升の中心
        self._y = np.repeat(origin[1] + (np.arange(height, dtype=np.float32) + .5) * resolution, width)
        self._steps = np.arange(.25, config.clear_range, resolution * 1.1, dtype=np.float32)
        self.frames = 0

    def index(self, x, y):
        return (np.floor((x - self.origin[0]) / self.res).astype(np.int32),
                np.floor((y - self.origin[1]) / self.res).astype(np.int32))

    def _beside(self, body, x, y):
        """機体・ケーブルとみなす範囲（すぐ横と後ろ）にあるか。"""
        cfg, c, s = self.cfg, math.cos(body[2]), math.sin(body[2])
        dx, dy = x - body[0], y - body[1]
        bx, by = c * dx + s * dy, -s * dx + c * dy
        return (bx > cfg.body_back) & (bx < cfg.body_front) & (by > cfg.body_right) & (by < cfg.body_left)

    def integrate(self, sensor, points, body, now):
        """sensor：LiDARの(x, y, 床からの高さ)。points：点(N×3、地図のx, y・床からの高さ)。body：機体の(x, y, yaw)。"""
        cfg = self.cfg
        self._decay(now, sensor, body[2])
        points = np.asarray(points, np.float32)
        if not len(points):
            return
        self.frames += 1
        own = self._beside(body, points[:, 0], points[:, 1])
        delta = points - np.asarray(sensor, np.float32)
        length = np.linalg.norm(delta, axis=1)
        flat = np.hypot(points[:, 0] - body[0], points[:, 1] - body[1])
        h = points[:, 2]
        ix, iy = self.index(points[:, 0], points[:, 1])
        inside = (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)
        mark = (inside & (flat < cfg.mark_range) & (h < cfg.max_height)
                & (h > cfg.min_height + cfg.height_slope * np.maximum(flat - 1., 0.)))
        # 機体のすぐ横の点は自分のケーブルかもしれないので、前から障害物と分かっている升でだけ使う（見えている間は忘れない）。
        near = np.flatnonzero(mark & own)
        known = np.maximum(self.evidence.reshape(self.layers, self.size)[:, iy[near] * self.width + ix[near]], 0.).sum(axis=0) >= cfg.occupied
        mark[near[~known]] = False
        column = iy[mark] * self.width + ix[mark]
        hits = np.unique((h[mark] / self.LAYER).astype(np.int32) * self.size + column)

        # 光線が通り抜けた升（高さも区別する）。機体自身の点は使わない。
        rays = ~own & (length > .4)
        d = delta[rays] / length[rays, None]
        reach = self._steps[None, :] < (length[rays, None] - .15)
        z = sensor[2] + d[:, 2:3] * self._steps
        reach &= (z > 0.) & (z < cfg.max_height)
        rows, cols = np.nonzero(reach)
        t = self._steps[cols]
        px, py = sensor[0] + d[rows, 0] * t, sensor[1] + d[rows, 1] * t
        jx, jy = self.index(px, py)
        ok = (jx >= 0) & (jx < self.width) & (jy >= 0) & (jy < self.height)
        passed_column = jy[ok] * self.width + jx[ok]
        fresh = now - self.hit_time[passed_column] < cfg.protect_s
        passed = ((z[rows, cols][ok] / self.LAYER).astype(np.int32) * self.size + passed_column)[~fresh]
        self._flag[passed] = True
        self._flag[hits] = False
        self.evidence[passed] -= cfg.miss * self._flag[passed]      # 同じ升は1回の点群で1度だけ減らす（重複は同じ値の代入になる）
        self._flag[passed] = False
        np.maximum(self.evidence, -.5, out=self.evidence)
        self.evidence[hits] = np.minimum(self.evidence[hits] + cfg.hit, cfg.evidence_max)
        self.hit_time[column] = now
        self.stood[column[h[mark] < .4]] = True

    def _decay(self, now, sensor, yaw):
        if self.last_decay is None or now < self.last_decay:
            self.last_decay = now
        elif now - self.last_decay >= 1.:
            self.evidence *= .5 ** ((now - self.last_decay) / self.cfg.half_life_s)
            self.last_decay = now
            self._forget_departed(now, sensor, yaw)

    def _forget_departed(self, now, sensor, yaw):
        """目の前の人が立ち去っても、LiDARの視野より高い上半身は光線で消せない。見える高さから消えたら、上も消す。

        天板だけの所は、低い所に障害物があったことがないので消えない（机の下は通らない）。"""
        ahead = math.cos(yaw) * (self._x - sensor[0]) + math.sin(yaw) * (self._y - sensor[1])
        top = np.arange(1, self.layers + 1)[:, None] * self.LAYER
        evidence = self.evidence.reshape(self.layers, self.size)
        limit = sensor[2] + self.cfg.lidar_rise * ahead
        low = np.where(top <= limit, evidence, 0.).max(axis=0)
        recent = cv2.dilate((now - self.hit_time < self.cfg.leave_s).reshape(self.height, self.width).astype(np.uint8), np.ones((3, 3), np.uint8))
        gone = self.stood & (low <= 0.) & (limit >= .3) & (recent.ravel() == 0)
        evidence[:, gone] = np.minimum(evidence[:, gone], 0.)
        self.stood[gone] = False

    def occupied(self):
        """障害物の升（高さ×幅のbool、行0が地図の下端）。"""
        columns = np.maximum(self.evidence, 0.).reshape(self.layers, self.size).sum(axis=0)
        return (columns >= self.cfg.occupied).reshape(self.height, self.width)

    def seen(self):
        """点が当たったか光線が通り抜けたことのある升。"""
        return (self.evidence != 0.).reshape(self.layers, self.size).any(axis=0).reshape(self.height, self.width)

    def clear(self):
        self.evidence[:] = 0.


class Planner:
    """目的地から全体への最小コストを求め、どこからでも経路を取り出せるようにする。"""

    def __init__(self, width, height, resolution, origin=(0., 0.), config=NavConfig()):
        self.width, self.height, self.res, self.origin, self.cfg = width, height, resolution, origin, config
        ids = np.arange(width * height).reshape(height, width)
        pairs = [(ids[:, :-1], ids[:, 1:], 1.), (ids[:-1], ids[1:], 1.),
                 (ids[:-1, :-1], ids[1:, 1:], math.sqrt(2)), (ids[:-1, 1:], ids[1:, :-1], math.sqrt(2))]
        a = np.concatenate([p[0].ravel() for p in pairs])
        b = np.concatenate([p[1].ravel() for p in pairs])
        length = np.concatenate([np.full(p[0].size, p[2] * resolution) for p in pairs])
        # 疎行列の形は毎回同じなので、値だけ入れ替えて使う。
        order = np.arange(1, 2 * len(a) + 1)
        template = csr_matrix((order, (np.concatenate([a, b]), np.concatenate([b, a]))), shape=(ids.size, ids.size))
        pick = (template.data - 1) % len(a)
        self._a, self._b, self._length = a[pick], b[pick], length[pick]
        self._indices, self._indptr = template.indices, template.indptr
        self.clearance = np.full((height, width), 9., np.float32)
        self.cost = self.to_goal = self.previous = None
        self.goal = self.goal_cell = None
        self.path_mask = None

    def cell(self, x, y):
        ix = min(self.width - 1, max(0, int(math.floor((x - self.origin[0]) / self.res))))
        iy = min(self.height - 1, max(0, int(math.floor((y - self.origin[1]) / self.res))))
        return ix, iy

    def world(self, ix, iy):
        return self.origin[0] + (ix + .5) * self.res, self.origin[1] + (iy + .5) * self.res

    def distances(self, blocked):
        """各升から最も近い障害物の升までの距離[m]。"""
        free = np.where(blocked, 0, 255).astype(np.uint8)
        return np.minimum(cv2.distanceTransform(free, cv2.DIST_L2, 5), 9. / self.res) * self.res

    def update(self, blocked, goal, keep=None, keep_factor=None, unseen=None):
        """blocked（bool格子）とgoal(x, y)から計画し直す。keep：続けたい今の経路（点の並び）。unseen：まだ見ていない升。"""
        cfg = self.cfg
        d = self.clearance = self.distances(blocked)
        soft = np.clip((cfg.soft_clearance - d) / (cfg.soft_clearance - cfg.hard_clearance), 0., 1.)
        cost = 1. + cfg.soft_cost * soft ** 2
        if unseen is not None:
            cost += cfg.unseen_cost * unseen
        if keep is not None and len(keep) > 1:
            mask = np.zeros(d.shape, np.uint8)
            points = np.round((np.asarray(keep) - np.asarray(self.origin)) / self.res - .5).astype(np.int32)
            cv2.polylines(mask, [points.reshape(-1, 1, 2)], False, 1, thickness=max(1, int(round(.35 / self.res))))
            cost = np.where(mask > 0, cost * (keep_factor or cfg.keep_path_factor), cost)
        # 塞がった所も有限のコストで残す：道がなくても「一番ましな塞がり」の手前まで進んで待てる。
        inside = d < cfg.hard_clearance
        cost = np.where(inside, 60. + 200. * (cfg.hard_clearance - d) / cfg.hard_clearance, cost)
        self.cost = cost.astype(np.float64)
        gx, gy = self._reachable_goal(goal, d, self.goal_cell if self.goal == goal else None)
        self.goal, self.goal_cell = goal, (gx, gy)
        flat = self.cost.ravel()
        weights = self._length * .5 * (flat[self._a] + flat[self._b])
        graph = csr_matrix((weights, self._indices, self._indptr), shape=(flat.size, flat.size))
        self.to_goal, self.previous = dijkstra(graph, directed=True, indices=gy * self.width + gx,
                                               return_predecessors=True)

    def _reachable_goal(self, goal, d, before):
        """目的地の升。塞がっていれば近くの空いた升。一度選んだ代わりの升は、使える間は変えない（行き先が揺れて回り続けるのを防ぐ）。"""
        gx, gy = self.cell(*goal)
        need = self.cfg.hard_clearance + .06
        substituted = before is not None and before != (gx, gy)
        if d[gy, gx] >= need + (.10 if substituted else 0.) or (before == (gx, gy) and d[gy, gx] >= need - .06):
            return gx, gy
        if substituted and d[before[1], before[0]] >= need - .06:
            return before
        n = int(self.cfg.goal_search / self.res)
        y0, y1, x0, x1 = max(0, gy - n), min(self.height, gy + n + 1), max(0, gx - n), min(self.width, gx + n + 1)
        ys, xs = np.mgrid[y0:y1, x0:x1]
        far = np.hypot(xs - gx, ys - gy) * self.res
        score = np.where((d[y0:y1, x0:x1] >= need) & (far <= self.cfg.goal_search), far, np.inf)
        if not np.isfinite(score).any():
            return gx, gy
        k = np.unravel_index(np.argmin(score), score.shape)
        return x0 + int(k[1]), y0 + int(k[0])

    def effective_goal(self):
        return self.world(*self.goal_cell)

    def goal_blocked(self):
        return self.goal_cell != self.cell(*self.goal)

    def cost_to_go(self, x, y):
        ix, iy = self.cell(x, y)
        return float(self.to_goal[iy * self.width + ix])

    def path_from(self, x, y):
        """現在地から目的地までの滑らかにした経路（N×2）。"""
        ix, iy = self.cell(x, y)
        node, goal = iy * self.width + ix, self.goal_cell[1] * self.width + self.goal_cell[0]
        nodes = [node]
        while node != goal:
            node = int(self.previous[node])
            if node < 0:
                break
            nodes.append(node)
        nodes = np.asarray(nodes)
        raw = np.column_stack([self.origin[0] + (nodes % self.width + .5) * self.res,
                               self.origin[1] + (nodes // self.width + .5) * self.res])
        raw[0] = (x, y)
        if len(raw) < 5:
            return raw
        k = 4
        padded = np.vstack([np.repeat(raw[:1], k, 0), raw, np.repeat(raw[-1:], k, 0)])
        kernel = np.ones(2 * k + 1) / (2 * k + 1)
        smooth = np.column_stack([np.convolve(padded[:, i], kernel, 'valid') for i in (0, 1)])
        ix = np.clip(((smooth[:, 0] - self.origin[0]) / self.res).astype(int), 0, self.width - 1)
        iy = np.clip(((smooth[:, 1] - self.origin[1]) / self.res).astype(int), 0, self.height - 1)
        before = self.clearance[nodes // self.width, nodes % self.width]
        safe = self.clearance[iy, ix] >= np.minimum(before, self.cfg.hard_clearance + .05)
        smooth[~safe] = raw[~safe]
        smooth[0], smooth[-1] = raw[0], raw[-1]
        return smooth


@dataclass
class Command:
    vx: float = 0.
    vy: float = 0.
    wz: float = 0.
    state: str = 'idle'      # drive / rotate / wait / escape / arrived / failed / idle
    free: float = 9.         # 進行方向の空き[m]
    blocked_xy: tuple = None  # 進行を妨げている障害物の位置（地図）


class Follower:
    """経路を追う。機体の長方形を少し先まで動かしてみて、当たるなら止まる・向きを変える・少しずれて抜け出す。"""

    def __init__(self, config=NavConfig()):
        self.cfg = config
        self.reset()

    def reset(self):
        self.rotating = False
        self.turn_sign, self.turn_flipped = 0, False
        self.patient = False        # LocalNavigatorが、塞がれた経路の前で空くのを待っている
        self.blocked_since = None
        self.escape = None          # (終了時刻, vx, vy, 開始位置)
        self.last_escape = -math.inf
        self.best_cost, self.best_time = math.inf, None

    # --- 機体の形と障害物 ---
    def _gaps(self, points, poses):
        """各姿勢（機体座標でのx, y, yaw）での、機体の長方形から点までの距離。(姿勢数, 点数)"""
        cfg = self.cfg
        poses = np.asarray(poses, float).reshape(-1, 3)
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        dx, dy = points[None, :, 0] - poses[:, :1], points[None, :, 1] - poses[:, 1:2]
        px, py = c * dx + s * dy, -s * dx + c * dy
        ox, oy = np.abs(px) - cfg.half_length, np.abs(py) - cfg.half_width
        outside = np.hypot(np.maximum(ox, 0), np.maximum(oy, 0))
        return outside + np.minimum(np.maximum(ox, oy), 0)

    def _free(self, points, poses, margin):
        """姿勢の並びのうち、最初に「marginより近く、かつ今より近づく」までの数と、その点の番号。"""
        if not len(points):
            return len(poses), None
        gaps = self._gaps(points, poses)
        start = self._gaps(points, [(0., 0., 0.)])[0]
        bad = (gaps < margin) & (gaps < start[None, :] - .01)
        hit = bad.any(axis=1)
        if not hit.any():
            return len(poses), None
        first = int(np.argmax(hit))
        return first, int(np.argmin(np.where(bad[first], gaps[first], np.inf)))

    def _arc(self, v, w, distance, step=.05):
        n = max(1, int(round(distance / step)))
        s = step * np.arange(1, n + 1)
        if abs(w) < 1e-3 or v <= 1e-3:
            return np.column_stack([s, np.zeros(n), np.zeros(n)]), s
        k = w / v
        return np.column_stack([np.sin(k * s) / k, (1 - np.cos(k * s)) / k, k * s]), s

    @staticmethod
    def _local(pose, obstacles):
        """近くの障害物を機体座標（前x・左y）で。"""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        local = np.asarray(obstacles, float).reshape(-1, 2) - pose[:2]
        local = np.column_stack([c * local[:, 0] + s * local[:, 1], -s * local[:, 0] + c * local[:, 1]])
        return local[(np.abs(local[:, 0]) < 1.6) & (np.abs(local[:, 1]) < 1.6)]

    def back_off(self, now, pose, obstacles):
        """指令しても動かないとき、当たらない向き（後ろ、左、右の順）へ短く動く。"""
        local, v = self._local(pose, obstacles), self.cfg.escape_speed
        for ux, uy in ((-1., 0.), (0., 1.), (0., -1.)):
            if self._free(local, np.linspace(.04, .20, 5)[:, None] * np.array([[ux, uy, 0.]]), .02)[0] == 5:
                self.escape, self.rotating = (now + 1.6, v * ux, v * uy, (pose[0], pose[1])), False
                return

    # --- 追従 ---
    def step(self, now, pose, path, planner, obstacles):
        """pose：地図の(x, y, yaw)。path：現在地からの経路。obstacles：近くの障害物の升の中心（M×2、地図）。"""
        cfg = self.cfg
        x, y, yaw = pose
        goal = planner.effective_goal()
        to_goal = math.hypot(goal[0] - x, goal[1] - y)
        if to_goal <= cfg.goal_tolerance:
            return Command(state='arrived')
        if planner.goal_blocked() and math.hypot(planner.goal[0] - x, planner.goal[1] - y) <= cfg.near_enough:
            return Command(state='arrived')
        cost = planner.cost_to_go(x, y)
        if self.best_time is None or cost < self.best_cost - .15:
            self.best_cost, self.best_time = cost, now
        elif cost > self.best_cost + 1.5:
            # 新しい障害物で遠回りになった。そこからの進み具合を見直す（時間切れの計測は続ける）。
            self.best_cost = cost
        if now - self.best_time > cfg.stuck_timeout:
            return Command(state='failed')

        c, s = math.cos(yaw), math.sin(yaw)
        local = self._local(pose, obstacles)

        def where(i):
            if i is None:
                return None
            px, py = local[i]
            return x + c * px - s * py, y + s * px + c * py

        if self.escape is not None:
            until, vx, vy, origin = self.escape
            moved = math.hypot(x - origin[0], y - origin[1])
            ahead = np.linspace(.03, .15, 4)[:, None] * np.array([[vx, vy, 0.]]) / cfg.escape_speed
            free, _ = self._free(local, ahead, .02)
            if now < until and moved < .22 and free == len(ahead):
                return Command(vx, vy, 0., 'escape')
            self.escape, self.last_escape = None, now
            self.blocked_since = None

        # 経路上でlookahead先の点へ向かう。狭い所では近くを見て角を切らない。
        gaps = np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1])) if len(path) > 1 else np.zeros(0)
        along = np.concatenate([[0.], np.cumsum(gaps)])
        ix, iy = planner.cell(x, y)
        tight = float(planner.clearance[iy, ix])
        look = cfg.lookahead if tight > .45 else .42
        target = path[min(int(np.searchsorted(along, look)), len(path) - 1)]
        error = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)

        if self.rotating:
            if abs(error) < cfg.rotate_stop:
                self.rotating = False
        elif abs(error) > cfg.rotate_start:
            self.rotating, self.turn_sign, self.turn_flipped = True, 0, False
        if self.rotating:
            # 回り始めた向きを保つ（±180度付近や、片側だけ当たる所で左右に振れない）。経路が変わって
            # 大回りになったときだけ選び直す。片側が当たれば反対へ1回だけ変え、それも無理なら平行移動で抜け出す。
            shortest, first_block = 1 if error > 0 else -1, None
            left_to_go = lambda sign: abs(error) if sign == shortest else 2 * math.pi - abs(error)
            if not self.turn_sign or (not self.turn_flipped and left_to_go(self.turn_sign) > math.radians(200)):
                self.turn_sign, self.turn_flipped = shortest, False
            while True:
                remaining = left_to_go(self.turn_sign)
                angles = np.arange(math.radians(5), min(remaining, math.radians(35)) + .02, math.radians(5))
                poses = [(0., 0., self.turn_sign * a) for a in angles]
                free, index = self._free(local, poses, cfg.turn_margin) if poses else (0, None)
                if free == len(poses):
                    self.blocked_since = None
                    speed = min(cfg.max_turn, max(cfg.min_turn, 1.5 * remaining))
                    return Command(0., 0., self.turn_sign * speed, 'rotate')
                first_block = first_block or where(index)
                if self.turn_flipped or left_to_go(-self.turn_sign) > math.radians(240):   # 少しの向き直しのために1周しない
                    return self._stopped(now, pose, local, planner, first_block, 0., turning=True)
                self.turn_sign, self.turn_flipped = -self.turn_sign, True

        # 前進。経路の曲がりを見込んだ円弧で、機体の長方形が当たらない距離を調べる。
        distance = max(.25, math.hypot(target[0] - x, target[1] - y))
        curvature = 2 * math.sin(error) / distance
        speed = cfg.max_speed
        nearby = planner.clearance[iy, ix]
        for px, py in path[::4][:6]:
            jx, jy = planner.cell(px, py)
            nearby = min(nearby, planner.clearance[jy, jx])
        room = min(1., max(0., (nearby - cfg.hard_clearance) / (.55 - cfg.hard_clearance)))
        speed = min(speed, cfg.min_speed + (cfg.max_speed - cfg.min_speed) * room)
        if abs(curvature) > 1e-3:
            speed = min(speed, cfg.max_turn / abs(curvature))
        speed = min(speed, max(cfg.min_speed, .9 * to_goal))
        speed = max(speed, cfg.min_speed)
        turn = max(-cfg.max_turn, min(cfg.max_turn, curvature * speed))
        poses, travelled = self._arc(speed, turn, .9)
        margin = cfg.side_margin if tight > cfg.hard_clearance + .05 else .02
        clear, index = self._free(local, poses, margin)
        free = float(travelled[clear - 1]) if clear else 0.
        block = where(index)
        stop = cfg.front_margin + .22 * speed      # 指令の遅れ（約0.25秒）の間に進む距離を含む
        if clear < len(poses):
            if free <= stop:
                # 正面が近い。経路の先が横にあるなら、止まらずにその場で向きを変える。
                if abs(error) > math.radians(20):
                    self.rotating, self.turn_sign, self.turn_flipped = True, 0, False
                return self._stopped(now, pose, local, planner, block, free)
            speed = max(cfg.min_speed, min(speed, .7 * math.sqrt(2 * .5 * (free - stop) + .05)))
            turn = max(-cfg.max_turn, min(cfg.max_turn, curvature * speed))
        self.blocked_since = None
        return Command(speed, 0., turn, 'drive', free, block)

    def _stopped(self, now, pose, local, planner, block, free, turning=False):
        """進めない。少し待ち、それでも空かなければ、当たらない方向へ短く動いて抜け出す。
        turning：前ではなく旋回が塞がっている（四隅が当たる）。まわりを広くしないと抜け出せない。"""
        cfg = self.cfg
        if self.blocked_since is None:
            self.blocked_since = now
        # 人が通り過ぎるのを待つ間（patient）は動かない。
        wait = cfg.turn_wait if turning else math.inf if self.patient else cfg.wait_before_escape
        if now - self.blocked_since >= wait and now - self.last_escape > 1.:
            choice = self._choose_escape(pose, local, planner, .3 if turning else .08)
            if choice is not None:
                self.escape = (now + 1.6, *choice, (pose[0], pose[1]))
                self.rotating = False
                return Command(*choice, 0., 'escape', free, block)
            self.last_escape = now
        return Command(state='wait', free=free, blocked_xy=block)

    def _choose_escape(self, pose, local, planner, wanted_gap):
        cfg = self.cfg
        x, y, yaw = pose
        here_cost = planner.cost_to_go(x, y)
        here_gap = float(self._gaps(local, [(0., 0., 0.)]).min()) if len(local) else 1.
        best, best_score = None, .02
        for degrees in range(0, 360, 45):
            a = math.radians(degrees)
            ux, uy = math.cos(a), math.sin(a)
            poses = np.linspace(.04, .24, 6)[:, None] * np.array([[ux, uy, 0.]])
            clear, _ = self._free(local, poses, .02)
            if clear < 3:
                continue
            px, py = poses[clear - 1, :2]
            wx, wy = x + math.cos(yaw) * px - math.sin(yaw) * py, y + math.sin(yaw) * px + math.cos(yaw) * py
            gap = float(self._gaps(local, [(px, py, 0.)]).min()) if len(local) else 1.
            gain = min(6., here_cost - planner.cost_to_go(wx, wy))
            score = 1.5 * (min(gap, wanted_gap) - min(here_gap, wanted_gap)) + .05 * gain - (.03 if ux < -.5 else 0.)
            if score > best_score:
                best, best_score = (cfg.escape_speed * ux, cfg.escape_speed * uy), score
        return best


class LocalNavigator:
    """障害物の記憶・経路計算・追従をまとめ、点群と姿勢から速度指令を出す。"""

    def __init__(self, width, height, resolution, origin=(0., 0.), static=None, config=NavConfig(), plan_period=.4):
        self.cfg = config
        self.grid = ObstacleGrid(width, height, resolution, origin, config)
        self.planner = Planner(width, height, resolution, origin, config)
        self.follower = Follower(config)
        self.floor = FloorEstimator()
        self.static = np.zeros((height, width), bool) if static is None else np.asarray(static, bool)
        self.plan_period = plan_period
        self.goal = self.path = None
        self.blocked = self.static
        self.since = np.full((height, width), np.inf)      # 障害物がそこに居続けている、その始まりの時刻
        self.obstacles = np.zeros((0, 2))
        self.planned_at = -math.inf
        self.spin, self.spin_from = 0., None      # 0.4 m動くまでの間に回った合計[rad]と、その起点
        self.keeping, self.switch_since, self.patience = False, None, config.patience
        self.pushed, self.bumps, self.stuck = None, [], 0      # 動かない指令を出し始めた(時刻, 姿勢)、引っかかった(姿勢, 期限)、回数

    def on_cloud(self, points_base, rotation, pose, sensor_base, now):
        """points_base：機体座標の点。rotation：機体→地図の回転（傾きを含む3×3）。pose：そのときの(x, y, yaw)。"""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        level = np.array([[c, s, 0.], [-s, c, 0.], [0., 0., 1.]]) @ rotation   # 機体座標→水平に直した機体座標
        points = np.asarray(points_base, float) @ level.T
        sensor = level @ np.asarray(sensor_base, float)
        heights = self.floor.heights(points)
        plane = self.floor.plane
        sensor_height = sensor[2] - (sensor[:2] @ plane[:2] + plane[2])
        world = np.column_stack([x + c * points[:, 0] - s * points[:, 1], y + s * points[:, 0] + c * points[:, 1], heights])
        origin = (x + c * sensor[0] - s * sensor[1], y + s * sensor[0] + c * sensor[1], sensor_height)
        self.grid.integrate(origin, world, pose, now)

    def set_goal(self, goal):
        self.goal, self.path, self.planned_at = goal, None, -math.inf
        self.spin, self.spin_from = 0., None
        self.keeping, self.switch_since, self.patience = False, None, self.cfg.patience
        self.pushed, self.bumps = None, []
        self.follower.reset()

    def cancel(self):
        self.goal = self.path = None
        self.follower.reset()

    def replan(self, pose, goal, now):
        occupied = self.grid.occupied()
        self._free_body(occupied, pose)
        self._add_bumps(occupied, now)
        self.blocked = occupied | self.static
        self.since = np.where(self.blocked, np.minimum(self.since, now), np.inf)
        spinning = self.spin > math.radians(200)
        self.planner.update(self.blocked, goal, self.path, self.cfg.keep_path_spinning if spinning else None, ~self.grid.seen())
        self.planned_at = now
        return self.planner.path_from(pose[0], pose[1])

    def near_obstacles(self, pose, now=-math.inf, reach=1.6):
        """機体のまわりの障害物の升の中心（M×2）。経路の計算を待たず、毎回の制御で最新の点群から求める。"""
        g, n = self.grid, int(reach / self.grid.res)
        ix, iy = self.planner.cell(pose[0], pose[1])
        x0, x1, y0, y1 = max(0, ix - n), min(g.width, ix + n + 1), max(0, iy - n), min(g.height, iy + n + 1)
        window = np.zeros((g.height, g.width), bool)
        layers = g.evidence.reshape(g.layers, g.height, g.width)[:, y0:y1, x0:x1]
        window[y0:y1, x0:x1] = np.maximum(layers, 0.).sum(axis=0) >= self.cfg.occupied
        self._free_body(window, pose)
        self._add_bumps(window, now)
        window[y0:y1, x0:x1] |= self.static[y0:y1, x0:x1]
        ys, xs = np.nonzero(window)
        return np.column_stack([g.origin[0] + (xs + .5) * g.res, g.origin[1] + (ys + .5) * g.res])

    def _free_body(self, occupied, pose):
        """機体のいる場所の升は空きとみなす（自分の体を障害物にしない）。"""
        x, y, yaw = pose
        ys, xs = np.nonzero(occupied)
        if not len(xs):
            return
        dx = self.grid.origin[0] + (xs + .5) * self.grid.res - x
        dy = self.grid.origin[1] + (ys + .5) * self.grid.res - y
        c, s = math.cos(yaw), math.sin(yaw)
        inside = (np.abs(c * dx + s * dy) < .33) & (np.abs(-s * dx + c * dy) < .15)
        occupied[ys[inside], xs[inside]] = False

    def _add_bumps(self, occupied, now):
        """引っかかった場所（そのときの機体のすぐ前）を、しばらく障害物として扱う。LiDARに見えない低い物などを避けるため。"""
        for (x, y, yaw), until in self.bumps:
            if now < until:
                dx, dy, c, s = self.grid._x - x, self.grid._y - y, math.cos(yaw), math.sin(yaw)
                ahead, left = c * dx + s * dy, -s * dx + c * dy
                occupied |= ((ahead > .40) & (ahead < .50) & (np.abs(left) < .17)).reshape(occupied.shape)

    def _notice_stuck(self, now, pose, command):
        """進め・回れと指令しても動かないとき（見えない物に引っかかったなど）は、一度下がって別の通り方を探す。"""
        if command.state not in ('drive', 'rotate'):
            self.pushed = None
        elif (self.pushed is None or math.hypot(pose[0] - self.pushed[1][0], pose[1] - self.pushed[1][1]) > .1
              or abs(wrap(pose[2] - self.pushed[1][2])) > .2):
            self.pushed = (now, pose)
        elif now - self.pushed[0] > self.cfg.push_timeout:
            self.pushed, self.stuck = None, self.stuck + 1
            if command.state == 'drive':
                self.bumps = [*self.bumps[-9:], (tuple(pose), now + self.cfg.bump_s)]
            self.follower.back_off(now, pose, self.obstacles)

    def _rest(self, pose):
        """今の経路のうち、現在地から先の部分。"""
        points = self.path[1:]          # 先頭は前回の現在地なので、比べる対象から外す
        i = int(np.argmin(np.hypot(points[:, 0] - pose[0], points[:, 1] - pose[1])))
        return np.vstack([[pose[:2]], points[i:]])

    def _choose(self, new, pose, now):
        """別の道への乗り換えは、その状態がしばらく続いてから。塞がれたときは人が通り過ぎるのを少し待つ。"""
        cfg = self.cfg
        self.keeping = self.follower.patient = False
        if self.path is None or len(self.path) < 2:
            return new
        old = self._rest(pose)
        near = new[np.hypot(new[:, 0] - pose[0], new[:, 1] - pose[1]) < 4.]
        apart = np.hypot(near[:, None, 0] - old[None, :, 0], near[:, None, 1] - old[None, :, 1]).min(axis=1).max()
        if apart < cfg.switch_distance or len(old) < 2:
            self.switch_since = None
            return new
        ahead = old[np.hypot(old[:, 0] - pose[0], old[:, 1] - pose[1]) < 4.]
        ix = np.clip(((ahead[:, 0] - self.grid.origin[0]) / self.grid.res).astype(int), 0, self.grid.width - 1)
        iy = np.clip(((ahead[:, 1] - self.grid.origin[1]) / self.grid.res).astype(int), 0, self.grid.height - 1)
        shut = self.planner.clearance[iy, ix].min() < cfg.hard_clearance
        if self.switch_since is None:
            self.switch_since = now
        extra = float(np.hypot(*np.diff(new, axis=0).T).sum() - np.hypot(*np.diff(old, axis=0).T).sum())     # 遠回りになる長さ[m]
        wait = cfg.switch_time
        if shut and extra > 1.:
            # 前からそこにある物（机・荷物・立ち止まっている人）は、待っても空かない。
            settled = self.planner.distances(self.blocked & (now - self.since > cfg.settled_s))[iy, ix].min() < cfg.hard_clearance
            wait = min(cfg.patience_max, self.patience * (1. if settled else 1. + extra))
        if now - self.switch_since < wait:
            self.keeping, self.follower.patient = True, shut
            return old
        self.switch_since = None
        if shut:
            self.patience = min(cfg.patience_max, 1.5 * self.patience)
        return new

    def _track_spin(self, pose):
        if self.spin_from is None or math.hypot(pose[0] - self.spin_from[0], pose[1] - self.spin_from[1]) > .4:
            self.spin, self.spin_from = 0., pose
        else:
            self.spin += abs(wrap(pose[2] - self.last_yaw))
        self.last_yaw = pose[2]

    def step(self, now, pose):
        if self.goal is None:
            return Command()
        self._track_spin(pose)
        if self.path is None or now - self.planned_at >= self.plan_period:
            self.path = self._choose(self.replan(pose, self.goal, now), pose, now)
        elif self.keeping:
            self.path = self._rest(pose)
        else:
            self.path = self.planner.path_from(pose[0], pose[1])
        self.obstacles = self.near_obstacles(pose, now)
        command = self.follower.step(now, pose, self.path, self.planner, self.obstacles)
        self._notice_stuck(now, pose, command)
        return command
