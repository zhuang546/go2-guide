"""人（動的障害物）の前では止まって待ち、それ以外はNav2の迂回に任せるための判定。ROS非依存。

判定の規則：
- dynamic_labels（既定はperson）の物体が前方の通路を塞いでいれば停止（hold）し、MOVING_OBSTACLEを出す。
  停止に使うのは、カメラ（YOLOの人の領域）とLiDARの点を対応付けて距離が求まった人だけ。
  画像だけ、またはLiDARの前方距離だけでは停止しない（別の物体が近いだけで止まらないため）。
- 停止後は前方の近接物や距離不明の人が残る間も待ち、clear_time秒空けばPATH_CLEARを出す。
- それ以外の障害物（YOLOが知らない箱も含む）はNav2のcostmapが迂回する。
  turn_guideが推定した迂回の原因地点にstatic_announce_distance以内まで近づいたら、
  近くに人がいない場合だけSTATIC_OBSTACLEを1回出す。
- 人で停止していない間に、前方のLiDAR距離または迂回の原因地点がslow_distance以内なら減速する
  （speed_scale=slow_scale）。減速に入ったときSLOW_DOWNを出す（slow_announce_cooldown秒に1回まで）。
  離れてからslow_release_time秒で元の速度に戻す。
- 走行エンジン（go2_mat_navigation/go2_local_nav.py）が動いているときは、止まる・避ける・減速はエンジンが
  LiDARだけで行う。ここでは、エンジンが実際に塞がれて待っている間だけ案内を出す（近くに人がいれば
  MOVING_OBSTACLE、いなければSTATIC_OBSTACLE。動き出したらPATH_CLEAR）。SLOW_DOWNは出さない。
イベント名はinteraction/go2_voice/dialogue.pyのon_navigation_eventの語彙と同じにする。
"""

from dataclasses import dataclass
from math import cos, hypot, radians, sin

MOVING_OBSTACLE = "MOVING_OBSTACLE"
PATH_CLEAR = "PATH_CLEAR"
STATIC_OBSTACLE = "STATIC_OBSTACLE"
SLOW_DOWN = "SLOW_DOWN"


@dataclass(frozen=True)
class GuardConfig:
    # 停止判定。カメラとLiDARを対応付けて距離が求まった人だけで判定する（画像だけの人では止まらない）。
    # 距離は機体の前端からの空き（base_linkからの距離 − front_offset）。LiDARは機体（self_box、
    # base_linkから前方0.4 mまで）を除いて測るので、base_link基準の0.3 mは観測できない。
    stop_distance: float = 0.3          # 前端からこれより近い前方の人で停止[m]
    front_offset: float = 0.35          # base_linkから機体前端まで[m]（Go2の全長約0.70 m）
    corridor_half_width: float = 0.6    # 通路とみなす左右の半幅[m]
    center_fraction: float = 0.5        # 画像中央のこの割合（幅）に枠の中心がある人だけを停止の対象にする
    # 静的障害物の通知を控える「近くの人」の判定（停止判定より広い）。
    visible_center_fraction: float = 0.8
    visible_height_ratio: float = 0.2
    static_announce_distance: float = 2.0   # 迂回の原因地点にこれ以内まで近づいたら通知[m]
    clear_time: float = 1.5             # 塞ぐ人がこの秒数いなければ再開
    person_memory: float = 2.0          # 人を見てからこの秒数は静的障害物と言わない
    same_obstacle_radius: float = 1.0   # 通知済み地点からこれ以内の迂回は同じ障害物とみなす[m]
    # 人以外の障害物の手前での減速。
    slow_distance: float = 0.3          # 前方の障害物（LiDAR）・迂回地点が機体の前端からこれ以内なら減速[m]
    slow_scale: float = 0.5             # 減速中の前進速度の倍率（0〜1）
    slow_release_time: float = 1.5      # 障害物が離れてからこの秒数で元の速度に戻す
    slow_announce_cooldown: float = 10.0  # SLOW_DOWNを再び出すまでの最短秒数
    # Falseなら人でも停止せず、カメラ（YOLO）は動きに使わない。減速はLiDARの距離だけで、回避はNav2が行う。
    person_stop: bool = True
    # 走行エンジンが塞がれて待っているときの案内。
    wait_announce_time: float = 1.0     # この秒数待ち続けたら案内する
    static_cooldown: float = 15.0       # STATIC_OBSTACLEを再び出すまでの最短秒数


def in_corridor(obj, width, height, center_fraction, min_height_ratio,
                stop_distance, corridor_half_width, front_offset=0.0):
    """1物体が前方の通路にいるか。distance_m/bearing_degがあれば優先し、なければ画像の枠で判定。

    distance_m（base_link基準）があれば、前方距離からfront_offsetを引いた空きをstop_distanceと比べる。
    """
    distance, bearing = obj.get("distance_m"), obj.get("bearing_deg")
    if distance is not None and bearing is not None:
        angle = radians(bearing)
        ahead, lateral = distance * cos(angle), distance * sin(angle)
        return 0.0 <= ahead - front_offset <= stop_distance and abs(lateral) <= corridor_half_width
    x1, y1, x2, y2 = obj["bbox"]
    return (abs((x1 + x2) / 2.0 - width / 2.0) <= center_fraction * width / 2.0
            and (y2 - y1) >= min_height_ratio * height)


def person_ahead_distance(detections, labels, config):
    """LiDAR距離が付いた（カメラと融合できた）人のうち、通路上で最も近い前方距離[m]（base_link基準）。

    通路は左右corridor_half_width以内・前方で、かつ枠の中心が画像中央のcenter_fraction以内。
    該当がなければNone。
    """
    width = detections.get("width") or 0
    best = None
    for obj in detections.get("objects", []):
        distance, bearing, box = obj.get("distance_m"), obj.get("bearing_deg"), obj.get("bbox")
        if (obj.get("label") not in labels or distance is None or bearing is None
                or width <= 0 or not box or len(box) != 4
                or abs((box[0] + box[2]) / 2.0 - width / 2.0) > config.center_fraction * width / 2.0):
            continue
        ahead, lateral = distance * cos(radians(bearing)), distance * sin(radians(bearing))
        if ahead >= 0.0 and abs(lateral) <= config.corridor_half_width:
            best = ahead if best is None else min(best, ahead)
    return best


def assess(detections, labels, config, person_distance=None, *, holding=False):
    """検出JSON（detections）から(blocking, nearby)を返す。

    blocking：停止すべき人がいる。person_distance（person_ahead_distanceを数フレームの中央値で
    平滑化した前方距離）で停止を開始する。停止中は正面の人の距離が欠けても停止を保つ。
    nearby：静的障害物の通知を控えるべき人がいる。
    """
    width, height = detections.get("width") or 0, detections.get("height") or 0
    blocking = person_distance is not None and person_distance - config.front_offset <= config.stop_distance
    nearby = False
    for obj in detections.get("objects", []):
        if obj.get("label") not in labels:
            continue
        if obj.get("distance_m") is None and (width <= 0 or height <= 0 or len(obj.get("bbox") or []) != 4):
            continue
        if holding and obj.get("distance_m") is None and in_corridor(
                obj, width, height, config.center_fraction, config.visible_height_ratio,
                config.stop_distance, config.corridor_half_width):
            return True, True
        if in_corridor(obj, width, height, config.visible_center_fraction,
                       config.visible_height_ratio, config.static_announce_distance + 1.0,
                       config.corridor_half_width * 2.0):
            nearby = True
    return blocking, nearby or blocking


class ObstaclePolicy:
    """停止状態（hold）と、案内イベントの発行を決める状態機械。時刻は単調増加の秒。"""

    def __init__(self, config=GuardConfig()):
        self.config = config
        self.blocked = False
        self._last_blocking = self._last_person = float("-inf")
        self._announced_block = False
        self._announced_points = []
        self.slow = False
        self._last_near = self._last_slow_announce = float("-inf")
        self._waiting_since = self._driving_since = None
        self._last_static = float("-inf")

    @property
    def waiting(self):
        """人のために止まっていると案内中か（画面表示用）。"""
        return self._announced_block

    def update_engine(self, now, executing, engine, nearby, detour=None):
        """走行エンジンの状態（drive / rotate / wait / escape など）から案内イベントを決める。停止・減速はしない。"""
        c = self.config
        self.blocked = self.slow = False
        if nearby:
            self._last_person = now
        if not executing:
            self._announced_block, self._announced_points = False, []
            self._waiting_since = self._driving_since = None
            return []
        person = now - self._last_person <= c.person_memory
        events = []
        if engine == "wait":
            self._driving_since = None
            self._waiting_since = now if self._waiting_since is None else self._waiting_since
            if now - self._waiting_since >= c.wait_announce_time and not self._announced_block and person:
                self._announced_block = True
                events.append(MOVING_OBSTACLE)
        elif engine in ("drive", "rotate"):
            self._waiting_since = None
            self._driving_since = now if self._driving_since is None else self._driving_since
            if self._announced_block and now - self._driving_since >= c.wait_announce_time:
                self._announced_block = False
                events.append(PATH_CLEAR)
        stuck = self._waiting_since is not None and now - self._waiting_since >= c.wait_announce_time
        new_detour = (detour is not None and detour[2] <= c.static_announce_distance
                      and all(hypot(detour[0] - x, detour[1] - y) > c.same_obstacle_radius
                              for x, y in self._announced_points))
        if (not person and not self._announced_block and (stuck or new_detour)
                and now - self._last_static >= c.static_cooldown):
            if new_detour:
                self._announced_points.append((detour[0], detour[1]))
            self._last_static = now
            events.append(STATIC_OBSTACLE)
        return events

    @property
    def speed_scale(self):
        """前進速度の倍率。停止はholdで別に行うので、ここでは減速だけを表す。"""
        return min(1.0, max(0.0, self.config.slow_scale)) if self.slow else 1.0

    def update(self, now, executing, blocking, nearby, detour=None, obstacle_distance=None):
        """detourは(x, y, distance_m)またはNone。obstacle_distanceは前方の最近距離[m]またはNone。

        今回出す案内イベントのリストを返す。blocked（停止）とslow（減速）は案内中かどうかに関係なく
        更新する。イベントは案内中（EXECUTING）だけ出す。
        """
        c = self.config
        if not c.person_stop:
            blocking = False  # 人でも止まらない（カメラは動きに使わない）
        # LiDAR単独では停止を開始しない。人で停止した後だけ、前方の空きを再開条件にする。
        if blocking or (self.blocked and obstacle_distance is not None
                        and 0 <= obstacle_distance <= c.front_offset + c.stop_distance):
            self.blocked, self._last_blocking = True, now
        elif self.blocked and now - self._last_blocking >= c.clear_time:
            self.blocked = False
        if blocking or nearby:
            self._last_person = now
        # 距離はbase_link基準なので、機体の前端からの空きに直して比べる。
        distances = [d - c.front_offset for d in (obstacle_distance, detour[2] if detour is not None else None)
                     if d is not None and d >= 0.0]
        was_slow = self.slow
        if distances and min(distances) <= c.slow_distance:
            self.slow, self._last_near = True, now
        elif self.slow and now - self._last_near >= c.slow_release_time:
            self.slow = False
        if not executing:
            # 案内していない間は話さない。次のgoalでは同じ障害物も改めて通知する。
            self._announced_block = False
            self._announced_points = []
            return []
        events = []
        if self.blocked and not self._announced_block:
            self._announced_block = True
            events.append(MOVING_OBSTACLE)
        elif not self.blocked and self._announced_block:
            self._announced_block = False
            events.append(PATH_CLEAR)
        if (detour is not None and not self.blocked
                and now - self._last_person > c.person_memory
                and detour[2] <= c.static_announce_distance
                and all(hypot(detour[0] - x, detour[1] - y) > c.same_obstacle_radius
                        for x, y in self._announced_points)):
            self._announced_points.append((detour[0], detour[1]))
            events.append(STATIC_OBSTACLE)
        # 減速の案内は、人で止まっている間・人の近く・迂回の案内と同時には出さない（人は別の案内がある）。
        # 人で止まらない設定（person_stop=False）では、人の近くでも減速を案内する。
        if (self.slow and not was_slow and not self.blocked and STATIC_OBSTACLE not in events
                and (not c.person_stop or now - self._last_person > c.person_memory)
                and now - self._last_slow_announce >= c.slow_announce_cooldown):
            self._last_slow_announce = now
            events.append(SLOW_DOWN)
        return events
