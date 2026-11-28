"""人（動的障害物）の前では止まって待ち、それ以外はNav2の迂回に任せるための判定。ROS非依存。

判定の規則：
- dynamic_labels（既定はperson）の物体が前方の通路を塞いでいれば停止（hold）し、MOVING_OBSTACLEを出す。
- 塞ぐ物体がclear_time秒いなくなれば再開し、PATH_CLEARを出す。
- それ以外の障害物（YOLOが知らない箱も含む）はNav2のcostmapが迂回する。
  turn_guideが推定した迂回の原因地点にstatic_announce_distance以内まで近づいたら、
  近くに人がいない場合だけSTATIC_OBSTACLEを1回出す。
イベント名はinteraction/go2_voice/dialogue.pyのon_navigation_eventの語彙と同じにする。
"""

from dataclasses import dataclass
from math import cos, hypot, radians, sin

MOVING_OBSTACLE = "MOVING_OBSTACLE"
PATH_CLEAR = "PATH_CLEAR"
STATIC_OBSTACLE = "STATIC_OBSTACLE"


@dataclass(frozen=True)
class GuardConfig:
    # 停止判定。距離が分かる物体はLiDAR距離、分からない物体は画像上の位置と大きさで判定する。
    stop_distance: float = 2.0          # これより近い前方の人で停止[m]
    corridor_half_width: float = 0.6    # 通路とみなす左右の半幅[m]
    center_fraction: float = 0.5        # 画像中央のこの割合（幅）に枠の中心がある人を通路上とみなす
    min_height_ratio: float = 0.35      # 枠の高さが画像高さのこの割合以上なら近いとみなす（未校正時）
    # 静的障害物の通知を控える「近くの人」の判定（停止判定より広い）。
    visible_center_fraction: float = 0.8
    visible_height_ratio: float = 0.2
    static_announce_distance: float = 2.0   # 迂回の原因地点にこれ以内まで近づいたら通知[m]
    clear_time: float = 1.5             # 塞ぐ人がこの秒数いなければ再開
    person_memory: float = 2.0          # 人を見てからこの秒数は静的障害物と言わない
    same_obstacle_radius: float = 1.0   # 通知済み地点からこれ以内の迂回は同じ障害物とみなす[m]


def in_corridor(obj, width, height, center_fraction, min_height_ratio,
                stop_distance, corridor_half_width):
    """1物体が前方の通路にいるか。distance_m/bearing_degがあれば優先し、なければ画像の枠で判定。"""
    distance, bearing = obj.get("distance_m"), obj.get("bearing_deg")
    if distance is not None and bearing is not None:
        angle = radians(bearing)
        ahead, lateral = distance * cos(angle), distance * sin(angle)
        return 0.0 <= ahead <= stop_distance and abs(lateral) <= corridor_half_width
    x1, y1, x2, y2 = obj["bbox"]
    return (abs((x1 + x2) / 2.0 - width / 2.0) <= center_fraction * width / 2.0
            and (y2 - y1) >= min_height_ratio * height)


def assess(detections, labels, lidar_front_m, config):
    """検出JSON（detections）から(blocking, nearby)を返す。

    blocking：停止すべき人がいる。画像だけで判定した人は、LiDARの前方距離が分かっていて
    stop_distanceより遠い場合は採用しない（遠くの観客などで止まらないため）。
    lidar_front_mがNone（観測不足・未受信）なら画像の判定を採用する（止まる側に倒す）。
    nearby：静的障害物の通知を控えるべき人がいる。
    """
    width, height = detections.get("width") or 0, detections.get("height") or 0
    blocking = nearby = False
    for obj in detections.get("objects", []):
        if obj.get("label") not in labels:
            continue
        camera_only = obj.get("distance_m") is None
        if camera_only and (width <= 0 or height <= 0 or len(obj.get("bbox") or []) != 4):
            continue
        if in_corridor(obj, width, height, config.center_fraction, config.min_height_ratio,
                       config.stop_distance, config.corridor_half_width):
            if not camera_only or lidar_front_m is None or lidar_front_m <= config.stop_distance:
                blocking = True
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

    def update(self, now, executing, blocking, nearby, detour=None):
        """detourは(x, y, distance_m)またはNone。今回出す案内イベントのリストを返す。

        blocked（停止）は案内中かどうかに関係なく更新する。イベントは案内中（EXECUTING）だけ出す。
        """
        c = self.config
        if blocking:
            self.blocked, self._last_blocking = True, now
        elif self.blocked and now - self._last_blocking >= c.clear_time:
            self.blocked = False
        if blocking or nearby:
            self._last_person = now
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
        return events
