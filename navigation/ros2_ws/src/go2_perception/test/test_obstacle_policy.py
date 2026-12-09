"""人の前で停止・再開し、人以外は迂回地点の手前で1回だけ通知することを確認する。"""

from go2_perception.obstacle_policy import (
    MOVING_OBSTACLE, PATH_CLEAR, SLOW_DOWN, STATIC_OBSTACLE, GuardConfig, ObstaclePolicy, assess, in_corridor,
)

CONFIG = GuardConfig()
LABELS = {"person"}


def frame(*objects):
    return {"width": 640, "height": 480, "objects": list(objects)}


def person(x1=270, y1=100, x2=370, y2=400, **extra):
    return dict(label="person", confidence=0.9, bbox=[x1, y1, x2, y2], **extra)


def test_camera_only_person_in_center_and_large_blocks():
    assert assess(frame(person()), LABELS, None, CONFIG) == (True, True)
    # 画面の端、または小さい（遠い）人は停止しない。
    assert assess(frame(person(0, 100, 100, 400)), LABELS, None, CONFIG)[0] is False
    assert assess(frame(person(300, 200, 340, 260)), LABELS, None, CONFIG)[0] is False
    # 椅子は大きく中央でも停止しない（迂回はNav2が行う）。
    chair = dict(label="chair", confidence=0.9, bbox=[270, 100, 370, 400])
    assert assess(frame(chair), LABELS, None, CONFIG) == (False, False)


def test_lidar_front_distance_vetoes_camera_only_but_unknown_does_not():
    # 停止は機体の前端から0.3 m以内（LiDARはbase_link基準なので、front_offset 0.35 mを足した0.65 m以内）。
    assert assess(frame(person()), LABELS, 4.0, CONFIG)[0] is False
    assert assess(frame(person()), LABELS, 2.0, CONFIG)[0] is False   # 以前は2 m先の人でも停止していた
    assert assess(frame(person()), LABELS, 1.2, CONFIG)[0] is False
    assert assess(frame(person()), LABELS, 0.70, CONFIG)[0] is False  # 前端から0.35 m
    assert assess(frame(person()), LABELS, 0.64, CONFIG)[0] is True   # 前端から0.29 m
    assert assess(frame(person()), LABELS, 0.45, CONFIG)[0] is True
    assert assess(frame(person()), LABELS, None, CONFIG)[0] is True


def test_measured_distance_uses_corridor_instead_of_image_size():
    small = person(300, 200, 340, 260, distance_m=0.6, bearing_deg=5.0)   # 前端から約0.25 m
    assert assess(frame(small), LABELS, 9.0, CONFIG)[0] is True
    ahead = person(distance_m=0.8, bearing_deg=0.0)                       # 前端から0.45 m
    assert assess(frame(ahead), LABELS, 0.8, CONFIG) == (False, True)
    side = person(distance_m=1.5, bearing_deg=60.0)  # 横に1.3m：通路の外
    assert assess(frame(side), LABELS, None, CONFIG)[0] is False
    near_but_outside_stop = person(distance_m=2.8, bearing_deg=0.0)
    assert assess(frame(near_but_outside_stop), LABELS, None, CONFIG) == (False, True)
    far = person(distance_m=3.5, bearing_deg=0.0)
    assert assess(frame(far), LABELS, None, CONFIG) == (False, False)
    assert not in_corridor(dict(distance_m=1.0, bearing_deg=180.0), 0, 0, .5, .3, 2.0, .6)


def test_malformed_detection_is_ignored():
    assert assess({"objects": [person()]}, LABELS, None, CONFIG) == (False, False)
    assert assess(frame(dict(label="person", bbox=[1, 2])), LABELS, None, CONFIG) == (False, False)


def test_stop_wait_resume_only_while_navigating():
    policy = ObstaclePolicy(CONFIG)
    assert policy.update(0.0, True, False, False) == []
    assert policy.update(0.2, True, True, True) == [MOVING_OBSTACLE]
    assert policy.blocked
    assert policy.update(0.4, True, True, True) == []
    # 一瞬見失っても、clear_timeが経つまでは止まったまま。
    assert policy.update(1.0, True, False, False) == []
    assert policy.blocked
    assert policy.update(1.95, True, False, False) == [PATH_CLEAR]
    assert not policy.blocked


def test_hold_is_kept_but_silent_when_not_navigating():
    policy = ObstaclePolicy(CONFIG)
    assert policy.update(0.0, False, True, True) == []
    assert policy.blocked
    # 案内開始時に既に人がいれば、その時点で一度だけ伝える。
    assert policy.update(0.2, True, True, True) == [MOVING_OBSTACLE]


def test_static_obstacle_announced_once_within_distance_and_not_near_person():
    policy = ObstaclePolicy(CONFIG)
    assert policy.update(0.0, True, False, False, (5.0, 1.0, 3.0)) == []
    assert policy.update(1.0, True, False, False, (5.0, 1.0, 1.9)) == [STATIC_OBSTACLE]
    assert policy.update(1.2, True, False, False, (5.3, 1.0, 1.5)) == []
    assert policy.update(2.0, True, False, False, (8.0, 1.0, 1.5)) == [STATIC_OBSTACLE]
    # goalが終われば記録を消し、次の案内では同じ地点も通知する。
    policy.update(3.0, False, False, False)
    assert policy.update(3.2, True, False, False, (5.0, 1.0, 1.0)) == [STATIC_OBSTACLE]


def test_person_caused_detour_is_not_called_static_obstacle():
    policy = ObstaclePolicy(CONFIG)
    assert policy.update(0.0, True, False, True, (5.0, 1.0, 1.5)) == []
    assert policy.update(1.5, True, False, False, (5.0, 1.0, 1.5)) == []
    assert policy.update(2.1, True, False, False, (5.0, 1.0, 1.5)) == [STATIC_OBSTACLE]
    policy = ObstaclePolicy(CONFIG)
    assert policy.update(0.0, True, True, True, (5.0, 1.0, 1.5)) == [MOVING_OBSTACLE]


def test_non_person_obstacle_slows_down_and_recovers():
    policy = ObstaclePolicy(CONFIG)
    assert policy.speed_scale == 1.0
    assert policy.update(0.0, True, False, False, obstacle_distance=3.0) == []
    # 減速は機体の前端から0.3 m以内（LiDARはbase_link基準なので0.65 m以内）。
    assert policy.update(0.5, True, False, False, obstacle_distance=1.0) == []      # 前端から0.65 m
    assert policy.update(0.6, True, False, False, obstacle_distance=0.70) == []     # 前端から0.35 m
    assert policy.slow is False
    assert policy.update(1.0, True, False, False, obstacle_distance=0.6) == [SLOW_DOWN]
    assert policy.speed_scale == CONFIG.slow_scale
    # 離れても slow_release_time までは減速を保つ。
    assert policy.update(1.5, True, False, False, obstacle_distance=3.0) == []
    assert policy.slow is True
    policy.update(1.0 + CONFIG.slow_release_time, True, False, False, obstacle_distance=3.0)
    assert policy.slow is False and policy.speed_scale == 1.0
    # 迂回地点が近い場合も減速する。迂回の案内（STATIC_OBSTACLE）と重ねて減速は案内しない。
    assert policy.update(4.0, True, False, False, detour=(1.0, 1.0, 5.0), obstacle_distance=None) == []
    assert policy.update(5.0, True, False, False, detour=(1.0, 1.0, 0.6)) == [STATIC_OBSTACLE]
    assert policy.slow is True


def test_person_stops_instead_of_slow_announcement():
    policy = ObstaclePolicy(CONFIG)
    events = policy.update(0.0, True, True, True, obstacle_distance=0.6)
    assert events == [MOVING_OBSTACLE]
    assert policy.blocked and policy.slow
    # 人が去っても、人を見た直後は「ゆっくり進みます」とは言わない（再開の案内がある）。
    assert policy.update(CONFIG.clear_time, True, False, False, obstacle_distance=0.6) == [PATH_CLEAR]


def test_slow_announcement_respects_cooldown_and_navigation():
    policy = ObstaclePolicy(CONFIG)
    assert policy.update(0.0, False, False, False, obstacle_distance=0.5) == []   # 案内前は話さない
    assert policy.slow is True
    policy.update(10.0, True, False, False, obstacle_distance=5.0)
    assert policy.update(20.0, True, False, False, obstacle_distance=0.6) == [SLOW_DOWN]
    policy.update(25.0, True, False, False, obstacle_distance=5.0)
    assert policy.slow is False
    assert policy.update(25.5, True, False, False, obstacle_distance=0.6) == []    # cooldown中
    assert policy.slow is True


def test_camera_does_not_affect_motion_when_person_stop_is_off():
    from go2_perception.obstacle_policy import ObstaclePolicy, SLOW_DOWN
    config = GuardConfig(person_stop=False)
    policy = ObstaclePolicy(config)
    # 中央の大きな人（LiDARの前方距離が分からない）：以前は停止。今はカメラを動きに使わないので通常速度。
    blocking, nearby = assess(frame(person()), LABELS, None, config)
    assert blocking is True
    assert policy.update(0.0, True, blocking, nearby, None, None) == []
    assert policy.blocked is False and policy.slow is False and policy.speed_scale == 1.0
    # 人でも他の障害物でも、LiDARで前端から0.3 m以内なら減速し、人の近くでも減速を案内する。
    assert policy.update(1.0, True, blocking, nearby, None, 0.6) == [SLOW_DOWN]
    assert policy.blocked is False and policy.speed_scale == config.slow_scale
    policy.update(2.0, True, False, False, None, 3.0)
    policy.update(2.0 + config.slow_release_time, True, False, False, None, 3.0)
    assert policy.slow is False and policy.speed_scale == 1.0


def test_person_stop_on_still_holds():
    from go2_perception.obstacle_policy import MOVING_OBSTACLE, ObstaclePolicy
    policy = ObstaclePolicy(GuardConfig(person_stop=True))
    assert policy.update(0.0, True, True, True, None, 0.5) == [MOVING_OBSTACLE]
    assert policy.blocked is True


# カメラとLiDARで求めた人の距離（平滑化済み）で停止を判定する。
def test_person_ahead_distance_uses_corridor():
    from go2_perception.obstacle_policy import GuardConfig, person_ahead_distance
    detections = {"objects": [
        {"label": "person", "distance_m": 2.0, "bearing_deg": 0.0},
        {"label": "person", "distance_m": 1.0, "bearing_deg": 80.0},   # 横にいる人
        {"label": "chair", "distance_m": 0.5, "bearing_deg": 0.0},
        {"label": "person", "bbox": [0, 0, 10, 10]},                     # 距離なし
    ]}
    assert abs(person_ahead_distance(detections, {"person"}, GuardConfig()) - 2.0) < 1e-9
    assert person_ahead_distance({"objects": []}, {"person"}, GuardConfig()) is None


def test_smoothed_distance_decides_blocking():
    from go2_perception.obstacle_policy import GuardConfig, assess
    config = GuardConfig()
    # このフレームの値は0.5 m（近い外れ値）でも、平滑化した距離が2.0 mなら止まらない。
    detections = {"width": 640, "height": 480, "objects": [
        {"label": "person", "distance_m": 0.5, "bearing_deg": 0.0, "bbox": [200, 0, 440, 480]}]}
    assert not assess(detections, {"person"}, 2.0, config, person_distance=2.0)[0]
    assert assess(detections, {"person"}, 2.0, config, person_distance=0.6)[0]
    # 平滑化した距離がなければ、従来どおりそのフレームの距離で判定する。
    assert assess(detections, {"person"}, 2.0, config)[0]
