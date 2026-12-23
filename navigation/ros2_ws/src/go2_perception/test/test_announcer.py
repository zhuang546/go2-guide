"""進行方向・障害物・到着の案内の文言と、読み上げのタイミングを確認する（ROS不要）。"""

from go2_perception.announcer import PHRASES, GuideAnnouncer


def keys(items):
    return [item.key for item in items]


def start(announcer, now=0.0):
    announcer.on_status({"state": "planning", "request_id": "r1", "destination": {"id": "F03"}}, now)
    return keys(announcer.on_status({"state": "navigating", "request_id": "r1"}, now))


def test_all_phrases_are_japanese_sentences():
    for text in PHRASES.values():
        assert text.endswith("。")
        assert not text.isascii()


def test_start_direction_turn_and_arrival():
    a = GuideAnnouncer(settle_time=1.0)
    assert start(a) == ["start"]
    assert a.on_direction("STRAIGHT", 0.0) == []
    assert a.tick(1.0) == []                                   # 「直進します」は2秒続いてから
    assert keys(a.tick(2.0)) == ["straight"]
    assert a.tick(5.0) == []                                   # 同じ方向は繰り返さない
    assert a.on_direction("LEFT", 6.0) == []
    assert keys(a.on_direction("LEFT", 7.1)) == ["left"]
    a.on_direction("ARRIVING", 8.0)
    assert keys(a.tick(9.0)) == ["arriving"]
    assert keys(a.on_status({"state": "arrived", "request_id": "r1"}, 10.0)) == ["arrived"]
    assert a.on_status({"state": "arrived", "request_id": "r1"}, 10.5) == []
    assert a.view()["icon"] == "arrived"


def test_short_flicker_is_not_announced():
    a = GuideAnnouncer(settle_time=1.0)
    start(a)
    a.on_direction("STRAIGHT", 0.0)
    a.tick(2.0)
    a.on_direction("RIGHT", 7.0)
    a.on_direction("STRAIGHT", 7.4)                            # 再計画による一瞬の揺れ
    assert a.tick(10.0) == []


def test_directions_are_not_read_back_to_back():
    a = GuideAnnouncer(settle_time=1.0)
    start(a)
    a.on_direction("LEFT", 0.0)
    assert keys(a.tick(1.0)) == ["left"]
    a.on_direction("RIGHT", 2.0)                               # すぐ次の曲がり角
    assert a.tick(3.5) == []
    assert keys(a.tick(5.0)) == ["right"]                      # 前の案内から4秒空けて読む
    a.on_direction("ARRIVING", 5.5)
    assert keys(a.tick(6.5)) == ["arriving"]                   # 到着は待たせない


def test_person_hold_and_resume():
    a = GuideAnnouncer(settle_time=1.0)
    start(a)
    assert keys(a.on_event("MOVING_OBSTACLE", 1.0)) == ["person_stop"]
    a.on_direction("LEFT", 1.0)
    assert a.tick(3.0) == []                                   # 停止中は方向を読まない
    assert a.view()["icon"] == "hold" and a.view()["level"] == "stop"
    assert keys(a.on_event("PATH_CLEAR", 4.0)) == ["resume"]
    assert a.tick(4.5) == []
    assert keys(a.tick(5.0)) == ["left"]


def test_slow_and_static_events_and_unknown_event():
    a = GuideAnnouncer()
    start(a)
    assert keys(a.on_event("SLOW_DOWN", 1.0)) == ["slow"]
    assert a.view()["level"] == "warn"
    assert keys(a.on_event("STATIC_OBSTACLE", 2.0)) == ["static"]
    assert a.on_event("SOMETHING", 3.0) == []


def test_failure_and_rejection_messages():
    a = GuideAnnouncer()
    start(a)
    assert keys(a.on_status({"state": "failed", "request_id": "r1"}, 1.0)) == ["stopped"]
    assert a.on_status({"state": "canceled", "request_id": "r1"}, 1.1) == []   # 2回言わない
    b = GuideAnnouncer()
    assert keys(b.on_status({"state": "rejected", "request_id": "r2", "reason": "x"}, 0.0)) == ["start_failed"]


def test_directions_ignored_when_not_navigating():
    a = GuideAnnouncer()
    assert a.on_direction("STRAIGHT", 0.0) == []
    assert a.tick(5.0) == []
    assert a.view()["icon"] == "idle"


def test_camera_hold_is_not_reported_as_a_person():
    a = GuideAnnouncer()
    start(a)
    a.on_guard({"hold": True, "person_hold": False, "camera_hold": True, "slow": False})
    view = a.view()
    assert view["icon"] == "hold" and "カメラ" in view["detail"] and "人" not in view["detail"]
    a.on_guard({"hold": True, "person_hold": True, "camera_hold": False, "slow": False})
    assert "前方に人がいます" in a.view()["detail"]
    a.on_guard({"hold": True, "slow": False})                    # person_holdの無い古い配信側
    assert "前方に人がいます" in a.view()["detail"]
