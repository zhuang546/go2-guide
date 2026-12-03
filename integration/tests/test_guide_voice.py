"""案内の読み上げ順と音声ファイルの確認（ROS・実機・ネットワーク不要）。"""

import json

from integration.guide_voice import PHRASES, cache_path, missing_audio, select_next


def item(key, priority, t):
    return {"key": key, "priority": priority, "t": t}


def test_priority_first_then_oldest():
    pending = [item("straight", 0, 0.0), item("person_stop", 2, 0.5), item("slow", 1, 0.2)]
    assert select_next(pending, 1.0)["key"] == "person_stop"
    assert select_next(pending, 1.0)["key"] == "slow"
    assert select_next(pending, 1.0)["key"] == "straight"
    assert select_next(pending, 1.0) is None


def test_only_latest_direction_and_person_state_are_kept():
    pending = [item("left", 0, 0.0), item("straight", 0, 0.5), item("person_stop", 2, 0.6),
               item("resume", 2, 0.9)]
    assert select_next(pending, 1.0)["key"] == "resume"
    assert select_next(pending, 1.0)["key"] == "straight"
    assert select_next(pending, 1.0) is None


def test_stale_guidance_is_dropped_but_arrival_kept_longer():
    pending = [item("straight", 0, 0.0), item("arrived", 2, 0.0)]
    assert select_next(pending, 5.0)["key"] == "arrived"
    assert select_next(pending, 5.0) is None


def test_missing_audio_detects_changed_text(tmp_path):
    assert set(missing_audio(tmp_path)) == set(PHRASES)
    for key in PHRASES:
        cache_path(key, tmp_path).write_bytes(b"RIFF")
    (tmp_path / "go2guide_nav_ja.json").write_text(json.dumps(PHRASES, ensure_ascii=False), encoding="utf-8")
    assert missing_audio(tmp_path) == []
    changed = dict(PHRASES, straight="まっすぐ")
    (tmp_path / "go2guide_nav_ja.json").write_text(json.dumps(changed, ensure_ascii=False), encoding="utf-8")
    assert missing_audio(tmp_path) == ["straight"]
