"""障害物案内の文言・キャッシュ名・イベントの間引きを確認する。ROS・実機・ネットワークは不要。"""

from integration.obstacle_voice import EVENT_KEYS, cache_path, missing_audio, next_event, phrase


def test_phrases_reuse_interaction_messages():
    assert phrase("STATIC_OBSTACLE", "en") == "There's an obstacle ahead. Please go around it carefully."
    assert phrase("MOVING_OBSTACLE", "ja") == "人が通ります。止まってお待ちください。"
    assert phrase("PATH_CLEAR", "en") == "Let's continue."
    assert set(EVENT_KEYS) == {"STATIC_OBSTACLE", "MOVING_OBSTACLE", "PATH_CLEAR"}


def test_cache_names_are_unique_and_missing_files_are_reported(tmp_path):
    names = {cache_path(e, lang, tmp_path).name for e in EVENT_KEYS for lang in ("en", "ja")}
    assert len(names) == 6
    assert len(missing_audio("en", tmp_path)) == 3
    for event in EVENT_KEYS:
        cache_path(event, "en", tmp_path).write_bytes(b"")
    assert missing_audio("en", tmp_path) == []


def test_old_events_are_dropped_and_only_latest_stop_state_is_spoken():
    pending = [("STATIC_OBSTACLE", 0.0)]
    assert next_event(pending, 10.0) is None
    pending = [("MOVING_OBSTACLE", 9.0), ("PATH_CLEAR", 9.5)]
    assert next_event(pending, 10.0) == "PATH_CLEAR"
    assert pending == []
    pending = [("STATIC_OBSTACLE", 9.0), ("MOVING_OBSTACLE", 9.5)]
    assert next_event(pending, 10.0) == "STATIC_OBSTACLE"
    assert next_event(pending, 10.0) == "MOVING_OBSTACLE"
    assert next_event(pending, 10.0) is None
