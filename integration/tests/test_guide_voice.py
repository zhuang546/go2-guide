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


def test_stream_pcm_is_48k_mono_with_same_length(tmp_path):
    import wave

    import numpy as np

    from integration.go2_stream import RATE, load_pcm
    path = tmp_path / "tone.wav"
    tone = (np.sin(np.arange(44100) * 2 * np.pi * 440 / 44100) * 10000).astype("<i2")
    with wave.open(str(path), "wb") as out:
        out.setnchannels(2)
        out.setsampwidth(2)
        out.setframerate(44100)
        out.writeframes(np.repeat(tone, 2).tobytes())        # 1秒のステレオ
    pcm = load_pcm(path)
    assert pcm.dtype == np.int16 and pcm.size == RATE         # 48kHz・モノラルで1秒のまま
    assert 9000 < np.abs(pcm).max() <= 10000


def test_go2_sink_streams_and_upload_is_only_a_fallback():
    from integration.go2_stream import Go2StreamSink
    from integration.guide_voice import SINKS, make_sink
    from integration.obstacle_voice import Go2Sink
    assert isinstance(make_sink("go2"), Go2StreamSink)
    assert isinstance(make_sink("go2-upload"), Go2Sink)
    assert "go2" in SINKS and "go2-upload" in SINKS


def test_go2_stream_connect_retries_then_gives_up(monkeypatch):
    import asyncio
    import sys
    import types

    import pytest

    from integration import go2_stream

    fake_config = types.ModuleType("interaction.go2_voice.config")
    fake_config.load_settings = lambda: object()
    fake_conn = types.ModuleType("interaction.go2_voice.connection")
    fake_conn.open_robot = None
    monkeypatch.setitem(sys.modules, "interaction.go2_voice.config", fake_config)
    monkeypatch.setitem(sys.modules, "interaction.go2_voice.connection", fake_conn)
    monkeypatch.setattr(go2_stream, "CONNECT_RETRY_S", 0.0)

    calls = []

    async def flaky(self, open_robot, settings):
        calls.append(1)
        if len(calls) < go2_stream.CONNECT_ATTEMPTS:
            raise RuntimeError("signaling port closed")
        return self

    monkeypatch.setattr(go2_stream.Go2StreamSink, "_connect", flaky)
    sink = go2_stream.Go2StreamSink([])
    assert asyncio.run(sink.__aenter__()) is sink
    assert len(calls) == go2_stream.CONNECT_ATTEMPTS

    async def always_fail(self, open_robot, settings):
        raise RuntimeError("signaling port closed")

    monkeypatch.setattr(go2_stream.Go2StreamSink, "_connect", always_fail)
    with pytest.raises(RuntimeError):
        asyncio.run(go2_stream.Go2StreamSink([]).__aenter__())


def test_pc_speaker_tries_the_next_player_and_text_remains_without_any(monkeypatch, tmp_path):
    import asyncio

    from integration import obstacle_voice
    from integration.guide_voice import NullSink, pc_sink

    log = tmp_path / "played"
    monkeypatch.setattr(obstacle_voice.LocalSink, "PLAYERS", [["false"], ["touch"]])

    async def play_twice():
        sink = await pc_sink(RuntimeError("WebRTC"))
        await sink.play(log)
        assert log.exists() and sink.players == [["touch"]]   # 鳴らせなかった方法は、次からは試さない
        await sink.play(log)
    asyncio.run(play_twice())
    monkeypatch.setattr(obstacle_voice.LocalSink, "PLAYERS", [["no-such-player"]])
    assert isinstance(asyncio.run(pc_sink(RuntimeError("WebRTC"))), NullSink)
