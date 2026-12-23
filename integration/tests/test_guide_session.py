"""音声対話とナビゲーションの受け渡し、走行中の案内の読み上げの確認（ROS・実機・ネットワーク不要）。"""

import asyncio
import io
import json
import time
import wave

import pytest

from integration import guide_session
from integration.guide_session import GuideSession, Places, SpeechCache, fixed_phrases, load_places
from interaction.LLM.browser import RequestError
from interaction.LLM.dialogue import Destination, State
from interaction.LLM.speech import MESSAGES
from interaction.LLM.test_dialogue import ScriptedClient, answer, confirm, context, propose
from interaction.LLM.wake import WakeListener

PLACES = Places((Destination("toilet", "トイレ", ("お手洗い",), x=4.75, y=11.25),), {"toilet": "J23"}, ("ja",))


class FakeLink:
    """ナビゲーションの代わり。sendのたびにreply(session, request_id)で返事を返す。"""

    def __init__(self, reply=None, listening=True):
        self.reply, self.listening = reply, listening
        self.sent, self.cancels, self.session, self.up = [], 0, None, True

    def send(self, mat, request_id):
        if not self.listening:
            return False
        self.sent.append((mat, request_id))
        if self.reply is not None:
            asyncio.get_running_loop().call_soon(self.reply, self.session, request_id)
        return True

    def cancel(self):
        self.cancels += 1

    def online(self):
        return self.up

    def publish_voice_status(self):
        pass


class FakeSpeaker:
    def __init__(self):
        self.played = []

    def check(self):
        pass

    async def play(self, audio):
        self.played.append("speech")
        await asyncio.sleep(0)

    async def play_clip(self, path):
        self.played.append(path.stem.removeprefix("go2guide_nav_").removesuffix("_ja"))
        await asyncio.sleep(0)


def planning(session, request_id):
    session.on_status({"state": "planning", "request_id": request_id})


def make(*responses, reply=planning, listening=True):
    link, speaker = FakeLink(reply, listening), FakeSpeaker()
    session = GuideSession(PLACES, ScriptedClient(*responses), link, speaker=speaker,
                           listener=WakeListener(), sink="go2")
    link.session = session
    return session, link, speaker


async def until(condition, timeout=3.0):
    end = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < end, "timed out"
        await asyncio.sleep(0.01)


async def settle(session):
    await asyncio.wait_for(session.operation, 3)
    return await session.get_events()


async def choose_toilet(session):
    """呼びかけてから行き先を伝え、確認の質問を聞くところまで進める。"""
    await session.type("ハロー、ロボット")
    events = await settle(session)
    assert any(event["type"] == "wake" for event in events)
    await session.type("トイレに行きたい")
    events = await settle(session)
    assert [event["text"] for event in events if event["type"] == "speech"] == ["トイレへご案内してもよろしいですか？"]
    assert session.dialogue.state == State.CONFIRM


def run(scenario):
    async def with_announcer():
        session, check = await scenario()
        announcer = asyncio.ensure_future(session.announce())
        try:
            await check()
        finally:
            announcer.cancel()
            await asyncio.gather(announcer, return_exceptions=True)
    asyncio.run(with_announcer())


def test_confirmed_place_goes_to_its_mat_and_guidance_is_spoken_until_arrival():
    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm)

        async def check():
            await choose_toilet(session)
            await session.type("はい、お願いします")
            await until(lambda: session.guidance_state == "guiding")
            (mat, request_id), = link.sent
            assert mat == "J23" and request_id.startswith("dialogue-")
            events = await session.get_events()
            sent, = [event for event in events if event["type"] == "destination"]
            assert (sent["target"], sent["destination"]["name"], sent["destination"]["x"]) == ("J23", "トイレ", 4.75)
            assert "トイレへの案内を依頼しました。" in [e["text"] for e in events if e["type"] == "speech"]
            # 案内中はマイクを聞かず、テキストの発話も受け付けない。
            assert session._listening_for() is None
            with pytest.raises(RequestError):
                await session.type("もう一度")

            session.on_status({"state": "navigating", "request_id": request_id})
            session.on_announcement({"key": "start", "priority": 1})
            await until(lambda: speaker.played[-1] == "start")
            # 別の指示（端末から入力した目的地など）の状態では、案内を終えない。
            session.on_status({"state": "arrived", "request_id": "console-1"})
            await asyncio.sleep(0.05)
            assert session.guidance_state == "guiding"

            session.on_status({"state": "arrived", "request_id": request_id})
            session.on_announcement({"key": "arrived", "priority": 2})
            events = await settle(session)
            assert speaker.played == ["speech", "speech", "speech", "start", "arrived"]
            assert {"type": "state", "state": "standby"} in events
            assert [e["text"] for e in events if e["type"] == "speech"][-1] == "目的地に到着しました。"
            status = session.voice_status()
            assert (status["played_count"], status["last_played"], status["playing"]) == (2, "arrived", None)
            assert session._trip is None and link.cancels == 0
        return session, check
    run(scenario)


def test_plan_only_run_returns_to_standby_after_the_plan():
    def plan(session, request_id):
        for state in ("planning", "planned", "plan_complete"):
            session.on_status({"state": state, "request_id": request_id, "path_length_m": 7.25})

    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm, reply=plan)

        async def check():
            await choose_toilet(session)
            await session.type("はい")
            events = await settle(session)
            shown = [event["text"] for event in events if event["type"] == "navigation"]
            assert shown[1] == "経路を計算しました（約7.2 m）" and "計画のみ" in shown[-1]
            assert session._state() == "standby" and speaker.played == ["speech"] * 3
        return session, check
    run(scenario)


def test_refusal_is_reported_by_the_dialogue_and_not_twice():
    def refuse(session, request_id):
        # 断る場合、request_idは前回の指示のままで、断った指示はrejected_request_idに入る。
        session.on_status({"state": "rejected", "request_id": "console-old", "rejected_request_id": request_id,
                           "reason": "Nav2の経路計画アクションが起動していません"})
        session.on_announcement({"key": "start_failed", "priority": 2})

    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm, reply=refuse)

        async def check():
            await choose_toilet(session)
            await session.type("はい")
            events = await settle(session)
            assert [e["text"] for e in events if e["type"] == "speech"] == [MESSAGES["ja"]["rejected"]]
            assert session.dialogue.state == State.CHOOSE and session._trip is None
            await asyncio.sleep(0.6)
            assert "start_failed" not in speaker.played and not session._pending
        return session, check
    run(scenario)


def test_nothing_is_sent_when_navigation_is_not_running():
    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm, listening=False)

        async def check():
            await choose_toilet(session)
            await session.type("はい")
            events = await settle(session)
            assert link.sent == [] and session.dialogue.state == State.CHOOSE
            assert {"type": "navigation", "state": "offline", "text": "ナビゲーションが起動していません"} in events
        return session, check
    run(scenario)


def test_request_without_reply_is_canceled_and_go2_returns_to_standby(monkeypatch):
    monkeypatch.setattr(guide_session, "REPLY_TIMEOUT", 0.05)

    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm, reply=None)

        async def check():
            await choose_toilet(session)
            await session.type("はい")
            events = await settle(session)
            assert link.cancels == 1 and len(link.sent) == 1
            assert [e["text"] for e in events if e["type"] == "speech"] == [MESSAGES["ja"]["unknown"]]
            assert session.dialogue is None and session._state() == "standby"
        return session, check
    run(scenario)


def test_reset_while_guiding_cancels_the_navigation():
    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm)

        async def check():
            await choose_toilet(session)
            await session.type("はい")
            await until(lambda: session.guidance_state == "guiding")
            await session.reset()
            assert link.cancels == 1 and session._trip is None and session._state() == "standby"
            # 走行側が読み上げる中止の案内は、待機中でも再生する。
            session.on_announcement({"key": "stopped", "priority": 2})
            await until(lambda: speaker.played[-1] == "stopped")
        return session, check
    run(scenario)


def test_announcements_wait_while_go2_is_in_a_conversation():
    async def scenario():
        session, link, speaker = make(answer("こんにちは。"))

        async def check():
            session.on_announcement({"key": "straight", "priority": 0})
            await until(lambda: speaker.played == ["straight"])  # 待機中（端末から入力した目的地の案内）
            await session.type("ハロー、ロボット")
            await settle(session)
            session.on_announcement({"key": "left", "priority": 0})
            assert session._listening_for() == "turn"  # 読めない案内のために、利用者の声を聞き逃さない
            await asyncio.sleep(0.6)
            assert speaker.played == ["straight", "speech"]
            await session.reset()
            assert session._listening_for() is None  # 待機に戻ると読み上げるので、その間は聞かない
            await until(lambda: speaker.played[-1] == "left")
            await until(lambda: session._listening_for() == "wake")
        return session, check
    run(scenario)


def test_guidance_ends_when_navigation_disappears(monkeypatch):
    monkeypatch.setattr(guide_session, "WATCH_PERIOD", 0.01)

    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm)

        async def check():
            watcher = asyncio.ensure_future(session.watch())
            try:
                await choose_toilet(session)
                await session.type("はい")
                await until(lambda: session.guidance_state == "guiding")
                await asyncio.sleep(0.1)
                assert session.guidance_state == "guiding"  # ナビゲーションが動いている間は続ける
                link.up = False
                events = await settle(session)
                assert session._state() == "standby"
                assert any(event.get("state") == "offline" for event in events)
            finally:
                watcher.cancel()
                await asyncio.gather(watcher, return_exceptions=True)
        return session, check
    run(scenario)


def test_go2_does_not_answer_its_own_voice():
    async def scenario():
        session, link, _ = make(propose("toilet"), confirm)

        async def check():
            await choose_toilet(session)
            # 再生が遅れたGo2の声をマイクが拾った：確認の質問そのもの、文の後半、Whisperが付け足した文つき。
            for echo in ("トイレへご案内してもよろしいですか?", "ご案内してもよろしいですか",
                         "ありがとうございました。トイレへご案内してもよろしいですか?"):
                await session.type(echo)
                events = await settle(session)
                assert not [event for event in events if event["type"] in ("speech", "transcript")], echo
                assert session.dialogue.state == State.CONFIRM and not link.sent
            # 短い返事は、Go2の文に含まれる言葉でも利用者の声として扱う。
            assert not session._echo("トイレ") and not session._echo("はい、お願いします")
            await session.type("はい")
            await until(lambda: link.sent)
            assert link.sent[0][0] == "J23"
        return session, check
    run(scenario)


def test_lost_go2_speaker_falls_back_to_the_page_and_the_dialogue_goes_on():
    async def scenario():
        session, link, speaker = make(propose("toilet"), confirm)

        async def lost(*_):
            raise RuntimeError("Go2とのWebRTC接続が切れました（failed）")
        speaker.play = speaker.play_clip = lost
        heard = []

        async def page():   # 開いている画面：イベントを受け取り、届いた音声を再生し終えたと返す
            while True:
                for event in await session.get_events():
                    if event["type"] == "speech" and "id" in event:
                        heard.append(event["text"])
                        await session.played(event["id"], True)
                await asyncio.sleep(0.01)

        async def check():
            browser = asyncio.ensure_future(page())
            try:
                for text in ("ハロー、ロボット", "トイレに行きたい", "はい"):
                    await until(lambda: not session._busy())
                    await session.type(text)
                await until(lambda: link.sent)
                session.on_announcement({"key": "arrived", "priority": 100})
                session.on_status({"state": "arrived", "request_id": link.sent[0][1]})
                await until(lambda: any("到着" in text for text in heard))
            finally:
                browser.cancel()
                await asyncio.gather(browser, return_exceptions=True)
            assert "トイレへご案内してもよろしいですか？" in heard
            assert session.voice_status()["sink"] == "local" and "WebRTC" in session.voice_status()["error"]
        return session, check
    run(scenario)


def test_noise_phrases_and_sound_tags_are_removed_from_transcripts():
    from integration.guide_session import clean_transcript
    assert clean_transcript("ご清聴ありがとうございます。") == "" and clean_transcript("ありがとうございました") == ""
    assert clean_transcript("(拍手)") == "" and clean_transcript("［音楽］はい、お願いします") == "はい、お願いします"
    assert clean_transcript("トイレに行きたいです、ありがとうございます") == "トイレに行きたいです、ありがとうございます"


def test_go2_answers_in_japanese_only():
    async def scenario():
        session, link, speaker = make(answer("こんにちは。"))

        async def check():
            await session.type("你好，机器人")
            await settle(session)
            await session.type("你好，你能带我去哪里？")
            await settle(session)
            client = session.client
            assert context(client.messages[-1])["response_language"] == "ja"
            assert set(client.speech_languages) == {"ja"}
        return session, check
    run(scenario)


def test_places_file_maps_the_toilet_to_mat_j23():
    places = load_places()
    toilet, = [place for place in places.destinations if place.id == "toilet"]
    assert (toilet.name, places.mats["toilet"], toilet.x, toilet.y) == ("トイレ", "J23", 4.75, 11.25)
    assert places.languages == ("ja",)


@pytest.mark.parametrize("entry, message", [
    ({"id": "x", "name": "外", "mat": "A01"}, "未登録"),          # 外周のマットは目的地にできない
    ({"id": "", "name": "名前なし", "mat": "J23"}, "idとname"),
])
def test_places_file_rejects_unusable_entries(tmp_path, entry, message):
    path = tmp_path / "places.json"
    path.write_text(json.dumps({"places": [entry]}, ensure_ascii=False), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_places(path)


def test_fixed_phrases_and_speech_cache():
    texts = fixed_phrases(PLACES.destinations, "ja")
    assert "こんにちは、Go2です。ご案内できるのは、トイレです。どこへ行きましょうか？" in texts
    assert "トイレへご案内してもよろしいですか？" in texts and "トイレへの案内を依頼しました。" in texts

    async def scenario():
        client = ScriptedClient()
        cache = SpeechCache(client)
        assert await cache.warm(texts[:3], "ja") == 3
        await cache.synthesize(texts[0], language="ja")
        assert client.speech_inputs == texts[:3]  # 2回目は作り直さない
    asyncio.run(scenario())


def test_tts_audio_is_decoded_to_48k_mono():
    from integration.go2_stream import decode_audio
    source = io.BytesIO()
    with wave.open(source, "wb") as out:
        out.setparams((2, 2, 16000, 0, "NONE", "not compressed"))
        out.writeframes(b"\x10\x00\x10\x00" * 8000)  # 0.5秒・ステレオ
    samples = decode_audio(source.getvalue())
    assert samples.dtype.name == "int16" and abs(samples.size - 24000) < 500
    with pytest.raises(ValueError):
        decode_audio(b"not audio")
