import asyncio
import io
import math
import random
import unittest
import wave
from array import array
from collections import deque
from unittest.mock import patch

from interaction.LLM.browser import DemoSession, RequestError, page
from interaction.LLM.demo import DESTINATIONS
from interaction.LLM.dialogue import State
from interaction.LLM.test_dialogue import IGNORE, ScriptedClient, confirm, propose
from interaction.LLM.wake import SAMPLE_RATE, Heard, UtteranceSegmenter, WakeListener, WakeWord


def tone(seconds, amplitude=3000):
    samples = (round(amplitude * math.sin(2 * math.pi * 220 * n / SAMPLE_RATE)) for n in range(round(seconds * SAMPLE_RATE)))
    return array("h", samples).tobytes()


def silence(seconds):
    return bytes(round(seconds * SAMPLE_RATE) * 2)


def noise(seconds, amplitude, seed=0):
    source = random.Random(seed)
    return array("h", (round(source.uniform(-amplitude, amplitude)) for _ in range(round(seconds * SAMPLE_RATE)))).tobytes()


def duration(recording):
    with wave.open(io.BytesIO(recording)) as wav:
        assert (wav.getnchannels(), wav.getsampwidth(), wav.getframerate()) == (1, 2, SAMPLE_RATE)
        return wav.getnframes() / SAMPLE_RATE


UTTERANCE = tone(0.6) + silence(1.0)


class FakeHotword:
    """Stands in for the openWakeWord model: answers True for audio that holds a marked sample."""
    prompt, heard = "Hey Jarvis", "Hey Jarvis（0.90）"

    def __init__(self):
        self.resets = 0

    def says(self, text):
        return text.casefold() == "hey jarvis"

    def reset(self):
        self.resets += 1

    def feed(self, pcm):
        return b"\x39\x30" in pcm  # the sample 12345


class HotwordTests(unittest.IsolatedAsyncioTestCase):
    def test_the_model_spots_the_call_and_nothing_heard_asleep_is_transcribed(self):
        listener = WakeListener(hotword=FakeHotword())
        self.assertEqual(listener.prompt, "Hey Jarvis")
        # Loud speech that is not the call would become a wake candidate without the model.
        for offset in range(0, len(UTTERANCE), 3200):
            self.assertIsNone(listener.feed(UTTERANCE[offset:offset + 3200], "wake"))
        marked = silence(0.5) + (12345).to_bytes(2, "little") * 160
        self.assertEqual(listener.feed(marked, "wake").kind, "call")
        self.assertEqual(listener.hotword.resets, 1)
        # Awake, the stream is cut into utterances as before.
        heard = None
        for offset in range(0, len(UTTERANCE), 3200):
            heard = heard or listener.feed(UTTERANCE[offset:offset + 3200], "turn")
        self.assertEqual(heard.kind, "turn")
        self.assertIsNone(listener.feed(silence(0.1), "wake"))
        self.assertEqual(listener.hotword.resets, 2)

    async def test_a_spotted_call_opens_the_dialogue_without_transcription(self):
        client = HandsFreeClient(())
        session = DemoSession(DESTINATIONS, client, listener=WakeListener(hotword=FakeHotword()))
        reply = await session.hear(silence(0.5) + (12345).to_bytes(2, "little") * 160)
        self.assertTrue(reply["busy"])
        events = []
        for _ in range(20):
            await asyncio.sleep(0)
            events.extend(await session.get_events())
        self.assertIn({"type": "wake", "text": "Hey Jarvis（0.90）"}, events)
        self.assertEqual([event["type"] for event in events if event["type"] == "speech"], ["speech"])
        self.assertEqual(client.formats, [])
        self.assertTrue(session.listener.calls("hey jarvis") and session.listener.calls("ロボット"))


class WakeWordTests(unittest.TestCase):
    def test_a_call_at_the_start_of_the_utterance_wakes(self):
        wake_word = WakeWord()
        for transcript in (
            "ハロー、ロボット。", "ハローロボット", "ネイロボット", "おいロボット。", "こんにちは、ロボット。", "ねえ、ロボット聞こえる?",
            "Hello, Robot.", "Hey Robot", "你好,机器人", "Hey, GoTo.", "Hello, GoTu.",
            "ねえ、Go2", "ねぇ、ゴーツー。", "Go2！", "Ｇｏ２", "GO 2", "すみません、GO2聞こえますか?",
            "すみませんごうつう聞こえますか。", "Hello, go two.", "你好，Go2。", "ねえ、Go2、地点Bに行きたいです",
            "ロボット", "ロボット。", "ロボットさん", "Robot.", "Robotto", "Hey, roboto.", "机器人",
        ):
            with self.subTest(transcript):
                self.assertTrue(wake_word.matches(transcript))

    def test_other_speech_does_not_wake(self):
        wake_word = WakeWord()
        for transcript in (
            "", "ねえ", "こんにちは", "ハロー", "ロボットが動きました。", "ロボットです。", "ロボット工学", "今日はGo2の調子がいいね",
            "Go to", "Go to location B.", "Go 20 meters.", "Hello, robots are fun.", "Robots.", "I like the Go2 robot.",
            "机器人,你好", "ご視聴ありがとうございました。",
        ):
            with self.subTest(transcript):
                self.assertFalse(wake_word.matches(transcript))

    def test_configured_words_replace_the_built_in_calls(self):
        wake_word = WakeWord.from_setting(" ハチ , Hachi ")
        self.assertEqual(wake_word.prompt, "ハチ")
        self.assertTrue(wake_word.matches("ねえ、はち！"))
        self.assertTrue(wake_word.matches("Hey Hachi"))
        self.assertTrue(wake_word.matches("ハチ、聞こえる？"))
        self.assertFalse(wake_word.matches("ハロー、ロボット"))
        self.assertFalse(wake_word.matches("ねえ、Go2"))
        self.assertFalse(wake_word.matches("Hachiko"))
        self.assertFalse(wake_word.matches("ロボット"))
        self.assertEqual(WakeWord.from_setting("").prompt, "ロボット")
        with self.assertRaises(ValueError):
            WakeWord.from_setting("！？")


class SegmenterTests(unittest.TestCase):
    def test_returns_the_utterance_once_the_speaker_pauses(self):
        segmenter = UtteranceSegmenter()
        self.assertIsNone(segmenter.feed(silence(0.5) + tone(0.6)))
        self.assertTrue(segmenter.speaking)
        self.assertIsNone(segmenter.feed(silence(0.7)))
        recording = segmenter.feed(silence(0.2))
        self.assertFalse(segmenter.speaking)
        # The lead-in and a short tail stay so that quiet syllables at the edges survive.
        self.assertAlmostEqual(duration(recording), 0.3 + 0.6 + 0.2, delta=0.05)

    def test_chunk_boundaries_do_not_matter(self):
        stream = silence(0.3) + tone(0.5) + silence(0.3) + tone(0.4) + silence(1.0)
        whole = UtteranceSegmenter().feed(stream)
        pieces = UtteranceSegmenter()
        recordings = [pieces.feed(stream[start:start + 1002]) for start in range(0, len(stream), 1002)]
        self.assertEqual([recording for recording in recordings if recording], [whole])
        self.assertAlmostEqual(duration(whole), 0.3 + 1.2 + 0.2, delta=0.05)

    def test_clicks_are_ignored_and_long_speech_is_cut(self):
        segmenter = UtteranceSegmenter()
        self.assertIsNone(segmenter.feed(tone(0.1) + silence(1.5)))
        self.assertFalse(segmenter.speaking)
        recording = segmenter.feed(tone(4), max_seconds=2)
        self.assertAlmostEqual(duration(recording), 2, delta=0.05)
        self.assertFalse(segmenter.speaking)

    def test_steady_noise_stops_counting_as_speech(self):
        segmenter = UtteranceSegmenter()
        hum = noise(60, 1000)
        second = SAMPLE_RATE * 2
        heard = [bool(segmenter.feed(hum[start:start + second], max_seconds=5)) for start in range(0, len(hum), second)]
        self.assertTrue(any(heard[:20]))
        self.assertFalse(any(heard[30:]))
        # Speech well above the noise still gets through.
        segmenter.reset()
        self.assertIsNotNone(segmenter.feed(tone(0.6, 12000) + noise(1.0, 1000, seed=1)))


class ListenerTests(unittest.TestCase):
    def test_routes_utterances_by_what_the_robot_awaits(self):
        listener = WakeListener()
        self.assertIsNone(listener.feed(UTTERANCE, None))
        heard = listener.feed(silence(0.3) + UTTERANCE, "wake")
        self.assertEqual(heard.kind, "wake")
        self.assertGreater(duration(heard.audio), 0.6)
        self.assertEqual(listener.feed(silence(0.3) + UTTERANCE, "turn").kind, "turn")

    def test_speech_begun_while_deaf_is_not_a_reply(self):
        listener = WakeListener()
        self.assertIsNone(listener.feed(tone(0.4), "wake"))
        self.assertTrue(listener.speaking)
        self.assertIsNone(listener.feed(tone(0.2), None))
        self.assertFalse(listener.speaking)
        # The robot's own voice may still ring for a moment after it stops speaking.
        self.assertIsNone(listener.feed(tone(0.25) + silence(1.5), "turn"))

    def test_a_reply_begun_just_before_listening_keeps_its_first_word(self):
        def reply(before, after, mode="turn"):
            listener = WakeListener(recover=0.9)
            self.assertIsNone(listener.feed(before, None))
            return listener.feed(after, mode)
        # The robot's voice ends, a pause, then a short 「はい」 that is over before the robot starts to listen.
        heard = reply(tone(1.0) + silence(0.2) + tone(0.3), silence(1.8))
        self.assertEqual(heard.kind, "turn")
        self.assertAlmostEqual(duration(heard.audio), 0.2 + 0.3 + 0.2, delta=0.1)
        # A long reply that runs on into the listening time arrives whole.
        heard = reply(tone(1.0) + silence(0.2) + tone(0.3), tone(1.1) + silence(1.0))
        self.assertAlmostEqual(duration(heard.audio), 0.2 + 1.4 + 0.2, delta=0.1)
        # The robot's own voice, still ringing when listening starts, is not a reply.
        self.assertIsNone(reply(tone(1.5), tone(0.25) + silence(1.5)))
        # Nor is anything kept for the wake word.
        self.assertIsNone(reply(silence(0.3) + tone(0.5), silence(2.0), "wake"))

    def test_a_silent_turn_times_out_but_standby_does_not(self):
        listener = WakeListener(idle_timeout=3)
        for _ in range(10):
            self.assertIsNone(listener.feed(silence(1), "wake"))
        results = [listener.feed(silence(0.5), "turn") for _ in range(8)]
        self.assertEqual([result for result in results if result], [Heard("idle")])
        self.assertEqual(results.index(Heard("idle")), 6)


    def test_ignored_turns_do_not_restart_the_idle_timeout(self):
        listener = WakeListener(idle_timeout=5)
        chatter = silence(0.3) + tone(1.0) + silence(1.0)

        def seconds_until_idle(after_chatter):
            for _ in range(2):
                self.assertEqual(listener.feed(chatter, "turn").kind, "turn")
                listener.feed(silence(0.2), None)
                after_chatter()
            for elapsed in range(1, 12):
                if listener.feed(silence(0.5), "turn"):
                    return elapsed * 0.5
            self.fail("Expected the idle timeout")

        self.assertEqual(seconds_until_idle(lambda: None), 5.5)
        listener.feed(silence(0.2), None)
        # Two ignored utterances, lead-in included, have already used up about half of the five seconds.
        self.assertEqual(seconds_until_idle(listener.ignored), 2.5)


class HandsFreeClient(ScriptedClient):
    def __init__(self, transcripts, *responses):
        super().__init__(*responses)
        self.transcripts = deque(transcripts)
        self.formats = []

    async def transcribe(self, recording, audio_format):
        self.formats.append(audio_format)
        duration(recording)
        return self.transcripts.popleft()


class HandsFreeDemoTests(unittest.IsolatedAsyncioTestCase):
    async def settle(self, session):
        if session.operation is not None:
            await asyncio.wait_for(session.operation, 1)
        return await session.get_events()

    async def say(self, session, audio=silence(0.3) + UTTERANCE):
        """Speak one utterance into the open microphone and return the events up to Go2's reply."""
        await session.hear(audio)
        events = []
        for _ in range(20):
            await asyncio.sleep(0)
            events.extend(await session.get_events())
            for event in events:
                if event["type"] == "speech":
                    return event, events
        self.fail("Expected a speech event")

    async def play(self, session, speech):
        await session.played(speech["id"], True)
        return await self.settle(session)

    async def test_wake_word_starts_the_dialogue_and_turns_need_no_buttons(self):
        client = HandsFreeClient(
            ("今日はいい天気ですね", "ハロー、ロボット。", "Bに行きたい", "はい、お願いします"),
            propose("B"), confirm,
        )
        session = DemoSession(DESTINATIONS, client, listener=WakeListener())
        self.assertEqual(await session.get_events(), [{"type": "state", "state": "standby"}])

        self.assertEqual(await session.hear(silence(0.3) + tone(0.4)), {"ok": True, "speech": True, "busy": False})
        self.assertEqual(await session.hear(silence(1.0)), {"ok": True, "speech": False, "busy": True})
        self.assertEqual(await self.settle(session), [
            {"type": "state", "state": "checking"},
            {"type": "heard", "text": "今日はいい天気ですね"},
            {"type": "state", "state": "standby"},
            {"type": "ready"},
        ])
        self.assertIsNone(session.dialogue)

        greeting, events = await self.say(session)
        self.assertIn({"type": "wake", "text": "ハロー、ロボット。"}, events)
        self.assertIn("地点Aと、地点B", greeting["text"])
        # Speech during Go2's own announcement is not a turn.
        await session.hear(silence(0.3) + UTTERANCE)
        self.assertEqual(len(client.transcripts), 2)
        self.assertEqual((await self.play(session, greeting))[-2], {"type": "state", "state": "choose"})

        proposal, events = await self.say(session)
        self.assertIn({"type": "transcript", "text": "Bに行きたい"}, events)
        self.assertEqual(proposal["text"], "地点Bへご案内してもよろしいですか？")
        await self.play(session, proposal)
        self.assertEqual(session.dialogue.state, State.CONFIRM)

        with patch("interaction.LLM.browser.GUIDANCE_CUES", ()):
            receipt, events = await self.say(session)
            self.assertEqual([event["destination"]["id"] for event in events if event["type"] == "destination"], ["B"])
            self.assertEqual((await self.play(session, receipt))[-2], {"type": "state", "state": "standby"})
        self.assertEqual(client.formats, ["wav"] * 4)

        # After the handoff Go2 is asleep again: ordinary speech is only checked for the wake word.
        client.transcripts.append("はい、お願いします")
        await session.hear(silence(0.3) + UTTERANCE)
        events = await self.settle(session)
        self.assertIn({"type": "heard", "text": "はい、お願いします"}, events)
        self.assertFalse(any(event["type"] in {"destination", "speech"} for event in events))

    async def test_go2_falls_asleep_when_nobody_replies(self):
        client = HandsFreeClient(("Hey, Go2", "ねえ、Go2"))
        session = DemoSession(DESTINATIONS, client, listener=WakeListener(idle_timeout=2))
        await self.play(session, (await self.say(session))[0])
        self.assertEqual(session.dialogue.state, State.CHOOSE)

        for _ in range(3):
            await session.hear(silence(1))
        farewell, _ = await self.say(session)
        self.assertEqual(farewell["text"], "ご用のときは、また呼んでください。")
        self.assertEqual((await self.play(session, farewell))[-2], {"type": "state", "state": "standby"})
        self.assertIsNone(session.dialogue)
        self.assertEqual(len(client.transcripts), 1)

        greeting, events = await self.say(session)
        self.assertIn({"type": "wake", "text": "ねえ、Go2"}, events)
        self.assertIn("こんにちは、Go2です。", greeting["text"])

    async def test_go2_stays_silent_for_talk_among_other_people_and_still_falls_asleep(self):
        client = HandsFreeClient(
            ("ハロー、ロボット", "Bに行きたい", "昨日のレポート、もう出した？", "はい、お願いします"),
            propose("B"), IGNORE, confirm,
        )
        session = DemoSession(DESTINATIONS, client, listener=WakeListener(idle_timeout=4))
        await self.play(session, (await self.say(session))[0])
        await self.play(session, (await self.say(session))[0])
        self.assertEqual(session.dialogue.state, State.CONFIRM)

        await session.hear(silence(0.3) + UTTERANCE)
        events = await self.settle(session)
        self.assertEqual([event["type"] for event in events], ["state", "transcript", "ignored", "state", "ready"])
        self.assertEqual(events[-2], {"type": "state", "state": "confirm"})
        with patch("interaction.LLM.browser.GUIDANCE_CUES", ()):
            receipt, events = await self.say(session)
            self.assertEqual([event["destination"]["id"] for event in events if event["type"] == "destination"], ["B"])
            await self.play(session, receipt)

        # Awake again: chatter alone must not keep Go2 awake forever.
        client.transcripts.extend(["ハロー、ロボット", "お昼どうする？", "それでさ、昨日ね", "あとで電話するね"])
        client.responses.extend([IGNORE, IGNORE, IGNORE])
        await self.play(session, (await self.say(session))[0])
        for _ in range(3):
            await session.hear(silence(0.3) + UTTERANCE)
            self.assertEqual([event["type"] for event in await self.settle(session)][1:3], ["transcript", "ignored"])
        # Had the chatter restarted the four-second timeout, two more seconds of silence would not end it.
        farewell, _ = await self.say(session, silence(2))
        self.assertEqual(farewell["text"], "ご用のときは、また呼んでください。")

    async def test_reset_puts_go2_back_to_sleep(self):
        client = HandsFreeClient(("ハロー、ロボット", "Bに行きたい", "はい"), propose("B"))
        session = DemoSession(DESTINATIONS, client, listener=WakeListener())
        await self.play(session, (await self.say(session))[0])
        await self.say(session)
        await session.reset()
        self.assertEqual(await session.get_events(), [{"type": "reset"}])
        self.assertEqual(await session.get_events(), [{"type": "state", "state": "standby"}])
        # Asleep again: a bare "yes" is only checked for the wake word and confirms nothing.
        await session.hear(silence(0.3) + UTTERANCE)
        events = await self.settle(session)
        self.assertIn({"type": "heard", "text": "はい"}, events)
        self.assertIsNone(session.dialogue)

    async def test_failed_wake_check_keeps_listening(self):
        class OfflineClient(HandsFreeClient):
            async def transcribe(self, recording, audio_format):
                if not self.transcripts:
                    raise RuntimeError("OpenRouter audio/transcriptions timed out or was unreachable.")
                return await super().transcribe(recording, audio_format)

        session = DemoSession(DESTINATIONS, OfflineClient(()), listener=WakeListener())
        await session.hear(silence(0.3) + UTTERANCE)
        events = await self.settle(session)
        self.assertEqual([event["type"] for event in events], ["state", "error", "state", "ready"])
        self.assertEqual(events[-2], {"type": "state", "state": "standby"})
        session.client.transcripts.append("ねえ、Go2")
        _, events = await self.say(session)
        self.assertIn({"type": "wake", "text": "ねえ、Go2"}, events)

    async def test_microphone_stream_needs_the_wake_word_mode(self):
        with self.assertRaises(RequestError):
            await DemoSession(DESTINATIONS, ScriptedClient()).hear(UTTERANCE)

    async def test_typed_text_stands_in_for_speech(self):
        session = DemoSession(DESTINATIONS, HandsFreeClient((), propose("B"), confirm), listener=WakeListener())
        # Asleep, typed text is checked for the wake word like anything else Go2 hears.
        await session.type("Bに行きたい")
        self.assertIn({"type": "heard", "text": "Bに行きたい"}, await self.settle(session))
        self.assertIsNone(session.dialogue)
        with self.assertRaises(RequestError):
            await session.type("   ")

        await session.type("ハロー、ロボット")
        with self.assertRaises(RequestError):
            await session.type("Bに行きたい")  # Go2 is still greeting
        greeting, events = await self.say(session, b"")
        self.assertIn({"type": "wake", "text": "ハロー、ロボット"}, events)
        await self.play(session, greeting)

        await session.type("Bに行きたい")
        proposal, events = await self.say(session, b"")
        self.assertEqual(events[:2], [
            {"type": "state", "state": "processing"}, {"type": "transcript", "text": "Bに行きたい"},
        ])
        await self.play(session, proposal)
        with patch("interaction.LLM.browser.GUIDANCE_CUES", ()):
            await session.type("はい")
            receipt, events = await self.say(session, b"")
            self.assertEqual([event["destination"]["id"] for event in events if event["type"] == "destination"], ["B"])
            await self.play(session, receipt)
        self.assertEqual(session.dialogue.state, State.COMPLETE)
        self.assertEqual(session.client.formats, [])  # nothing was sent for transcription

    async def test_speaker_alone_keeps_the_pc_microphone(self):
        class Speaker:
            played = 0

            async def play(self, audio):
                self.played += 1

        speaker = Speaker()
        session = DemoSession(
            DESTINATIONS, HandsFreeClient(("ハロー、ロボット",)), listener=WakeListener(), speaker=speaker,
        )
        greeting, _ = await self.say(session)
        self.assertNotIn("id", greeting)  # nothing for the page to play
        await self.settle(session)
        self.assertEqual((speaker.played, session.dialogue.state), (1, State.CHOOSE))

    def test_page_settings_are_written_into_the_page(self):
        html = page(wake='ハロー、"ロボット"', speaker="go2", navigation="plan").decode()
        self.assertIn('data-wake="ハロー、&quot;ロボット&quot;" data-speaker="go2" data-navigation="plan"', html)
        self.assertIn('data-audio="pc" data-wake="" data-speaker="" data-navigation=""', page().decode())
        with self.assertRaises(ValueError):
            page(color="red")


if __name__ == "__main__":
    unittest.main()
