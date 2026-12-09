import asyncio
import json
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch

from interaction.LLM.browser import GUIDANCE_CUES, GUIDANCE_TRANSLATIONS, DemoSession, RequestError, _spoken_text
from interaction.LLM.demo import DESTINATIONS
from interaction.LLM.dialogue import MAX_MODEL_CALLS, Dialogue, State


def context(messages):
    return json.loads(messages[0]["content"].rsplit("# 実行時データ\n\n", 1)[-1])


def answer(text):
    return {"role": "assistant", "content": text}


def call(name, **arguments):
    return {"id": f"call_{name}", "type": "function", "function": {
        "name": name, "arguments": json.dumps(arguments, ensure_ascii=False),
    }}


def request_tools(*calls):
    return {"role": "assistant", "tool_calls": list(calls)}


def propose(destination_id):
    return request_tools(call("propose_destination", destination_id=destination_id))


def confirm(messages):
    active = context(messages)["active_confirmation"]
    return request_tools(call("confirm_destination", proposal_id=active["proposal_id"]))


class ScriptedClient:
    def __init__(self, *responses):
        self.responses = deque(responses)
        self.messages = []
        self.speech_inputs = []
        self.speech_languages = []

    async def chat(self, messages, tools):
        self.messages.append(messages)
        reply = self.responses.popleft()
        return reply(messages) if callable(reply) else reply

    async def transcribe(self, recording, audio_format):
        return recording.decode()

    async def synthesize(self, text, *, language="ja"):
        self.speech_inputs.append(text)
        self.speech_languages.append(language)
        return b"demo audio"


class DemoTests(unittest.IsolatedAsyncioTestCase):
    async def wait_for_speech(self, session):
        events = []
        for _ in range(20):
            await asyncio.sleep(0)
            events.extend(await session.get_events())
            for event in events:
                if event["type"] == "speech":
                    return event, events
        self.fail("Expected a speech event")

    async def play(self, session, speech, *, ok=True):
        await session.played(speech["id"], ok)
        await asyncio.wait_for(session.operation, 1)
        await session.get_events()

    async def test_follows_history_and_delivers_one_confirmed_coordinate(self):
        client = ScriptedClient(
            answer("こんにちは。Go2です。"),
            request_tools(call("list_destinations")),
            answer("地点Aと地点Bから選べます。"),
            propose("ビーの地点"),
            answer("二つ目ですね。地点Bへご案内してもよろしいですか？"),
            confirm,
        )
        session = DemoSession(DESTINATIONS, client)
        await session.start()
        opening, _ = await self.wait_for_speech(session)
        self.assertIn("地点Aと、地点B", opening["text"])
        self.assertEqual(
            client.speech_inputs[-1],
            "こんにちは、ゴーツーです。ご案内できるのは、エーの地点と、ビーの地点です。どこへ行きましょうか？",
        )
        await self.play(session, opening)
        for text in ("こんにちは", "どこに行けるの？"):
            await session.turn(text.encode(), "audio/webm")
            await self.play(session, (await self.wait_for_speech(session))[0])

        await session.turn("じゃあ、二つ目で".encode(), "audio/webm")
        proposal, events = await self.wait_for_speech(session)
        self.assertEqual(proposal["text"], "地点Bへご案内してもよろしいですか？")
        self.assertIn("ビーの地点へご案内してもよろしいですか？", client.speech_inputs[-1])
        self.assertFalse(any(event["type"] == "destination" for event in events))
        self.assertEqual(session.dialogue.state, State.SPEAKING)
        with self.assertRaises(RequestError):
            await session.turn("はい".encode(), "audio/webm")
        await self.play(session, proposal)

        raw_confirmation = "ご視聴ありがとうございました。はい、よろしくお願いします。"
        await session.turn(raw_confirmation.encode(), "audio/webm")
        receipt, events = await self.wait_for_speech(session)
        self.assertIn({"type": "transcript", "text": raw_confirmation}, events)
        self.assertEqual(client.messages[-1][-1]["content"], "はい、よろしくお願いします。")
        destinations = [event["destination"] for event in events if event["type"] == "destination"]
        self.assertEqual([(place["id"], place["x"]) for place in destinations], [("B", 2.0)])
        with patch("interaction.LLM.browser.GUIDANCE_CUES", [(0, text) for _, text in GUIDANCE_CUES]):
            await session.played(receipt["id"], True)
            for _, expected in GUIDANCE_CUES:
                cue, events = await self.wait_for_speech(session)
                self.assertEqual(cue["text"], expected)
                self.assertTrue(any(event.get("state") == "guiding" for event in events))
                self.assertFalse(any(event["type"] in {"destination", "ready"} for event in events))
                with self.assertRaises(RequestError):
                    await session.start()
                await asyncio.sleep(0)
                self.assertFalse(await session.get_events())
                await session.played(cue["id"], True)
            await asyncio.wait_for(session.operation, 1)
        self.assertEqual(session.dialogue.state, State.COMPLETE)
        self.assertEqual(await session.get_events(), [{"type": "state", "state": "complete"}, {"type": "ready"}])
        with self.assertRaises(RequestError):
            await session.turn("はい".encode(), "audio/webm")

        prior_messages = client.messages[3]
        self.assertIn(answer("地点Aと地点Bから選べます。"), prior_messages)
        tool_result = next(item for item in prior_messages if item["role"] == "tool")
        self.assertEqual(tool_result["tool_call_id"], "call_list_destinations")
        self.assertEqual([item["id"] for item in json.loads(tool_result["content"])["destinations"]], ["A", "B"])
        self.assertIsNone(context(client.messages[4])["active_confirmation"])
        self.assertEqual(context(client.messages[5])["active_confirmation"]["destination_id"], "B")

    async def test_failed_guidance_playback_ends_the_demo_without_an_arrival_announcement(self):
        client = ScriptedClient(propose("A"), answer("わかりました。"), confirm)
        session = DemoSession(DESTINATIONS, client)
        await session.start()
        await self.play(session, (await self.wait_for_speech(session))[0])
        await session.turn("Aに行きたい".encode(), "audio/webm")
        await self.play(session, (await self.wait_for_speech(session))[0])
        await session.turn("はい".encode(), "audio/webm")
        receipt, _ = await self.wait_for_speech(session)
        with patch("interaction.LLM.browser.GUIDANCE_CUES", [(0, text) for _, text in GUIDANCE_CUES]):
            await session.played(receipt["id"], True)
            first, _ = await self.wait_for_speech(session)
            self.assertEqual(first["text"], GUIDANCE_CUES[0][1])
            await session.played(first["id"], False)
            await asyncio.wait_for(session.operation, 1)
        events = await session.get_events()
        self.assertEqual([event["type"] for event in events], ["error", "state", "ready"])
        self.assertEqual(events[1]["state"], "guidance_failed")

    async def test_recording_received_in_time_stays_valid_during_slow_cloud_processing(self):
        clock = SimpleNamespace(now=0)
        clock.monotonic = lambda: clock.now

        def delayed_confirmation(messages):
            clock.now = 60
            return confirm(messages)

        class SlowTranscription(ScriptedClient):
            async def transcribe(self, recording, audio_format):
                if recording == "はい、お願いします。".encode():
                    clock.now = 35
                return await super().transcribe(recording, audio_format)

        client = SlowTranscription(propose("B"), answer("わかりました。"), delayed_confirmation)
        session = DemoSession(DESTINATIONS, client)
        with (
            patch("interaction.LLM.browser.time", clock),
            patch("interaction.LLM.dialogue.time", clock),
            patch("interaction.LLM.browser.GUIDANCE_CUES", ()),
        ):
            await session.start()
            await self.play(session, (await self.wait_for_speech(session))[0])
            await session.turn("我想去地点B。".encode(), "audio/webm")
            await self.play(session, (await self.wait_for_speech(session))[0])
            clock.now = 29
            await session.turn("はい、お願いします。".encode(), "audio/webm")
            receipt, events = await self.wait_for_speech(session)
            self.assertEqual([event["destination"]["id"] for event in events if event["type"] == "destination"], ["B"])
            await self.play(session, receipt)
        self.assertEqual(session.dialogue.state, State.COMPLETE)

    def test_tts_readings_only_replace_complete_labels(self):
        self.assertEqual(
            _spoken_text("地点 Ａ、Ｂ地点、Bです。LABとB12、地点Cもあります。", "ja"),
            "エーの地点、ビーの地点、ビーです。LABとB12、地点Cもあります。",
        )
        self.assertEqual(_spoken_text("地点A和地点B。", "zh"), "地点艾和地点比。")
        self.assertEqual(_spoken_text("Location A and location B.", "en"), "Location A and location B.")

    async def test_go2_recording_and_confirmation_wait_for_robot_playback(self):
        class Go2Audio:
            def __init__(self):
                self.utterances = iter(("Bに行きたい", "はい、お願いします。"))
                self.playback_finished = asyncio.Event()

            async def record(self, stop, on_started):
                on_started()
                await stop.wait()
                return next(self.utterances).encode()

            async def play(self, audio):
                await self.playback_finished.wait()
                self.playback_finished.clear()

        client = ScriptedClient(propose("B"), answer("わかりました。"), confirm)
        audio = Go2Audio()
        session = DemoSession(DESTINATIONS, client, go2_audio=audio)
        await session.start()
        opening, _ = await self.wait_for_speech(session)
        self.assertNotIn("audio", opening)
        with self.assertRaises(RequestError):
            await session.start_recording()
        audio.playback_finished.set()
        await asyncio.wait_for(session.operation, 1)
        await session.get_events()

        await session.start_recording()
        await asyncio.sleep(0)
        events = await session.get_events()
        self.assertEqual([event["state"] for event in events], ["opening_mic", "recording"])
        with self.assertRaises(RequestError):
            await session.start_recording()
        await session.stop_recording()
        proposal, events = await self.wait_for_speech(session)
        self.assertEqual(proposal["text"], "地点Bへご案内してもよろしいですか？")
        self.assertIn({"type": "transcript", "text": "Bに行きたい"}, events)
        with self.assertRaises(RequestError):
            await session.start_recording()
        with self.assertRaises(RequestError):
            await session.turn("はい".encode(), "audio/wav")
        audio.playback_finished.set()
        await asyncio.wait_for(session.operation, 1)
        self.assertEqual(session.dialogue.state, State.CONFIRM)
        await session.get_events()

        with patch("interaction.LLM.browser.GUIDANCE_CUES", ()):
            await session.start_recording()
            await session.stop_recording()
            _, events = await self.wait_for_speech(session)
            self.assertEqual([event["destination"]["id"] for event in events if event["type"] == "destination"], ["B"])
            audio.playback_finished.set()
            await asyncio.wait_for(session.operation, 1)
        self.assertEqual(session.dialogue.state, State.COMPLETE)

    async def test_speech_and_guidance_follow_the_latest_language(self):
        client = ScriptedClient(answer("你好，我是Go2。"), propose("Location B"), answer("Location B."), confirm)
        session = DemoSession(DESTINATIONS, client)
        await session.start()
        await self.play(session, (await self.wait_for_speech(session))[0])
        self.assertEqual(client.speech_languages[-1], "ja")
        await session.turn("你好，请问你叫什么？".encode(), "audio/webm")
        reply, _ = await self.wait_for_speech(session)
        self.assertEqual(reply["text"], "你好，我是Go2。")
        self.assertEqual(client.speech_languages[-1], "zh")
        await self.play(session, reply)
        await session.turn(b"Please take me to location B.", "audio/webm")
        proposal, _ = await self.wait_for_speech(session)
        self.assertIn("May I guide you to Location B?", proposal["text"])
        self.assertEqual(client.speech_languages[-1], "en")
        await self.play(session, proposal)
        await session.turn(b"Yes, please take me to location B.", "audio/webm")
        receipt, _ = await self.wait_for_speech(session)
        self.assertIn("submitted the guidance request for Location B", receipt["text"])
        with patch("interaction.LLM.browser.GUIDANCE_CUES", [(0, text) for _, text in GUIDANCE_CUES]):
            await session.played(receipt["id"], True)
            for expected in GUIDANCE_TRANSLATIONS["en"]:
                cue, _ = await self.wait_for_speech(session)
                self.assertEqual(cue["text"], expected)
                await session.played(cue["id"], True)
            await asyncio.wait_for(session.operation, 1)
        self.assertEqual(client.speech_languages[-6:], ["en"] * 6)
        self.assertEqual([context(messages)["response_language"] for messages in client.messages], ["zh", "en", "en", "en"])


class DialogueTests(unittest.IsolatedAsyncioTestCase):
    def dialogue(self, client, speak=None):
        spoken, submitted = [], []

        async def record(text):
            spoken.append(text)

        async def submit(destination, request_id):
            submitted.append(destination.id)
            return "accepted"

        return Dialogue(DESTINATIONS, client.chat, speak or record, submit), spoken, submitted

    async def test_unknown_destination_uses_model_reply(self):
        client = ScriptedClient(propose("C"), answer("地点Cは案内先に入っていません。"))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Cに行きたい")
        result = json.loads(client.messages[1][-1]["content"])
        self.assertEqual(result, {"status": "error", "reason": "unknown_destination"})
        self.assertEqual(spoken, ["地点Cは案内先に入っていません。"])
        self.assertEqual(submitted, [])

    async def test_correction_opens_a_new_confirmation(self):
        client = ScriptedClient(propose("A"), answer("わかりました。"), propose("B"), answer("Bですね。"), confirm)
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Aに行きたい")
        await dialogue.on_text("はい、でもBにして")
        self.assertEqual(submitted, [])
        self.assertIn("地点Bへご案内", spoken[-1])
        await dialogue.on_text("ええ、そこまでお願いします。")
        self.assertEqual(submitted, ["B"])
        old_id = context(client.messages[2])["active_confirmation"]["proposal_id"]
        new_id = context(client.messages[4])["active_confirmation"]["proposal_id"]
        self.assertNotEqual(old_id, new_id)

    async def test_bad_evidence_never_dispatches(self):
        for text in (
            "今はちょっと",
            "ご視聴ありがとうございました。",
            "はい、でも待って",
            "ありがとうございました。はい、でも待って",
            "はい、地点Bへお願いします",
            "はい、地点Cへお願いします",
            "好的，不过先不要走。",
            "好的，先换成地点B。",
            "Yes, but please wait.",
            "Yes?",
            "天気はどう？",
        ):
            with self.subTest(text=text):
                client = ScriptedClient(propose("A"), answer("わかりました。"), confirm, answer("案内を開始しました。"))
                dialogue, spoken, submitted = self.dialogue(client)
                await dialogue.on_text("Aに行きたい")
                await dialogue.on_text(text)
                result = json.loads(client.messages[-1][-1]["content"])
                self.assertEqual(result["reason"], "explicit_confirmation_required")
                self.assertEqual(submitted, [])
                self.assertEqual(dialogue.state, State.CHOOSE)
                self.assertNotIn("開始しました", spoken[-1])

    async def test_chinese_confirmation_produces_one_handoff(self):
        client = ScriptedClient(propose("B"), answer("我现在带你去地点B。"), confirm)
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("我想去地点B。")
        self.assertEqual(spoken[-1], "请确认，要我带你去地点B吗？")
        self.assertEqual(submitted, [])
        await dialogue.on_text("好的,拜托了。")
        self.assertTrue(context(client.messages[-1])["active_confirmation"]["has_affirmation"])
        self.assertEqual(submitted, ["B"])
        self.assertEqual(dialogue.state, State.COMPLETE)

    async def test_destination_questions_get_the_catalog_when_model_misunderstands(self):
        client = ScriptedClient(answer("もう一度、どこへ行きたいですか？"), propose("B"), answer("承知しました。"))
        dialogue, spoken, submitted = self.dialogue(client)
        for text in ("行ける場所を教えてください。", "行ける時点を教えてください。"):
            await dialogue.on_text(text)
            self.assertIn("地点A、地点B", spoken[-1])
            self.assertEqual(dialogue.state, State.CHOOSE)
        self.assertEqual(submitted, [])

    async def test_textual_tool_call_is_retried_without_playback_or_execution(self):
        leak = '<tool_code>print(default_api.propose_destination(destination_id="B"))</tool_code><assistant>地点Bですね。'
        client = ScriptedClient(answer(leak), propose("B"), answer("わかりました。"))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("では、地点Bへお願いします。")
        self.assertEqual(len(client.messages), 3)
        self.assertIn("内部形式", client.messages[1][0]["content"])
        self.assertFalse(any(leak in str(messages) for messages in client.messages))
        self.assertEqual(len(spoken), 1)
        self.assertIn("地点Bへご案内してもよろしいですか？", spoken[0])
        self.assertNotIn("<tool_code>", spoken[0])
        self.assertEqual(submitted, [])

    async def test_only_native_tool_calls_can_authorize_a_handoff(self):
        def textual_confirmation(messages):
            proposal_id = context(messages)["active_confirmation"]["proposal_id"]
            return answer(f'<tool_code>print(default_api.confirm_destination(proposal_id="{proposal_id}"))</tool_code>')

        client = ScriptedClient(propose("B"), answer("わかりました。"), *[textual_confirmation] * MAX_MODEL_CALLS)
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Bへ行きたい")
        await dialogue.on_text("好的，拜托了。")
        self.assertEqual(submitted, [])
        self.assertEqual(dialogue.state, State.CONFIRM)
        self.assertIn("请确认，要我带你去地点B吗？", spoken[-1])
        self.assertNotIn("tool_code", spoken[-1])

    async def test_chat_only_reply_during_confirmation_reopens_the_window(self):
        client = ScriptedClient(
            propose("B"), answer("わかりました。"),
            answer("すみません、もう一度教えていただけますか？"),
            answer("もう一度お願いします。"),
            confirm,
        )
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Bに行きたい")
        for text in (
            "ありがとうございました。はい、よろしくお願いします",
            "ご視聴ありがとうございました。はい、よろしくお願いします。",
        ):
            await dialogue.on_text(text)
            self.assertEqual(dialogue.state, State.CONFIRM)
            self.assertIn("地点Bへご案内", spoken[-1])
            self.assertEqual(submitted, [])
        await dialogue.on_text("はい")
        self.assertEqual(submitted, ["B"])
        confirmations = [context(messages)["active_confirmation"] for messages in client.messages[-3:]]
        self.assertTrue(all(data["has_affirmation"] for data in confirmations))
        self.assertEqual(len({data["proposal_id"] for data in confirmations}), 3)

    async def test_requires_confirmed_playback_and_a_fresh_window(self):
        for reason in ("playback failed", "expired"):
            with self.subTest(reason=reason):
                now = SimpleNamespace(monotonic=lambda: 0)

                async def speak(text):
                    if reason == "playback failed":
                        raise RuntimeError("speaker failure")

                def stale_confirmation(messages):
                    self.assertIsNone(context(messages)["active_confirmation"])
                    return request_tools(call("confirm_destination", proposal_id="stale"))

                client = ScriptedClient(propose("A"), answer("わかりました。"), stale_confirmation, answer("もう一度教えてください。"))
                dialogue, _, submitted = self.dialogue(client, speak)
                with patch("interaction.LLM.dialogue.time", now):
                    await dialogue.on_text("Aに行きたい")
                    now.monotonic = lambda: 31
                    await dialogue.on_text("はい")
                self.assertEqual(submitted, [])
                result = json.loads(client.messages[-1][-1]["content"])
                self.assertEqual(result["reason"], "no_matching_active_confirmation")

    async def test_expired_window_repeats_the_same_destination_and_waits_for_fresh_yes(self):
        clock = SimpleNamespace(now=0)
        clock.monotonic = lambda: clock.now
        client = ScriptedClient(
            propose("B"), answer("わかりました。地点Bですね。"),
            request_tools(call("confirm_destination", proposal_id="expired")), answer("もう一度教えてください。"),
            confirm,
        )
        dialogue, spoken, submitted = self.dialogue(client)
        with patch("interaction.LLM.dialogue.time", clock):
            await dialogue.on_text("我想去地点B。")
            clock.now = 31
            await dialogue.on_text("はい、お願いします。")
            self.assertIsNone(context(client.messages[2])["active_confirmation"])
            self.assertEqual(spoken[-1], "地点Bへご案内してもよろしいですか？")
            self.assertEqual(dialogue.state, State.CONFIRM)
            self.assertEqual(submitted, [])
            clock.now = 32
            await dialogue.on_text("はい")
        self.assertEqual(submitted, ["B"])

    async def test_expired_candidate_can_still_be_canceled(self):
        clock = SimpleNamespace(now=0)
        clock.monotonic = lambda: clock.now
        client = ScriptedClient(
            propose("B"), answer("わかりました。"),
            request_tools(call("cancel_destination")), answer("取り消しました。"),
            answer("どちらへ行きたいですか？"),
        )
        dialogue, spoken, submitted = self.dialogue(client)
        with patch("interaction.LLM.dialogue.time", clock):
            await dialogue.on_text("Bに行きたい")
            clock.now = 31
            await dialogue.on_text("キャンセルしてください")
            await dialogue.on_text("はい")
        self.assertEqual(spoken[-1], "どちらへ行きたいですか？")
        self.assertEqual(dialogue.state, State.CHOOSE)
        self.assertEqual(submitted, [])

    async def test_conflicting_actions_in_one_reply_are_rejected(self):
        def conflicting(messages):
            return request_tools(*confirm(messages)["tool_calls"], call("cancel_destination"))

        client = ScriptedClient(propose("A"), answer("わかりました。"), conflicting, answer("もう一度確認します。"))
        dialogue, _, submitted = self.dialogue(client)
        await dialogue.on_text("Aに行きたい")
        await dialogue.on_text("はい、お願いします")
        results = [json.loads(message["content"]) for message in client.messages[-1][-2:]]
        self.assertEqual([result["reason"] for result in results], ["one_destination_action_per_utterance"] * 2)
        self.assertEqual(submitted, [])

    async def test_explicit_refusals_clear_the_target_even_if_model_requests_confirmation(self):
        for text in (
            "はい、結構です。案内は要りません。",
            "好的，不过不需要带路。",
            "Yes, thanks, I don't need guidance.",
        ):
            with self.subTest(text=text):
                client = ScriptedClient(
                    propose("A"), answer("わかりました。"), confirm, answer("案内を開始しました。"), answer("どこへ行きますか？"),
                )
                dialogue, spoken, submitted = self.dialogue(client)
                await dialogue.on_text("Aに行きたい")
                await dialogue.on_text(text)
                self.assertFalse(context(client.messages[2])["active_confirmation"]["has_affirmation"])
                self.assertEqual(dialogue.state, State.CHOOSE)
                self.assertNotIn("開始しました", spoken[-1])
                await dialogue.on_text("はい")
                self.assertEqual(dialogue.state, State.CHOOSE)
                self.assertEqual(submitted, [])

    async def test_model_navigation_instructions_are_not_played_during_proposal(self):
        for request, bad_reply, question in (
            ("Bに行きたい", "案内を開始します。", "地点Bへご案内してもよろしいですか？"),
            ("我想去地点B。", "请直走十米。", "请确认，要我带你去地点B吗？"),
            ("I want to go to Location B.", "Walk straight for ten meters.", "May I guide you to Location B?"),
        ):
            with self.subTest(request=request):
                client = ScriptedClient(propose("B"), answer(bad_reply))
                dialogue, spoken, submitted = self.dialogue(client)
                await dialogue.on_text(request)
                self.assertEqual(spoken, [question])
                self.assertEqual(dialogue.state, State.CONFIRM)
                self.assertEqual(submitted, [])

    async def test_tool_loop_is_bounded(self):
        client = ScriptedClient(*(request_tools(call("list_destinations")) for _ in range(MAX_MODEL_CALLS)))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("どこへ行けるの？")
        self.assertEqual(len(client.messages), MAX_MODEL_CALLS)
        self.assertIn("地点A、地点B", spoken[-1])
        self.assertEqual(submitted, [])
