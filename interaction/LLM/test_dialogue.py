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
    pending = context(messages)["pending_destination"]
    return request_tools(call("confirm_destination", destination_id=pending["destination_id"]))


class ScriptedClient:
    def __init__(self, *responses):
        self.responses = deque(responses)
        self.messages = []
        self.tools = []
        self.speech_inputs = []
        self.speech_languages = []

    async def chat(self, messages, tools):
        self.messages.append(messages)
        self.tools.append(tools)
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
        self.assertIsNone(context(client.messages[3])["pending_destination"])
        self.assertEqual(context(client.messages[4])["pending_destination"], {"destination_id": "B", "name": "地点B"})

    async def test_failed_guidance_playback_ends_the_demo_without_an_arrival_announcement(self):
        client = ScriptedClient(propose("A"), confirm)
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

        client = SlowTranscription(propose("B"), delayed_confirmation)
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
        self.assertEqual(_spoken_text("我是Go2。地点A和地点B。", "zh"), "我是Go2。地点A和地点B。")
        self.assertEqual(_spoken_text("Location A and location B.", "en"), "Location A and location B.")

    async def test_reset_drops_the_conversation_at_any_point(self):
        client = ScriptedClient(propose("B"), propose("A"), confirm)
        session = DemoSession(DESTINATIONS, client)
        await session.reset()
        self.assertEqual(await session.get_events(), [{"type": "reset"}])

        await session.start()
        await self.play(session, (await self.wait_for_speech(session))[0])
        await session.turn("Bに行きたい".encode(), "audio/webm")
        question, _ = await self.wait_for_speech(session)
        # Go2 is in the middle of asking about B.
        await session.reset()
        self.assertEqual(await session.get_events(), [{"type": "reset"}])
        self.assertEqual(await session.get_events(), [{"type": "state", "state": "idle"}])
        with self.assertRaises(RequestError):
            await session.played(question["id"], True)
        with self.assertRaises(RequestError):
            await session.turn("はい".encode(), "audio/webm")

        await session.start()
        await self.play(session, (await self.wait_for_speech(session))[0])
        await session.turn("Aに行きたい".encode(), "audio/webm")
        await self.play(session, (await self.wait_for_speech(session))[0])
        self.assertIsNone(context(client.messages[1])["pending_destination"])
        with patch("interaction.LLM.browser.GUIDANCE_CUES", [(0, text) for _, text in GUIDANCE_CUES]):
            await session.turn("はい".encode(), "audio/webm")
            receipt, events = await self.wait_for_speech(session)
            self.assertEqual([event["destination"]["id"] for event in events if event["type"] == "destination"], ["A"])
            await session.played(receipt["id"], True)
            await self.wait_for_speech(session)
            # The guidance demo is playing.
            await session.reset()
        self.assertEqual(await session.get_events(), [{"type": "reset"}])
        self.assertEqual(await session.get_events(), [{"type": "state", "state": "idle"}])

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

        client = ScriptedClient(propose("B"), confirm)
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
        client = ScriptedClient(answer("你好，我是Go2。"), propose("Location B"), confirm)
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
        self.assertEqual([context(messages)["response_language"] for messages in client.messages], ["zh", "en", "en"])


IGNORE = request_tools(call("ignore_utterance"))


class DialogueTests(unittest.IsolatedAsyncioTestCase):
    def dialogue(self, client, speak=None, **options):
        spoken, submitted = [], []

        async def record(text):
            spoken.append(text)

        async def submit(destination, request_id):
            submitted.append(destination.id)
            return "accepted"

        return Dialogue(DESTINATIONS, client.chat, speak or record, submit, **options), spoken, submitted

    async def test_reply_languages_can_be_limited(self):
        client = ScriptedClient(answer("こんにちは。"), propose("B"))
        dialogue, spoken, _ = self.dialogue(client, languages=("ja",))
        await dialogue.on_text("你好，请问你叫什么？")
        await dialogue.on_text("Please take me to location B.")
        self.assertEqual(dialogue.language, "ja")
        self.assertEqual([context(messages)["response_language"] for messages in client.messages], ["ja", "ja"])
        self.assertEqual(spoken, ["こんにちは。", "地点Bへご案内してもよろしいですか？"])
        # The first language listed is the one Go2 starts in.
        self.assertEqual(self.dialogue(ScriptedClient(), languages=("en", "ja"))[0].language, "en")
        with self.assertRaises(ValueError):
            self.dialogue(ScriptedClient(), languages=("fr",))

    async def test_talk_not_meant_for_the_robot_is_left_unanswered_and_the_question_still_stands(self):
        client = ScriptedClient(propose("B"), IGNORE, IGNORE, confirm)
        dialogue, spoken, submitted = self.dialogue(client, open_microphone=True)
        self.assertTrue(await dialogue.on_text("Bに行きたい"))
        for chatter in ("昨天的报告交了吗？", "ご視聴ありがとうございました。"):
            self.assertFalse(await dialogue.on_text(chatter))
            self.assertEqual(dialogue.state, State.CONFIRM)
            self.assertEqual(dialogue.language, "ja")
        self.assertEqual(spoken, ["地点Bへご案内してもよろしいですか？"])
        self.assertTrue(await dialogue.on_text("はい、お願いします"))
        self.assertEqual(submitted, ["B"])
        # The model was told the microphone is open, and the ignored talk left no trace in the history.
        self.assertEqual(context(client.messages[-1])["microphone"], "always_on")
        self.assertEqual([tool["function"]["name"] for tool in client.tools[-1]][-1], "ignore_utterance")
        self.assertNotIn("报告", str(client.messages[-1]))

    async def test_ignored_talk_does_not_stretch_the_confirmation_window(self):
        clock = SimpleNamespace(now=0)
        clock.monotonic = lambda: clock.now
        client = ScriptedClient(propose("B"), IGNORE, confirm, confirm)
        dialogue, spoken, submitted = self.dialogue(client, open_microphone=True)
        with patch("interaction.LLM.dialogue.time", clock):
            await dialogue.on_text("Bに行きたい")
            clock.now = 20
            await dialogue.on_text("お昼どうする？")
            clock.now = 31
            await dialogue.on_text("はい")
            self.assertEqual(submitted, [])
            self.assertEqual(spoken[-1], "地点Bへご案内してもよろしいですか？")
            await dialogue.on_text("はい")
        self.assertEqual(submitted, ["B"])

    async def test_every_utterance_is_answered_when_the_user_presses_a_button_to_talk(self):
        client = ScriptedClient(IGNORE, answer("もう一度お話しいただけますか？"))
        dialogue, spoken, _ = self.dialogue(client)
        self.assertTrue(await dialogue.on_text("ん。"))
        self.assertEqual(context(client.messages[0])["microphone"], "push_to_talk")
        self.assertNotIn("ignore_utterance", [tool["function"]["name"] for tool in client.tools[0]])
        self.assertEqual(json.loads(client.messages[1][-1]["content"])["status"], "error")
        self.assertEqual(spoken, ["もう一度お話しいただけますか？"])

    async def test_unknown_destination_uses_model_reply(self):
        client = ScriptedClient(propose("C"), answer("地点Cは案内先に入っていません。"))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Cに行きたい")
        result = json.loads(client.messages[1][-1]["content"])
        self.assertEqual(result, {"status": "error", "reason": "unknown_destination"})
        self.assertEqual(spoken, ["地点Cは案内先に入っていません。"])
        self.assertEqual(submitted, [])

    async def test_proposal_is_followed_by_the_fixed_question_without_another_model_call(self):
        for request, question in (
            ("Bに行きたい", "地点Bへご案内してもよろしいですか？"),
            ("我想去地点B。", "请确认，要我带你去地点B吗？"),
            ("I want to go to Location B.", "May I guide you to Location B?"),
        ):
            with self.subTest(request=request):
                client = ScriptedClient(propose("B"))
                dialogue, spoken, submitted = self.dialogue(client)
                await dialogue.on_text(request)
                self.assertEqual(spoken, [question])
                self.assertEqual(len(client.messages), 1)
                self.assertEqual(dialogue.state, State.CONFIRM)
                self.assertEqual(submitted, [])

    async def test_the_model_judges_agreement_in_any_wording(self):
        # The conversation that used to lose the destination: a filler, a language switch and a repeated yes.
        for reply in ("嗯,好的。", "是的。是的。", "うん、そこでお願い", "Sure, go ahead."):
            with self.subTest(reply=reply):
                client = ScriptedClient(propose("B"), confirm)
                dialogue, spoken, submitted = self.dialogue(client)
                await dialogue.on_text("Bに行きたいです。")
                await dialogue.on_text(reply)
                self.assertEqual(submitted, ["B"])
                self.assertEqual(dialogue.state, State.COMPLETE)
                self.assertEqual(context(client.messages[1])["pending_destination"]["destination_id"], "B")

    async def test_correction_opens_a_new_confirmation(self):
        client = ScriptedClient(propose("A"), propose("B"), confirm)
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Aに行きたい")
        await dialogue.on_text("はい、でもBにして")
        self.assertEqual(submitted, [])
        self.assertIn("地点Bへご案内", spoken[-1])
        await dialogue.on_text("ええ、そこまでお願いします。")
        self.assertEqual(submitted, ["B"])
        pending = [context(messages)["pending_destination"] for messages in client.messages]
        self.assertEqual([place and place["destination_id"] for place in pending], [None, "A", "B"])

    async def test_agreement_must_name_the_pending_destination(self):
        wrong = request_tools(call("confirm_destination", destination_id="B"))
        client = ScriptedClient(propose("A"), wrong, answer("地点Aでよろしいですか？"))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Aに行きたい")
        await dialogue.on_text("はい、Bで")
        result = json.loads(client.messages[-1][-1]["content"])
        self.assertEqual(result, {"status": "error", "reason": "not_the_pending_destination", "pending": "地点A"})
        self.assertEqual(submitted, [])
        self.assertEqual(dialogue.state, State.CHOOSE)

    async def test_agreement_without_a_pending_destination_or_in_the_proposing_turn_never_dispatches(self):
        first = request_tools(call("confirm_destination", destination_id="A"))
        both = request_tools(call("propose_destination", destination_id="A"), call("confirm_destination", destination_id="A"))
        client = ScriptedClient(first, answer("どこへ行きましょうか？"), both, answer("地点Aですね。"), propose("A"), first)
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("はい")
        self.assertEqual(json.loads(client.messages[1][-1]["content"])["reason"], "no_pending_destination")
        await dialogue.on_text("Aに行きたい。はい。")
        results = [json.loads(message["content"]) for message in client.messages[3][-2:]]
        self.assertEqual([result["reason"] for result in results], ["one_destination_action_per_utterance"] * 2)
        # A proposal and an agreement in one reply are two utterances' worth of work.
        self.assertEqual(submitted, [])
        await dialogue.on_text("Aに行きたい")
        self.assertEqual(dialogue.state, State.CONFIRM)
        self.assertEqual(submitted, [])
        await dialogue.on_text("はい")
        self.assertEqual(submitted, ["A"])

    async def test_side_talk_closes_the_window_and_the_question_is_asked_again(self):
        client = ScriptedClient(propose("B"), answer("はい、お待ちします。"), confirm, confirm)
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Bに行きたい")
        await dialogue.on_text("ちょっと待って")
        self.assertEqual(spoken[-1], "はい、お待ちします。")
        self.assertEqual(dialogue.state, State.CHOOSE)
        await dialogue.on_text("はい、お願いします")
        self.assertEqual(spoken[-1], "地点Bへご案内してもよろしいですか？")
        self.assertEqual(dialogue.state, State.CONFIRM)
        self.assertEqual(submitted, [])
        await dialogue.on_text("はい")
        self.assertEqual(submitted, ["B"])

    async def test_refusal_clears_the_destination(self):
        cancel = request_tools(call("cancel_destination"))
        late = request_tools(call("confirm_destination", destination_id="A"))
        client = ScriptedClient(propose("A"), cancel, late, answer("どこへ行きますか？"))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("Aに行きたい")
        await dialogue.on_text("はい、結構です。案内は要りません。")
        self.assertEqual(spoken[-1], "行き先の確認を取り消しました。")
        self.assertEqual(len(client.messages), 2)
        self.assertEqual(dialogue.state, State.CHOOSE)
        await dialogue.on_text("はい")
        self.assertIsNone(context(client.messages[2])["pending_destination"])
        self.assertEqual(json.loads(client.messages[3][-1]["content"])["reason"], "no_pending_destination")
        self.assertEqual(spoken[-1], "どこへ行きますか？")
        self.assertEqual(submitted, [])

    async def test_textual_tool_call_is_retried_without_playback_or_execution(self):
        leak = '<tool_code>print(default_api.propose_destination(destination_id="B"))</tool_code><assistant>地点Bですね。'
        client = ScriptedClient(answer(leak), propose("B"))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("では、地点Bへお願いします。")
        self.assertEqual(len(client.messages), 2)
        self.assertIn("内部形式", client.messages[1][0]["content"])
        self.assertFalse(any(leak in str(messages) for messages in client.messages))
        self.assertEqual(len(spoken), 1)
        self.assertIn("地点Bへご案内してもよろしいですか？", spoken[0])
        self.assertNotIn("<tool_code>", spoken[0])
        self.assertEqual(submitted, [])

    async def test_a_failed_model_turn_repeats_the_question_instead_of_losing_the_destination(self):
        def textual_confirmation(messages):
            return answer('<tool_code>print(default_api.confirm_destination(destination_id="B"))</tool_code>')

        def unreachable(messages):
            raise RuntimeError("OpenRouter chat/completions timed out or was unreachable.")

        for failure in ([textual_confirmation] * MAX_MODEL_CALLS, [unreachable]):
            with self.subTest(failure=failure[0].__name__):
                client = ScriptedClient(propose("B"), *failure, confirm)
                dialogue, spoken, submitted = self.dialogue(client)
                await dialogue.on_text("Bへ行きたい")
                await dialogue.on_text("好的，拜托了。")
                self.assertEqual(submitted, [])
                self.assertEqual(dialogue.state, State.CONFIRM)
                self.assertEqual(spoken[-1], "请确认，要我带你去地点B吗？")
                await dialogue.on_text("好的。")
                self.assertEqual(submitted, ["B"])

    async def test_agreement_counts_only_after_the_question_was_heard_in_time(self):
        for reason in ("playback failed", "expired"):
            with self.subTest(reason=reason):
                clock = SimpleNamespace(now=0)
                clock.monotonic = lambda: clock.now
                heard = []

                async def speak(text):
                    if reason == "playback failed" and not heard:
                        heard.append(text)
                        raise RuntimeError("speaker failure")

                client = ScriptedClient(propose("A"), confirm, confirm)
                dialogue, _, submitted = self.dialogue(client, speak)
                with patch("interaction.LLM.dialogue.time", clock):
                    await dialogue.on_text("Aに行きたい")
                    clock.now = 31 if reason == "expired" else 1
                    await dialogue.on_text("はい")
                    self.assertEqual(submitted, [])
                    self.assertEqual(dialogue.state, State.CONFIRM)
                    await dialogue.on_text("はい")
                self.assertEqual(submitted, ["A"])
                self.assertEqual(len(client.messages), 3)

    async def test_expired_candidate_can_still_be_canceled(self):
        clock = SimpleNamespace(now=0)
        clock.monotonic = lambda: clock.now
        client = ScriptedClient(propose("B"), request_tools(call("cancel_destination")), answer("どちらへ行きたいですか？"))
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

        client = ScriptedClient(propose("A"), conflicting, answer("もう一度確認します。"))
        dialogue, _, submitted = self.dialogue(client)
        await dialogue.on_text("Aに行きたい")
        await dialogue.on_text("はい、お願いします")
        results = [json.loads(message["content"]) for message in client.messages[-1][-2:]]
        self.assertEqual([result["reason"] for result in results], ["one_destination_action_per_utterance"] * 2)
        self.assertEqual(submitted, [])

    async def test_only_one_handoff_follows_a_confirmation(self):
        twice = lambda messages: request_tools(*confirm(messages)["tool_calls"])
        client = ScriptedClient(propose("B"), twice)
        dialogue, _, submitted = self.dialogue(client)
        await dialogue.on_text("Bに行きたい")
        await dialogue.on_text("はい")
        await dialogue.on_text("はい")
        self.assertEqual(submitted, ["B"])
        self.assertEqual(len(client.messages), 2)

    async def test_tool_loop_is_bounded(self):
        client = ScriptedClient(*(request_tools(call("list_destinations")) for _ in range(MAX_MODEL_CALLS)))
        dialogue, spoken, submitted = self.dialogue(client)
        await dialogue.on_text("どこへ行けるの？")
        self.assertEqual(len(client.messages), MAX_MODEL_CALLS)
        self.assertIn("地点A、地点B", spoken[-1])
        self.assertEqual(submitted, [])
