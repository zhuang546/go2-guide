"""Run the Go2 conversation and authorize destination handoffs."""

from __future__ import annotations

import json
import re
import time
import unicodedata
from collections import deque
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from uuid import uuid4

from .speech import MESSAGES, destination_name, reply_language


PROMPT_PATH = Path(__file__).with_name("SYSTEM_PROMPT.md")
MAX_MODEL_CALLS = 4


def _tool(name, description, **properties):
    return {
        "type": "function",
        "function": {
            "name": name,
            "description": description,
            "parameters": {
                "type": "object",
                "properties": {
                    field: {"type": "string", "description": meaning} for field, meaning in properties.items()
                },
                "required": list(properties),
                "additionalProperties": False,
            },
        },
    }


TOOLS = [
    _tool("list_destinations", "案内できる場所のID、正式名、別名を取得する。"),
    _tool("propose_destination", "利用者が希望する場所を一つ提案する。成功するとプログラムが確認の質問を読み上げる。",
          destination_id="登録済みの案内先のID、正式名、または別名。"),
    _tool("confirm_destination", "確認待ちの行き先へ行くことに利用者が同意したときに、案内を依頼する。",
          destination_id="利用者が同意した行き先のID。実行時データの pending_destination と同じ場所。"),
    _tool("cancel_destination", "利用者の希望に応じて、確認待ちの行き先を取り消す。"),
]
# With an always-open microphone the model also decides whether an utterance was meant for the robot.
OPEN_MICROPHONE_TOOLS = [
    *TOOLS,
    _tool("ignore_utterance", "Go2に向けられていない発話や、意味をなさない音声認識結果に、何も答えずにおく。"),
]
ACTIONS = {"propose_destination", "confirm_destination", "cancel_destination", "ignore_utterance"}
STT_INTRO = re.compile(r"^(?:(?:ご視聴\s*)?ありがとうござい(?:ました|ます)[\s、。,.!！]*)+")
TOOL_MARKUP = re.compile(
    r"<\s*/?\s*(?:assistant|analysis|tool(?:_code|_calls?|_response|_result)?|function_call)\b"
    r"|<\|(?:im_(?:start|end)|assistant|system|tool|user)\|>|\bdefault_api\s*[.:]",
    re.IGNORECASE,
)
TOOL_RETRY = (
    "前の応答は内部形式を含んでいたため破棄されました。"
    "最新の利用者発話に答え直してください。ツールはAPIの正式な呼び出しで使い、"
    "最終応答にはそのまま読み上げる自然な言葉だけを入れてください。"
)


@dataclass(frozen=True)
class Destination:
    id: str
    name: str
    aliases: tuple[str, ...] = ()
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


class State(str, Enum):
    CHOOSE = "choose"
    PROCESSING = "processing"
    SPEAKING = "speaking"
    CONFIRM = "confirm"
    SUBMITTING = "submitting"
    COMPLETE = "complete"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class Confirmation:
    """The question for `destination` has been heard, and an answer counts until `deadline`."""
    destination: Destination
    deadline: float


@dataclass
class Turn:
    active: Confirmation | None
    proposed: Destination | None = None
    listed: bool = False
    canceled: bool = False
    ask_again: bool = False
    ignored: bool = False
    receipt: str | None = None

    @property
    def acted(self) -> bool:
        return bool(self.proposed or self.canceled or self.ask_again or self.ignored or self.receipt is not None)


def system_message(
    prompt: str, pending: Destination | None = None, *, language: str = "ja", open_microphone: bool = False,
    destinations: tuple[str, ...] = (),
) -> dict:
    data = None
    if pending is not None:
        data = {"destination_id": pending.id, "name": destination_name(language, pending.name, pending.id)}
    context = json.dumps({
        "destinations": list(destinations),
        "pending_destination": data,
        "response_language": language,
        "microphone": "always_on" if open_microphone else "push_to_talk",
    }, ensure_ascii=False)
    return {"role": "system", "content": f"{prompt.strip()}\n\n# 実行時データ\n\n{context}"}


class Dialogue:
    def __init__(
        self,
        destinations: tuple[Destination, ...],
        chat: Callable[[list[dict], list[dict]], Awaitable[dict]],
        speak: Callable[[str], Awaitable[None]],
        submit: Callable[[Destination, str], Awaitable[str]],
        *,
        confirmation_timeout: float = 30,
        open_microphone: bool = False,
        languages: tuple[str, ...] = tuple(MESSAGES),
    ) -> None:
        """`languages` are the ones Go2 may answer in. It starts in the first and follows the user among them."""
        self._destinations = {destination.id: destination for destination in destinations}
        if not self._destinations or len(self._destinations) != len(destinations):
            raise ValueError("Provide at least one destination with a unique ID.")
        if not confirmation_timeout > 0:
            raise ValueError("The confirmation timeout must be positive.")
        if not languages or any(language not in MESSAGES for language in languages):
            raise ValueError(f"Choose the reply languages from {', '.join(MESSAGES)}.")
        self._chat = chat
        self._speak = speak
        self._submit = submit
        self._timeout = confirmation_timeout
        self._open_microphone = open_microphone
        self._languages = languages
        self._tools = OPEN_MICROPHONE_TOOLS if open_microphone else TOOLS
        self._prompt = PROMPT_PATH.read_text(encoding="utf-8")
        self._opening: list[dict] = []
        self._history: deque[list[dict]] = deque(maxlen=8)
        self._candidate: Destination | None = None
        self._confirmation: Confirmation | None = None
        self.language = languages[0]
        self.state = State.CHOOSE

    def _name(self, place: Destination) -> str:
        return destination_name(self.language, place.name, place.id)

    def _names(self, separator: str = "、") -> str:
        if self.language == "en":
            separator = " and "
        return separator.join(self._name(place) for place in self._destinations.values())

    def _message(self, key: str, **values) -> str:
        return MESSAGES[self.language][key].format(**values)

    async def _play(self, text: str) -> bool:
        self.state = State.SPEAKING
        try:
            await self._speak(text)
        except (RuntimeError, TimeoutError):
            return False
        return True

    async def prompt(self) -> None:
        if self.state == State.CHOOSE and not self._opening and not self._history:
            greeting = self._message("greeting", names=self._names("と、"))
            if await self._play(greeting):
                self._opening.append({"role": "assistant", "content": greeting})
            self.state = State.CHOOSE

    async def on_text(self, text: str, *, received_at: float | None = None) -> bool:
        """Run a turn, using the server's receipt time when speech was transcribed.

        Return False when the utterance was left unanswered because it was not meant for the robot.
        """
        text = text.strip()
        if not text or self.state not in {State.CHOOSE, State.CONFIRM}:
            return True
        if received_at is None:
            received_at = time.monotonic()
        before = self.state, self.language, self._confirmation
        # Agreement counts only in the utterance that follows the question, and only for a while.
        active, self._confirmation = self._confirmation, None
        if active and received_at >= active.deadline:
            active = None
        # Keep the raw transcript in the browser. Remove a common ASR intro only from the dialogue input.
        text = STT_INTRO.sub("", text).strip() or text
        language = reply_language(text, self.language)
        if language in self._languages:
            self.language = language
        candidate = self._candidate
        turn = Turn(active)
        messages = [{"role": "user", "content": text}]
        self.state = State.PROCESSING
        try:
            reply = await self._model_turn(turn, messages)
        except (RuntimeError, ValueError, TimeoutError):
            reply = None
        if turn.ignored:
            # Someone else's talk is not the user's answer: the question still stands.
            self.state, self.language, self._confirmation = before
            return False

        next_state = State.CHOOSE
        pending = turn.proposed
        # Ask again rather than lose the destination when the answer came too late to count,
        # or when the model failed while the user was answering the question.
        if turn.ask_again or (active is not None and reply is None and not turn.acted):
            pending = candidate
        if turn.receipt is not None or turn.canceled:
            self._candidate = None
        if turn.proposed is not None:
            self._candidate = turn.proposed
        if turn.receipt is not None:
            speech, next_state = self._receipt(turn)
        elif pending is not None:
            speech = self._message("confirm", name=self._name(pending))
        elif turn.canceled:
            speech = self._message("canceled")
        elif turn.listed and reply is None:
            speech = self._message("list", names=self._names())
        else:
            speech = reply or self._message("retry")

        if await self._play(speech):
            messages.append({"role": "assistant", "content": speech})
            if pending is not None and turn.receipt is None:
                self._confirmation = Confirmation(pending, time.monotonic() + self._timeout)
                next_state = State.CONFIRM
        if next_state in {State.COMPLETE, State.UNKNOWN}:
            self._history.clear()
            self._opening.clear()
        else:
            self._history.append(messages)
        self.state = next_state
        return True

    async def _model_turn(self, turn: Turn, messages: list[dict]) -> str | None:
        def system(prompt):
            return system_message(prompt, self._candidate, language=self.language, open_microphone=self._open_microphone,
                                  destinations=tuple(self._name(place) for place in self._destinations.values()))

        context = [system(self._prompt), *self._opening]
        for previous in self._history:
            context.extend(previous)
        for _ in range(MAX_MODEL_CALLS):
            message = await self._chat([*context, *messages], self._tools)
            calls = message.get("tool_calls") or []
            text = message.get("content")
            internal_text = isinstance(text, str) and TOOL_MARKUP.search(text)
            if not calls:
                if internal_text:
                    context[0] = system(f"{self._prompt}\n\n{TOOL_RETRY}")
                    continue
                if isinstance(text, str) and text.strip() and reply_language(text, self.language) == self.language:
                    return text.strip()[:500]
                return None
            if internal_text:
                message = {**message, "content": None}
            results = await self._call_tools(calls, turn)
            messages.extend([message, *results])
            if turn.acted:
                return None  # the program announces the outcome in fixed words
        return None

    async def _call_tools(self, calls: list[dict], turn: Turn) -> list[dict]:
        try:
            ids = [call["id"] for call in calls]
            names = [call["function"]["name"] for call in calls]
            if not all(isinstance(value, str) and value for value in [*ids, *names]) or len(set(ids)) != len(ids):
                raise ValueError
        except (KeyError, TypeError, ValueError):
            raise RuntimeError("OpenRouter returned invalid tool calls.") from None

        conflicting = sum(name in ACTIONS for name in names) > 1
        results = []
        for call, call_id, name in zip(calls, ids, names):
            try:
                arguments = json.loads(call["function"]["arguments"])
            except (KeyError, TypeError, ValueError):
                arguments = None
            if not isinstance(arguments, dict) or call.get("type") != "function":
                result = {"status": "error", "reason": "invalid_arguments"}
            elif conflicting and name in ACTIONS:
                result = {"status": "error", "reason": "one_destination_action_per_utterance"}
            else:
                result = await self._call_tool(name, arguments, turn)
            results.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(result, ensure_ascii=False)})
        return results

    async def _call_tool(self, name: str, arguments: dict, turn: Turn) -> dict:
        if name == "list_destinations" and not arguments:
            turn.listed = True
            places = [
                {"id": place.id, "name": self._name(place), "aliases": place.aliases}
                for place in self._destinations.values()
            ]
            return {"status": "ok", "destinations": places}
        if name in ACTIONS and turn.acted:
            return {"status": "error", "reason": "one_destination_action_per_utterance"}
        if name == "propose_destination" and set(arguments) == {"destination_id"}:
            turn.proposed = self._resolve_destination(arguments["destination_id"])
            if turn.proposed is not None:
                return {"status": "proposed", "name": self._name(turn.proposed), "confirmation": "program_will_ask"}
            return {"status": "error", "reason": "unknown_destination"}
        if name == "ignore_utterance" and not arguments and self._open_microphone:
            turn.ignored = True
            return {"status": "ignored"}
        if name == "cancel_destination" and not arguments:
            turn.canceled = self._candidate is not None
            return {"status": "canceled" if turn.canceled else "no_pending_destination"}
        if name == "confirm_destination" and set(arguments) == {"destination_id"}:
            return await self._confirm(arguments["destination_id"], turn)
        return {"status": "error", "reason": "unavailable_tool_or_invalid_arguments"}

    def _resolve_destination(self, label: object) -> Destination | None:
        if not isinstance(label, str):
            return None
        text = unicodedata.normalize("NFKC", label).strip().casefold()
        matches = [
            place for place in self._destinations.values()
            if any(text == name for name in self._labels(place))
        ]
        return matches[0] if len(matches) == 1 else None

    async def _confirm(self, label: object, turn: Turn) -> dict:
        pending = self._candidate
        if pending is None:
            return {"status": "error", "reason": "no_pending_destination"}
        if self._resolve_destination(label) is not pending:
            return {"status": "error", "reason": "not_the_pending_destination", "pending": self._name(pending)}
        if turn.active is None:
            # The user has not just heard the question, so the program reads it out once more.
            turn.ask_again = True
            return {"status": "asking_again", "name": self._name(pending)}

        self.state = State.SUBMITTING
        try:
            outcome = await self._submit(turn.active.destination, f"dialogue-{uuid4().hex}")
        except (RuntimeError, TimeoutError):
            outcome = "unknown"
        turn.receipt = outcome if outcome in ("accepted", "rejected") else "unknown"
        return {"status": turn.receipt, "name": self._name(pending)}

    @staticmethod
    def _labels(place: Destination) -> set[str]:
        english_name = destination_name("en", place.name, place.id)
        return {
            unicodedata.normalize("NFKC", label).casefold().strip()
            for label in (place.id, place.name, english_name, *place.aliases) if label.strip()
        }

    def _receipt(self, turn: Turn) -> tuple[str, State]:
        if turn.receipt == "accepted":
            assert turn.active is not None
            return self._message("accepted", name=self._name(turn.active.destination)), State.COMPLETE
        if turn.receipt == "rejected":
            return self._message("rejected"), State.CHOOSE
        return self._message("unknown"), State.UNKNOWN
