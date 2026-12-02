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
    _tool("propose_destination", "利用者が希望する場所を一つ提案し、読み上げによる確認を求める。",
          destination_id="登録済みの案内先のID、正式名、または別名。"),
    _tool("confirm_destination", "読み上げた場所への明確な同意を受け取り、案内を依頼する。",
          proposal_id="実行時データの active_confirmation にある現在の確認ID。"),
    _tool("cancel_destination", "利用者の希望に応じて、確認待ちの行き先を取り消す。"),
]
ACTIONS = {"propose_destination", "confirm_destination", "cancel_destination"}
JAPANESE_YES = re.compile(
    r"(?:はい|ええ|うん|そうです|いいですよ)+"
    r"|(?:(?:はい|ええ|うん|そうです)+)?(?:(?:そこ|そちら|その場所|¤)(?:まで|へ|に|で)|それで)?"
    r"(?:よろしくお願いします|お願いします|案内してください|連れて行ってください)"
)
CHINESE_YES = re.compile(
    r"(?:好的?|可以|是的|[对對]的?|[没沒][问問][题題]|行)+"
    r"|(?:(?:好的?|可以|是的|[对對]的?|[没沒][问問][题題]|行)+)?"
    r"(?:拜[托託]了?|就去(?:¤|那[里裡儿兒])?吧?|[请請][带帶]我去(?:¤|那[里裡儿兒])|就那[里裡儿兒]吧?)"
)
ENGLISH_YES = re.compile(
    r"(?:yes|yeah|sure|okay|ok|absolutely)(?: please| thank you| please do| go ahead)?"
    r"|please do|go ahead"
    r"|(?:(?:yes|yeah|sure|okay|ok) )?(?:please )?(?:take|guide) me (?:to ¤|there)(?: please)?"
)
REFUSAL = re.compile(
    r"いいえ|結構です|[要い]りません|必要ありません|不要|行かない|案内はいい|やめ|キャンセル|"
    r"不用|不去|不行|不可以|不需要|不必|先别|先別|取消|算了|\b(?:no|nope|cancel|stop|don['’]t|do not)\b"
)
STT_INTRO = re.compile(r"^(?:(?:ご視聴\s*)?ありがとうござい(?:ました|ます)[\s、。,.!！]*)+")
DESTINATION_QUESTION = re.compile(
    r"(?:行ける|案内できる)(?:場所|地点|時点)(?:を?教えて(?:ください|くれますか)?|は(?:どこですか)?)"
    r"|(?:どこ|どちら)(?:に|へ|まで)?(?:行ける|行けますか|案内できますか)"
    r"|(?:能|可以)去(?:哪[里裡儿兒]|哪些(?:地方|地点|地點))"
    r"|(?:有)?哪些(?:地方|地点|地點)(?:能|可以)去"
)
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
NAVIGATION_WORDS = re.compile(r"案内し|出発|移動|到着|向か|連れて|進み|带你去|出发|到达|guide you|start|arriv", re.IGNORECASE)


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
    id: str
    destination: Destination
    deadline: float


@dataclass
class Turn:
    active: Confirmation | None
    has_affirmation: bool
    refused: bool = False
    list_question: bool = False
    proposed: Destination | None = None
    listed: bool = False
    canceled: bool = False
    confirmation_requested: bool = False
    receipt: str | None = None


def system_message(prompt: str, confirmation: Confirmation | None = None, *, has_affirmation: bool = False, language: str = "ja") -> dict:
    active = None
    if confirmation is not None:
        active = {
            "proposal_id": confirmation.id,
            "destination_id": confirmation.destination.id,
            "name": destination_name(language, confirmation.destination.name, confirmation.destination.id),
            "has_affirmation": has_affirmation,
        }
    context = json.dumps({"active_confirmation": active, "response_language": language}, ensure_ascii=False)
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
    ) -> None:
        self._destinations = {destination.id: destination for destination in destinations}
        if not self._destinations or len(self._destinations) != len(destinations):
            raise ValueError("Provide at least one destination with a unique ID.")
        if not confirmation_timeout > 0:
            raise ValueError("The confirmation timeout must be positive.")
        self._chat = chat
        self._speak = speak
        self._submit = submit
        self._timeout = confirmation_timeout
        self._prompt = PROMPT_PATH.read_text(encoding="utf-8")
        self._opening: list[dict] = []
        self._history: deque[list[dict]] = deque(maxlen=8)
        self._candidate: Destination | None = None
        self._confirmation: Confirmation | None = None
        self.language = "ja"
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

    async def on_text(self, text: str, *, received_at: float | None = None) -> None:
        """Run a turn, using the server's receipt time when speech was transcribed."""
        text = text.strip()
        if not text or self.state not in {State.CHOOSE, State.CONFIRM}:
            return
        if received_at is None:
            received_at = time.monotonic()
        active, self._confirmation = self._confirmation, None
        if active and received_at >= active.deadline:
            active = None
        # Keep the raw transcript in the browser. Remove a common ASR intro only from the dialogue input.
        text = STT_INTRO.sub("", text).strip() or text
        self.language = reply_language(text, self.language)
        candidate = self._candidate
        refused = bool(REFUSAL.search(unicodedata.normalize("NFKC", text).casefold()))
        has_affirmation = candidate is not None and not refused and self._can_confirm(text, candidate)
        question = unicodedata.normalize("NFKC", text).rstrip(" 。.!?")
        turn = Turn(active, has_affirmation, refused, list_question=bool(DESTINATION_QUESTION.fullmatch(question)))
        messages = [{"role": "user", "content": text}]
        self.state = State.PROCESSING
        try:
            reply = await self._model_turn(turn, messages)
        except (RuntimeError, ValueError, TimeoutError):
            reply = None

        next_state = State.CHOOSE
        reask = candidate if has_affirmation and not turn.canceled else None
        pending = turn.proposed or reask
        if turn.receipt is not None or turn.canceled or turn.refused:
            self._candidate = None
        if turn.proposed is not None:
            self._candidate = turn.proposed
        if turn.receipt is not None:
            speech, next_state = self._receipt(turn)
        elif pending is not None:
            speech = self._confirmation_speech(pending, reply if turn.proposed else None)
        elif turn.canceled or (turn.refused and candidate is not None):
            speech = self._message("canceled")
        elif (turn.listed and reply is None) or (
            turn.list_question and (reply is None or any(self._name(place) not in reply for place in self._destinations.values()))
        ):
            speech = self._message("list", names=self._names())
        elif turn.confirmation_requested:
            speech = self._message("confirm_failed")
        else:
            speech = reply or self._message("retry")

        if await self._play(speech):
            messages.append({"role": "assistant", "content": speech})
            if pending is not None and turn.receipt is None:
                self._confirmation = Confirmation(uuid4().hex, pending, time.monotonic() + self._timeout)
                next_state = State.CONFIRM
        if next_state in {State.COMPLETE, State.UNKNOWN}:
            self._history.clear()
            self._opening.clear()
        else:
            self._history.append(messages)
        self.state = next_state

    async def _model_turn(self, turn: Turn, messages: list[dict]) -> str | None:
        context = [system_message(self._prompt, turn.active, has_affirmation=turn.has_affirmation, language=self.language), *self._opening]
        for previous in self._history:
            context.extend(previous)
        for _ in range(MAX_MODEL_CALLS):
            message = await self._chat([*context, *messages], TOOLS)
            calls = message.get("tool_calls") or []
            text = message.get("content")
            internal_text = isinstance(text, str) and TOOL_MARKUP.search(text)
            if not calls:
                if internal_text:
                    context[0] = system_message(
                        f"{self._prompt}\n\n{TOOL_RETRY}", turn.active,
                        has_affirmation=turn.has_affirmation, language=self.language,
                    )
                    continue
                if isinstance(text, str) and text.strip() and reply_language(text, self.language) == self.language:
                    return text.strip()[:500]
                return None
            if internal_text:
                message = {**message, "content": None}
            results = await self._call_tools(calls, turn)
            messages.extend([message, *results])
            if turn.receipt is not None:
                return None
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
        if "confirm_destination" in names:
            turn.confirmation_requested = True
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
        if name in ACTIONS and turn.list_question:
            return {"status": "error", "reason": "destination_list_question"}
        if name in ACTIONS and (turn.proposed or turn.canceled or turn.receipt is not None):
            return {"status": "error", "reason": "one_destination_action_per_utterance"}
        if name == "propose_destination" and set(arguments) == {"destination_id"}:
            proposed = self._resolve_destination(arguments["destination_id"])
            if turn.has_affirmation and proposed is not self._candidate:
                return {"status": "error", "reason": "affirmation_refers_to_current_destination"}
            if turn.refused and proposed is not None and proposed is self._candidate:
                return {"status": "error", "reason": "destination_was_declined"}
            turn.proposed = proposed
            if turn.proposed is not None:
                return {"status": "proposed", "name": self._name(turn.proposed), "confirmation": "program_will_ask"}
            return {"status": "error", "reason": "unknown_destination"}
        if name == "cancel_destination" and not arguments:
            if turn.has_affirmation:
                return {"status": "error", "reason": "affirmation_refers_to_current_destination"}
            turn.canceled = self._candidate is not None
            return {"status": "canceled" if turn.canceled else "no_pending_destination"}
        if name == "confirm_destination" and set(arguments) == {"proposal_id"}:
            return await self._confirm(arguments, turn)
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

    async def _confirm(self, arguments: dict, turn: Turn) -> dict:
        active = turn.active
        if active is None or arguments["proposal_id"] != active.id:
            return {"status": "error", "reason": "no_matching_active_confirmation"}
        if not turn.has_affirmation:
            return {"status": "error", "reason": "explicit_confirmation_required"}

        self.state = State.SUBMITTING
        try:
            outcome = await self._submit(active.destination, f"dialogue-{active.id}")
        except (RuntimeError, TimeoutError):
            outcome = "unknown"
        turn.receipt = outcome if outcome in ("accepted", "rejected") else "unknown"
        return {"status": turn.receipt, "name": self._name(active.destination)}

    @staticmethod
    def _labels(place: Destination) -> set[str]:
        english_name = destination_name("en", place.name, place.id)
        return {
            unicodedata.normalize("NFKC", label).casefold().strip()
            for label in (place.id, place.name, english_name, *place.aliases) if label.strip()
        }

    def _can_confirm(self, text: str, place: Destination) -> bool:
        normalized = unicodedata.normalize("NFKC", text).casefold()
        if "¤" in normalized or "?" in normalized:
            return False
        labels = "|".join(re.escape(label) for label in sorted(self._labels(place), key=len, reverse=True))
        spoken = re.sub(rf"(?<![a-z0-9])(?:{labels})(?![a-z0-9])", "¤", normalized)
        words = " ".join(re.sub(r"[、,。.!?]+", " ", spoken).split())
        compact = words.replace(" ", "")
        return bool(JAPANESE_YES.fullmatch(compact) or CHINESE_YES.fullmatch(compact) or ENGLISH_YES.fullmatch(words))

    def _confirmation_speech(self, destination: Destination, reply: str | None) -> str:
        question = self._message("confirm", name=self._name(destination))
        statements = re.split(r"(?<=[。！？!?])", reply or "")
        intro = "".join(
            part.strip() for part in statements
            if not part.strip().endswith(("？", "?")) and not NAVIGATION_WORDS.search(part)
        )
        return f"{intro}\n{question}" if intro else question

    def _receipt(self, turn: Turn) -> tuple[str, State]:
        if turn.receipt == "accepted":
            assert turn.active is not None
            return self._message("accepted", name=self._name(turn.active.destination)), State.COMPLETE
        if turn.receipt == "rejected":
            return self._message("rejected"), State.CHOOSE
        return self._message("unknown"), State.UNKNOWN
