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


PROMPT_PATH = Path(__file__).with_name("SYSTEM_PROMPT.md")
MAX_MODEL_CALLS = 4
RETRY = "うまくお返事できませんでした。もう一度お話しいただけますか？"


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
CONSENT = re.compile(
    r"はい|ええ|うん|そうです|それで|お願い|大丈夫です|いいですよ|"
    r"(?:案内|連れて行)(?:して|って)ください|\b(?:yes|sure)\b|"
    r"^(?:好的?|可以|是的|对的?|對的?|没问题|沒問題|行)(?=$|[\s,。!?、])|"
    r"拜[托託]|就去|[请請][带帶]我去"
)
HESITATION = re.compile(
    r"いいえ|でも|けど|ただし|ではなく|じゃなく|行かない|行きません|行きたくない|やめ|"
    r"しないで|キャンセル|まだ|待って|止ま|むり|無理|\b(?:no|not|wait|stop|cancel|but)\b|"
    r"不要|不用|不去|不行|不想|不是|不可以|不能|先不|先[别別]|[别別]去|等一下|等等|"
    r"不[过過]|但是|算了|取消|改成|[换換]成|停下"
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
NAVIGATION_WORDS = re.compile(r"案内|出発|移動|到着|向か|連れて|進み")
DESTINATION_CODE = re.compile(r"(?:地点|地點|場所)\s*([a-z][0-9]*)(?![a-z0-9_])")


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
    list_question: bool = False
    proposed: Destination | None = None
    listed: bool = False
    canceled: bool = False
    confirmation_requested: bool = False
    receipt: str | None = None


def system_message(prompt: str, confirmation: Confirmation | None = None, *, has_affirmation: bool = False) -> dict:
    active = None
    if confirmation is not None:
        active = {
            "proposal_id": confirmation.id,
            "destination_id": confirmation.destination.id,
            "name": confirmation.destination.name,
            "has_affirmation": has_affirmation,
        }
    context = json.dumps({"active_confirmation": active}, ensure_ascii=False)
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
        self.state = State.CHOOSE

    async def _play(self, text: str) -> bool:
        self.state = State.SPEAKING
        try:
            await self._speak(text)
        except (RuntimeError, TimeoutError):
            return False
        return True

    async def prompt(self) -> None:
        if self.state == State.CHOOSE and not self._opening and not self._history:
            names = "と、".join(place.name for place in self._destinations.values())
            greeting = f"こんにちは、Go2です。ご案内できるのは、{names}です。どこへ行きましょうか？"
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
        candidate = self._candidate
        has_affirmation = candidate is not None and self._can_confirm(text, candidate.id)
        question = unicodedata.normalize("NFKC", text).rstrip(" 。.!?")
        turn = Turn(active, has_affirmation, list_question=bool(DESTINATION_QUESTION.fullmatch(question)))
        messages = [{"role": "user", "content": text}]
        self.state = State.PROCESSING
        try:
            reply = await self._model_turn(turn, messages)
        except (RuntimeError, ValueError, TimeoutError):
            reply = None

        next_state = State.CHOOSE
        reask = candidate if has_affirmation and not turn.canceled else None
        pending = turn.proposed or reask
        if turn.receipt is not None or turn.canceled:
            self._candidate = None
        elif turn.proposed is not None:
            self._candidate = turn.proposed
        if turn.receipt is not None:
            speech, next_state = self._receipt(turn)
        elif pending is not None:
            speech = self._confirmation_speech(pending, reply if turn.proposed else None)
        elif turn.canceled and reply is None:
            speech = "行き先の確認を取り消しました。"
        elif (turn.listed and reply is None) or (
            turn.list_question and (reply is None or any(place.name not in reply for place in self._destinations.values()))
        ):
            names = "、".join(place.name for place in self._destinations.values())
            speech = f"{names}へご案内できます。どこへ行きましょうか？"
        elif turn.confirmation_requested:
            speech = "行き先を確認できませんでした。どこへ行きたいか、教えてください。"
        else:
            speech = reply or RETRY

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
        context = [system_message(self._prompt, turn.active, has_affirmation=turn.has_affirmation), *self._opening]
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
                        f"{self._prompt}\n\n{TOOL_RETRY}", turn.active, has_affirmation=turn.has_affirmation,
                    )
                    continue
                return text.strip()[:500] if isinstance(text, str) and text.strip() else None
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
                {"id": place.id, "name": place.name, "aliases": place.aliases}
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
            turn.proposed = proposed
            if turn.proposed is not None:
                return {"status": "proposed", "name": turn.proposed.name, "confirmation": "program_will_ask"}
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
            if any(text == unicodedata.normalize("NFKC", name).casefold() for name in (place.id, place.name, *place.aliases))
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
        return {"status": turn.receipt, "name": active.destination.name}

    def _can_confirm(self, text: str, destination_id: str) -> bool:
        normalized = unicodedata.normalize("NFKC", text).casefold()
        return bool(CONSENT.search(normalized)) and not (
            HESITATION.search(normalized) or self._mentions_other_destination(normalized, destination_id)
        )

    def _mentions_other_destination(self, text: str, active_id: str) -> bool:
        active = self._destinations[active_id]
        if any(self._resolve_destination(code) is not active for code in DESTINATION_CODE.findall(text)):
            return True
        for place in self._destinations.values():
            if place.id == active_id:
                continue
            for label in (place.id, place.name, *place.aliases):
                normalized = unicodedata.normalize("NFKC", label).casefold()
                if not normalized:
                    continue
                if normalized.isascii():
                    if re.search(rf"(?<![a-z0-9]){re.escape(normalized)}(?![a-z0-9])", text):
                        return True
                elif normalized in text:
                    return True
        return False

    @staticmethod
    def _confirmation_speech(destination: Destination, reply: str | None) -> str:
        question = f"{destination.name}へご案内してもよろしいですか？"
        statements = re.split(r"(?<=[。！？!?])", reply or "")
        intro = "".join(
            part.strip() for part in statements
            if not part.strip().endswith(("？", "?")) and not NAVIGATION_WORDS.search(part)
        )
        return f"{intro}\n{question}" if intro else question

    @staticmethod
    def _receipt(turn: Turn) -> tuple[str, State]:
        if turn.receipt == "accepted":
            assert turn.active is not None
            return f"{turn.active.destination.name}への案内を依頼しました。", State.COMPLETE
        if turn.receipt == "rejected":
            return "行き先を送れませんでした。もう一度、行きたい場所を教えてください。", State.CHOOSE
        return "送信結果を確認できませんでした。その場でお待ちください。", State.UNKNOWN
