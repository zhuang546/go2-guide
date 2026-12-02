"""Deterministic A/B destination confirmation and navigation announcements.

Prototype integration contract only. This module does not start robot motion.
The navigation team must map emitted commands and events to its own safe ROS 2
or other interface after agreement on message types and stop behavior.
"""

from __future__ import annotations

import re
import unicodedata
from dataclasses import dataclass
from enum import Enum
from typing import Optional


class State(str, Enum):
    IDLE = "idle"
    WAIT_CONFIRMATION = "wait_confirmation"
    STARTING = "starting"
    NAVIGATING = "navigating"
    PAUSED = "paused"
    STOPPING = "stopping"


@dataclass(frozen=True)
class Response:
    speech: str
    # If present, hand this to the integration adapter; never to the motors.
    navigation_command: Optional[dict[str, str]] = None


MESSAGES = {
    "en": {
        "confirm": "Do you want to go to Location {destination}?",
        "start": "Starting guidance to Location {destination}.",
        "planning": "Requesting a route to Location {destination}. Please wait.",
        "start_failed": "The route could not be started. Please wait.",
        "stop_request": "Stop requested. Please remain still.",
        "stopped": "Guidance stopped.",
        "cancel": "Destination cancelled.",
        "choose": "Please say Location A or Location B.",
        "confirm_again": "Please answer yes or no.",
        "busy": "Guidance is already in progress. Say stop to cancel.",
        "stop": "Stop. Guidance has been cancelled.",
        "straight": "Go straight.",
        "left": "Turn left.",
        "right": "Turn right.",
        "stop_cue": "Stop.",
        "static": "There's an obstacle ahead. Please go around it carefully.",
        "moving": "Someone is passing. Please stop and wait.",
        "resume": "Let's continue.",
        "arrived": "We've arrived at Location {destination}.",
    },
    "ja": {
        "confirm": "地点{destination}に行きますか？",
        "start": "地点{destination}への案内を開始します。",
        "planning": "地点{destination}までの経路を確認中です。お待ちください。",
        "start_failed": "案内を開始できませんでした。お待ちください。",
        "stop_request": "停止を要求しました。その場でお待ちください。",
        "stopped": "案内を停止しました。",
        "cancel": "目的地を取り消しました。",
        "choose": "地点Aか地点Bを指定してください。",
        "confirm_again": "はい、またはいいえで答えてください。",
        "busy": "案内中です。中止する場合は止まってと言ってください。",
        "stop": "停止してください。案内を中止します。",
        "straight": "まっすぐ進んでください。",
        "left": "左に曲がってください。",
        "right": "右に曲がってください。",
        "stop_cue": "止まってください。",
        "static": "前方に障害物があります。気をつけて迂回してください。",
        "moving": "人が通ります。止まってお待ちください。",
        "resume": "案内を再開します。",
        "arrived": "地点{destination}に到着しました。",
    },
}


def _normalize(text: str) -> str:
    return unicodedata.normalize("NFKC", text).strip().lower()


def _language(text: str) -> str:
    return "ja" if re.search(r"[\u3040-\u30ff\u3400-\u9fff]", text) else "en"


def _destination(text: str) -> Optional[str]:
    clean = _normalize(text)
    # English examples from PROJECT_OVERVIEW_en.md, plus basic Japanese forms.
    match = re.search(r"\blocation\s*([ab])\b", clean)
    if not match:
        match = re.search(r"([ab])\s*(?:地点|場所)", clean)
    if not match:
        # Direct Japanese names and the observed ASR variant:
        # 場所をAまで案内してください (particle between 場所 and A).
        match = re.search(r"(?:地点|場所)\s*(?:を|へ|に|の)?\s*([ab])(?=[^a-z]|$)", clean)
    return match.group(1).upper() if match else None


def _is_yes(text: str) -> bool:
    return _normalize(text).strip(".!?。！") in {"yes", "yeah", "yep", "はい", "うん"}


def _is_no(text: str) -> bool:
    return _normalize(text).strip(".!?。！") in {"no", "nope", "いいえ", "いや"}


def _is_stop(text: str) -> bool:
    clean = _normalize(text)
    return bool(re.search(r"\b(stop|cancel)\b", clean)) or any(
        phrase in clean for phrase in ("止まって", "停止", "中止")
    )


class DialogueController:
    def __init__(self) -> None:
        self.state = State.IDLE
        self.destination: Optional[str] = None
        self.language = "en"

    def _say(self, key: str, **kwargs: str) -> str:
        return MESSAGES[self.language][key].format(**kwargs)

    def on_user_text(self, text: str, *, language_hint: Optional[str] = None) -> Response:
        """Handle an ASR transcription with an optional en/ja output language.

        A hint is useful when Japanese STT outputs Latin words like 'Location A'.
        The language selected for a route persists through navigation events.
        """
        if language_hint is not None and language_hint not in ("en", "ja"):
            raise ValueError("language_hint must be en, ja, or None")
        if self.state == State.IDLE:
            self.language = language_hint or _language(text)
        if _is_stop(text):
            # Never claim physical motion has stopped before navigation ACKs.
            # A stop is forwarded even when there is no active route.
            if self.state in {State.IDLE, State.WAIT_CONFIRMATION}:
                self.state, self.destination = State.IDLE, None
                return Response(self._say("cancel"), {"type": "STOP_REQUEST"})
            self.state = State.STOPPING
            return Response(self._say("stop_request"), {"type": "STOP_REQUEST"})

        if self.state == State.WAIT_CONFIRMATION:
            if _is_yes(text):
                assert self.destination is not None
                self.state = State.STARTING
                return Response(
                    self._say("planning", destination=self.destination),
                    {"type": "START_ROUTE", "destination": self.destination},
                )
            if _is_no(text):
                self.state, self.destination = State.IDLE, None
                return Response(self._say("cancel"))
            return Response(self._say("confirm_again"))

        if self.state in {State.STARTING, State.NAVIGATING, State.PAUSED, State.STOPPING}:
            return Response(self._say("busy"))

        dest = _destination(text)
        if not dest:
            return Response(self._say("choose"))

        self.language = language_hint or _language(text)
        self.destination = dest
        self.state = State.WAIT_CONFIRMATION
        return Response(self._say("confirm", destination=dest))

    def on_navigation_event(self, event: str) -> Optional[Response]:
        """Emit spoken cues for events already determined by navigation.

        Supported events: ROUTE_STARTED, START_FAILED, STOPPED, GO_STRAIGHT,
        TURN_LEFT, TURN_RIGHT, STOP, STATIC_OBSTACLE, MOVING_OBSTACLE,
        PATH_CLEAR, ARRIVED.
        """
        event = event.upper()
        if event == "STOPPED" and self.state == State.STOPPING:
            self.state, self.destination = State.IDLE, None
            return Response(self._say("stopped"))
        if event == "ROUTE_STARTED" and self.state == State.STARTING:
            self.state = State.NAVIGATING
            return Response(self._say("start", destination=self.destination or "?"))
        if event == "START_FAILED" and self.state == State.STARTING:
            self.state, self.destination = State.IDLE, None
            return Response(self._say("start_failed"))
        if self.state not in {State.NAVIGATING, State.PAUSED}:
            return None

        if event == "MOVING_OBSTACLE":
            self.state = State.PAUSED
            return Response(self._say("moving"))
        if event == "PATH_CLEAR" and self.state == State.PAUSED:
            self.state = State.NAVIGATING
            return Response(self._say("resume"))
        if event == "ARRIVED":
            dest = self.destination or "?"
            speech = self._say("arrived", destination=dest)
            self.state, self.destination = State.IDLE, None
            return Response(speech)
        if self.state == State.PAUSED:
            return None

        announcements = {
            "GO_STRAIGHT": "straight",
            "TURN_LEFT": "left",
            "TURN_RIGHT": "right",
            "STOP": "stop_cue",
            "STATIC_OBSTACLE": "static",
        }
        key = announcements.get(event)
        return Response(self._say(key)) if key else None
