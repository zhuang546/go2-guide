"""Loopback audio demo with a simulated destination handoff."""

from __future__ import annotations

import asyncio
import json
import re
import signal
import time
import unicodedata
from base64 import b64encode
from concurrent.futures import TimeoutError as FutureTimeout
from contextlib import nullcontext
from dataclasses import asdict
from html import escape
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread
from uuid import uuid4

from .dialogue import Dialogue, State
from .speech import MESSAGES
from .wake import WakeListener


AUDIO_FORMATS = {
    "audio/webm": "webm",
    "audio/ogg": "ogg",
    "audio/wav": "wav",
    "audio/mp4": "m4a",
}
MAX_RECORDING_BYTES = 4 * 1024 * 1024
MAX_STREAM_BYTES = 1024 * 1024
PLAYBACK_TIMEOUT = 30
GUIDANCE_CUES = (
    (1.0, "十メートルほど、まっすぐ進んでください。"),
    (1.6, "人が通ります。止まってお待ちください。"),
    (2.6, "お待たせしました。五メートルほど、まっすぐ進んでください。"),
    (1.4, "左に曲がってください。"),
    (1.1, "そのまま三メートルほど、まっすぐ進んでください。"),
    (1.4, "目的地に到着しました。"),
)
GUIDANCE_TRANSLATIONS = {
    "zh": (
        "请直走大约十米。",
        "有行人经过，请停下等候。",
        "可以继续了。请直走大约五米。",
        "请向左转。",
        "请继续直走大约三米。",
        "已到达目的地。",
    ),
    "en": (
        "Go straight for about ten meters.",
        "Someone is passing. Please stop and wait.",
        "You can continue now. Go straight for about five meters.",
        "Please turn left.",
        "Continue straight for about three meters.",
        "You have arrived at your destination.",
    ),
}
# The Japanese voice misreads Latin letters. The Chinese and English voices read them as written.
SPEECH_LETTERS = {"A": "エー", "B": "ビー"}
ROBOT_READING = "ゴーツー"
SPEECH_TOKEN = re.compile(
    r"(?P<prefix>地点[ \t　]*)?(?P<label>[A-Za-z0-9_Ａ-Ｚａ-ｚ０-９＿]+)(?P<suffix>[ \t　]*地点)?"
)


def _spoken_text(text, language):
    if language != "ja":
        return text

    def pronounce(match):
        label = unicodedata.normalize("NFKC", match["label"])
        is_place = match["prefix"] or match["suffix"]
        if label.casefold() == "go2" and not is_place:
            return ROBOT_READING
        reading = SPEECH_LETTERS.get(label)
        if not reading:
            return match[0]
        return f"{reading}の地点" if is_place else reading

    return SPEECH_TOKEN.sub(pronounce, text)


class RequestError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


class DemoSession:
    """Keep one dialogue and one in-progress browser operation on the event loop."""

    def __init__(self, destinations, client, *, go2_audio=None, listener=None):
        self.destinations = destinations
        self.client = client
        self.go2_audio = go2_audio
        self.listener = listener
        self.play_audio = self._play_on_go2 if go2_audio is not None else self._play_in_browser
        self.dialogue = None
        self.operation = None
        self.record_stop = None
        self.playback = None
        self.guidance_state = None
        self.guidance_audio = {}
        self.events = []

    def _emit(self, event_type, **fields):
        self.events.append({"type": event_type, **fields})

    def _busy(self):
        return self.operation is not None and not self.operation.done()

    def _asleep(self):
        return self.dialogue is None or self.dialogue.state == State.COMPLETE

    def _state(self):
        if self.guidance_state is not None:
            return self.guidance_state
        if self.listener is not None and self._asleep():
            return "standby"
        return self.dialogue.state.value if self.dialogue else "idle"

    async def get_events(self):
        events, self.events = self.events, []
        if not events and not self._busy():
            return [{"type": "state", "state": self._state()}]
        return events

    async def start(self):
        if self._busy() or (self.dialogue and self.dialogue.state != State.COMPLETE):
            raise RequestError(HTTPStatus.CONFLICT, "対話はすでに始まっています。")
        self.guidance_state = None
        self.dialogue = Dialogue(self.destinations, self.client.chat, self._speak, self._submit)
        self.operation = asyncio.create_task(self._run(self.dialogue.prompt()))
        return {"ok": True}

    async def reset(self):
        """Drop the conversation at any point and wait for a new one."""
        if self.dialogue is not None and self.dialogue.state == State.UNKNOWN:
            raise RequestError(HTTPStatus.CONFLICT, "送信結果を確認してから、デモサーバーを再起動してください。")
        if self._busy():
            self.operation.cancel()
            await asyncio.gather(self.operation, return_exceptions=True)
        self.operation = self.dialogue = self.guidance_state = self.record_stop = None
        # Whatever the page has not yet received belongs to the conversation that was dropped.
        self.events = [{"type": "reset"}]
        return {"ok": True}

    def _require_turn(self):
        if self._busy() or not self.dialogue or self.dialogue.state not in {State.CHOOSE, State.CONFIRM}:
            raise RequestError(HTTPStatus.CONFLICT, "録音できる状態になるまでお待ちください。")

    async def turn(self, recording, media_type):
        if self.go2_audio is not None:
            raise RequestError(HTTPStatus.CONFLICT, "Go2のマイクで録音してください。")
        self._require_turn()
        audio_format = AUDIO_FORMATS.get(media_type)
        if not audio_format:
            raise RequestError(HTTPStatus.UNSUPPORTED_MEDIA_TYPE, "この録音形式には対応していません。")
        if not recording:
            raise RequestError(HTTPStatus.BAD_REQUEST, "録音が空です。")
        received_at = time.monotonic()
        self.operation = asyncio.create_task(self._run(self._transcribe_turn(recording, audio_format, received_at)))
        return {"ok": True}

    async def start_recording(self):
        if self.go2_audio is None:
            raise RequestError(HTTPStatus.CONFLICT, "Go2のマイクは無効です。")
        self._require_turn()
        self.record_stop = asyncio.Event()
        self._emit("state", state="opening_mic")
        self.operation = asyncio.create_task(self._run(self._record_turn(self.record_stop)))
        return {"ok": True}

    async def stop_recording(self):
        if self.record_stop is not None:
            self.record_stop.set()
        return {"ok": True}

    async def hear(self, pcm):
        """Take the next piece of the open microphone stream and act on a finished utterance."""
        if self.listener is None:
            raise RequestError(HTTPStatus.CONFLICT, "ウェイクワードは無効です。")
        mode = None
        if not self._busy():
            if self._asleep():
                mode = "wake"
            elif self.dialogue.state in {State.CHOOSE, State.CONFIRM}:
                mode = "turn"
        heard = self.listener.feed(pcm, mode)
        if heard is not None:
            if heard.kind == "wake":
                work = self._check_wake(heard.audio)
            elif heard.kind == "turn":
                work = self._hear_turn(heard.audio, time.monotonic())
            else:
                work = self._sleep()
            self.operation = asyncio.create_task(self._run(work))
        return {"ok": True, "speech": self.listener.speaking, "busy": self._busy()}

    async def played(self, playback_id, ok):
        if not self.playback or playback_id != self.playback[0] or self.playback[1].done():
            raise RequestError(HTTPStatus.CONFLICT, "この再生はすでに終了しています。")
        self.playback[1].set_result(ok)
        return {"ok": True}

    async def _record_turn(self, stop):
        try:
            recording = await self.go2_audio.record(stop, lambda: self._emit("state", state="recording"))
            received_at = time.monotonic()
        finally:
            self.record_stop = None
        self._emit("state", state=State.PROCESSING.value)
        await self._transcribe_turn(recording, "wav", received_at)

    async def _check_wake(self, recording):
        self._emit("state", state="checking")
        transcript = await self.client.transcribe(recording, "wav")
        if not self.listener.wake_word.matches(transcript):
            if transcript.strip():
                self._emit("heard", text=transcript)
            return
        self.guidance_state = None
        self.dialogue = Dialogue(self.destinations, self.client.chat, self._speak, self._submit, open_microphone=True)
        self._emit("wake", text=transcript)
        await self.dialogue.prompt()

    async def _hear_turn(self, recording, received_at):
        self._emit("state", state=State.PROCESSING.value)
        if not await self._transcribe_turn(recording, "wav", received_at):
            self.listener.ignored()

    async def _sleep(self):
        try:
            await self._speak(MESSAGES[self.dialogue.language]["sleep"])
        finally:
            self.dialogue = None

    async def _transcribe_turn(self, recording, audio_format, received_at):
        """Run one spoken turn. Return False when nothing in it was meant for Go2."""
        transcript = await self.client.transcribe(recording, audio_format)
        if not transcript.strip():
            self._emit("error", text=MESSAGES[self.dialogue.language]["unheard"])
            return False
        self._emit("transcript", text=transcript)
        if not await self.dialogue.on_text(transcript, received_at=received_at):
            self._emit("ignored")
            return False
        if self.dialogue.state == State.COMPLETE:
            await self._play_guidance()
        return True

    async def _run(self, work):
        try:
            await work
        except RuntimeError as error:
            self._emit("error", text=str(error))
        finally:
            self._emit("state", state=self._state())
            self._emit("ready")

    async def _speak(self, text):
        try:
            language = self.dialogue.language
            audio = await self.client.synthesize(_spoken_text(text, language), language=language)
            await self._play_audio(text, audio)
        except RuntimeError as error:
            self._emit("error", text=str(error))
            raise

    async def _play_guidance(self):
        self.guidance_state = "guiding"
        self._emit("state", state=self._state())
        language = self.dialogue.language
        texts = GUIDANCE_TRANSLATIONS.get(language, tuple(text for _, text in GUIDANCE_CUES))
        cues = tuple((delay, text) for (delay, _), text in zip(GUIDANCE_CUES, texts))
        try:
            if language not in self.guidance_audio:
                audio = await asyncio.gather(
                    *(self.client.synthesize(text, language=language) for _, text in cues),
                    return_exceptions=True,
                )
                for clip in audio:
                    if isinstance(clip, BaseException):
                        raise clip
                self.guidance_audio[language] = audio
            for (delay, text), clip in zip(cues, self.guidance_audio[language]):
                await asyncio.sleep(delay)
                await self._play_audio(text, clip)
        except RuntimeError:
            self.guidance_state = "guidance_failed"
            raise
        self.guidance_state = None

    async def _play_audio(self, text, audio):
        self._emit("state", state=self._state())
        await self.play_audio(text, audio)

    async def _play_on_go2(self, text, audio):
        self._emit("speech", text=text)
        await self.go2_audio.play(audio)

    async def _play_in_browser(self, text, audio):
        playback_id = uuid4().hex
        acknowledgment = asyncio.get_running_loop().create_future()
        self.playback = playback_id, acknowledgment
        self._emit("speech", id=playback_id, text=text, audio=b64encode(audio).decode("ascii"))
        try:
            ok = await asyncio.wait_for(acknowledgment, PLAYBACK_TIMEOUT)
        except asyncio.TimeoutError:
            ok = False
        finally:
            self.playback = None
        if not ok:
            raise RuntimeError("音声の再生を確認できませんでした。")

    async def _submit(self, destination, request_id):
        self._emit("destination", destination=asdict(destination), request_id=request_id)
        return "accepted"


def _make_handler(session, loop, page):
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            self.request.settimeout(10)
            super().setup()

        def log_message(self, format, *args):
            pass

        def _send(self, status, content_type, data):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, status, payload):
            self._send(status, "application/json; charset=utf-8", json.dumps(payload, ensure_ascii=False).encode())

        def _check_origin(self, *, require_origin=False):
            host = self.headers.get("Host")
            hosts = {"127.0.0.1", "localhost"}
            if self.server.server_port != 80:
                hosts = {f"{value}:{self.server.server_port}" for value in hosts}
            origin = self.headers.get("Origin")
            fetch_site = self.headers.get("Sec-Fetch-Site")
            if (
                host not in hosts
                or fetch_site in {"cross-site", "same-site"}
                or ((require_origin or origin) and origin != f"http://{host}")
            ):
                raise RequestError(HTTPStatus.FORBIDDEN, "このページからの要求は許可されていません。")

        def _call(self, coroutine):
            future = asyncio.run_coroutine_threadsafe(coroutine, loop)
            try:
                return future.result(5)
            except FutureTimeout:
                future.cancel()
                raise RequestError(HTTPStatus.SERVICE_UNAVAILABLE, "しばらくしてからもう一度お試しください。") from None

        def _body(self, max_bytes):
            try:
                size = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                size = -1
            if size < 0:
                raise RequestError(HTTPStatus.BAD_REQUEST, "要求のサイズが無効です。")
            if size > max_bytes:
                raise RequestError(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, "録音が長すぎます。")
            try:
                body = self.rfile.read(size)
            except TimeoutError:
                raise RequestError(HTTPStatus.REQUEST_TIMEOUT, "要求を受信できませんでした。") from None
            if len(body) != size:
                raise RequestError(HTTPStatus.BAD_REQUEST, "要求を最後まで受信できませんでした。")
            return body

        def _acknowledge_playback(self):
            try:
                data = json.loads(self._body(1024))
                if not isinstance(data["id"], str) or not isinstance(data["ok"], bool):
                    raise ValueError
            except (ValueError, TypeError, KeyError):
                raise RequestError(HTTPStatus.BAD_REQUEST, "再生結果が無効です。") from None
            return self._call(session.played(data["id"], data["ok"]))

        def do_GET(self):
            try:
                self._check_origin()
                if self.path == "/":
                    self._send(HTTPStatus.OK, "text/html; charset=utf-8", page)
                elif self.path == "/events":
                    self._json(HTTPStatus.OK, self._call(session.get_events()))
                else:
                    raise RequestError(HTTPStatus.NOT_FOUND, "ページが見つかりません。")
            except RequestError as error:
                self._json(error.status, {"error": str(error)})

        def do_POST(self):
            try:
                self._check_origin(require_origin=True)
                if self.path == "/start":
                    self._body(1024)
                    response = self._call(session.start())
                elif self.path == "/reset":
                    self._body(1024)
                    response = self._call(session.reset())
                elif self.path == "/record/start":
                    self._body(1024)
                    response = self._call(session.start_recording())
                elif self.path == "/record/stop":
                    self._body(1024)
                    response = self._call(session.stop_recording())
                elif self.path == "/audio":
                    pcm = self._body(MAX_STREAM_BYTES)
                    if len(pcm) % 2:
                        raise RequestError(HTTPStatus.BAD_REQUEST, "音声データが無効です。")
                    response = self._call(session.hear(pcm))
                elif self.path == "/turn":
                    recording = self._body(MAX_RECORDING_BYTES)
                    response = self._call(session.turn(recording, self.headers.get_content_type()))
                elif self.path == "/played":
                    response = self._acknowledge_playback()
                else:
                    raise RequestError(HTTPStatus.NOT_FOUND, "ページが見つかりません。")
                self._json(HTTPStatus.OK, response)
            except RequestError as error:
                self._json(error.status, {"error": str(error)})

    return Handler


async def _serve(port, destinations, client, audio_context=None, wake_word=None):
    page = Path(__file__).with_name("demo.html").read_bytes()
    async with (audio_context if audio_context is not None else nullcontext()) as go2_audio:
        wake_listener = None
        if go2_audio is not None:
            page = page.replace(b'data-audio="pc"', b'data-audio="go2"', 1)
        elif wake_word is not None:
            wake_listener = WakeListener(wake_word)
            page = page.replace(b'data-wake=""', f'data-wake="{escape(wake_word.prompt)}"'.encode(), 1)
        session = DemoSession(destinations, client, go2_audio=go2_audio, listener=wake_listener)
        handler = _make_handler(session, asyncio.get_running_loop(), page)
        with ThreadingHTTPServer(("127.0.0.1", port), handler) as server:
            listener = Thread(target=server.serve_forever, daemon=True)
            listener.start()
            print(f"Go2 voice demo: http://127.0.0.1:{server.server_port}", flush=True)
            try:
                await asyncio.Event().wait()
            finally:
                server.shutdown()
                listener.join()
                if session.operation is not None and not session.operation.done():
                    session.operation.cancel()
                    await asyncio.gather(session.operation, return_exceptions=True)


def serve(port, destinations, client, *, audio_context=None, wake_word=None):
    """Run the single-user browser demo until interrupted.

    With `wake_word`, the PC microphone stays open and the dialogue starts when the wake word is heard.
    """
    async def run():
        loop = asyncio.get_running_loop()
        task = loop.create_task(_serve(port, destinations, client, audio_context, wake_word))
        previous = signal.signal(signal.SIGINT, lambda *_: loop.call_soon_threadsafe(task.cancel))
        try:
            await task
        except asyncio.CancelledError:
            pass
        finally:
            signal.signal(signal.SIGINT, previous)

    asyncio.run(run())
