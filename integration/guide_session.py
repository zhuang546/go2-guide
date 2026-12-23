"""Go2案内の音声セッション：目的地を決める音声対話と、走行中の案内の読み上げを1つのプロセスで行う。

Go2のWebRTCは同時に1接続なので、対話の声も走行中の案内もこのプロセスだけがGo2へ送る。
`ros2 run go2_guide guide D10`（目的地を付けない待機）が自動で起動する。単体でも動かせる。

  python -m integration.guide_session check               # キー・案内音声・行き先の設定を確認
  python -m integration.guide_session run --sink local    # 声はブラウザーで再生（Go2のスピーカーを使わない）

流れ：
  待機 → 呼びかけ（「Hey Jarvis」。openWakeWord）→ 行き先の対話と確認 → /go2_nav/destination へ送信 →
  案内中（/navigation/announcement を読み上げる。マイクは聞かない）→ 到着・中止 → 待機

- マイクはPC（ブラウザーの画面 http://127.0.0.1:8765 ）。画面のテキスト欄でも同じ対話ができる。
- 行き先の名前とマット番号は integration/guide_places.json。対話の言語もここで決める（既定は日本語のみ。
  走行中の案内が日本語のWAVだけのため）。
- 対話は interaction/LLM（Dialogue・DemoSession）、案内の選び方と音声ファイルは integration/guide_voice.py を使う。
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import os
import re
import signal
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path

from integration.guide_voice import PHRASES, cache_path, missing_audio, openrouter_key, select_next
from interaction.LLM.browser import DemoSession, _spoken_text, host, page
from interaction.LLM.dialogue import Destination, State
from interaction.LLM.speech import MESSAGES, destination_name
from interaction.LLM.wake import WakeListener, WakeWord

REPO = Path(__file__).resolve().parents[1]
PLACES = Path(__file__).with_name("guide_places.json")
MAT_DIR = REPO / "navigation/ros2_ws/src/go2_mat_navigation"
SINKS = ("go2", "local", "none")

# /go2_nav/status（go2_mat_navigation/destination_node.py）の状態の分類。
ACCEPTED = frozenset({"planning", "planned", "navigating", "plan_complete", "arrived"})
REFUSED = frozenset({"rejected", "rejected_busy"})
FINISHED = frozenset({"arrived", "plan_complete", "failed", "canceled", "rejected_by_server", "cancel_unconfirmed"})
ECHO_LENGTH = 8        # Go2自身の声とみなす、直前のGo2の発話との一致の長さ[文字]。「トイレ」などの短い返事は残す
REPLY_TIMEOUT = 5.0    # 目的地を送ってから、ナビゲーションの返事（planning／rejected）を待つ時間[s]
FINAL_WAIT = 20.0      # 到着・中止の案内を読み終えるのを待つ時間[s]
WATCH_PERIOD = 1.0     # Go2との接続とナビゲーションを確かめる間隔[s]
MAX_EVENTS = 200       # 画面が開いていない間にためておくイベントの上限
# 日本語だけの対話で使う音声認識（interaction/LLM/.env の OPENROUTER_STT_MODEL で変更できる）。2026-12-16の実機で、
# 既定のgpt-4o-mini-transcribeは言語の指定に従わず「ロボット」を「Robotto」「Hej, roboto.」「阿婆家」と書き、
# openai/whisper-large-v3は日本語で書くが、無音や雑音に「ありがとうございました」などを作り出した。
JA_STT_MODEL = "elevenlabs/scribe-v2"
# 音声認識が無音・雑音から作り出しやすい文。これだけの発話は聞こえなかったものとして扱う。
NOISE_PHRASES = frozenset({"ありがとうございました", "ありがとうございます", "ご視聴ありがとうございました",
                           "ご視聴ありがとうございます", "ご清聴ありがとうございました", "ご清聴ありがとうございます"})
# 呼びかけを聞き分けるopenWakeWordのモデル（interaction/LLM/hotword.py。英語の呼びかけのみ）。
# interaction/LLM/.env の WAKE_MODEL で選ぶ（例 hey_jarvis、alexa、複数はカンマ区切り。off で音声認識による判定に戻す）。
WAKE_MODELS = "hey_jarvis,alexa"
# 端末とログ（go2_mat_navigation/logs/guide_session_*.log）に残すイベント。対話の流れを後から追えるようにする。
LOGGED = {"wake": "呼びかけ", "heard": "聞こえた声（呼びかけではない）", "transcript": "利用者", "speech": "Go2",
          "ignored": "（Go2への話しかけではないと判断）", "error": "エラー", "navigation": "ナビゲーション"}

NAVIGATION_TEXT = {
    "planning": "経路を計画しています",
    "planned": "経路を計算しました",
    "navigating": "目的地に向かっています",
    "arrived": "目的地に到着しました",
    "plan_complete": "経路の計算が完了しました（計画のみ。Go2は動きません）",
    "failed": "目的地に到着できませんでした",
    "canceling": "停止・取消中です",
    "canceled": "案内を中止しました",
    "rejected": "指示を実行できません",
    "rejected_busy": "移動・計画中のため、新しい指示を受け付けません",
    "rejected_by_server": "Nav2が指示を受け付けませんでした",
    "cancel_unconfirmed": "停止を確認できません。実機の停止を確かめてから起動し直してください",
    "offline": "ナビゲーションが起動していません",
    "no_reply": "ナビゲーションから返事がないため、指示を取り消しました",
}


@dataclass(frozen=True)
class Places:
    """音声対話で選べる行き先と、それぞれのマット番号、対話に使う言語。"""
    destinations: tuple[Destination, ...]
    mats: dict[str, str]
    languages: tuple[str, ...]


def mat_registry():
    """マット地図の目的地一覧（navigationのDestinationRegistry）。ROS不要。"""
    if str(MAT_DIR) not in sys.path:
        sys.path.insert(0, str(MAT_DIR))
    from map_model import DestinationRegistry
    return DestinationRegistry(MAT_DIR / "mat_map" / "config" / "destinations.json")


def load_places(path: Path = PLACES, registry=None) -> Places:
    """行き先の設定を読み、マット番号が走行用地図に登録されていることを確かめる。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    registry = registry or mat_registry()
    languages = tuple(data.get("languages") or ("ja",))
    if any(language not in MESSAGES for language in languages):
        raise ValueError(f"languagesは {'・'.join(MESSAGES)} から選んでください")
    destinations, mats = [], {}
    for entry in data.get("places") or ():
        place, name = str(entry["id"]).strip(), str(entry["name"]).strip()
        if not place or not name or place in mats:
            raise ValueError(f"行き先のidとnameは空にせず、idを重複させないでください: {entry}")
        point = registry.resolve(str(entry["mat"]))  # 未登録・走行できないマットはここで断る
        aliases = tuple(str(alias) for alias in entry.get("aliases", ()))
        destinations.append(Destination(place, name, aliases, x=point["x"], y=point["y"], yaw=point["yaw"]))
        mats[place] = point["id"]
    if not destinations:
        raise ValueError("placesに行き先を1つ以上書いてください")
    return Places(tuple(destinations), mats, languages)


def fixed_phrases(destinations, language):
    """対話でそのまま使う決まった文（挨拶・確認の質問・受付など）。音声を先に作っておくために使う。"""
    messages = MESSAGES[language]
    names = [destination_name(language, place.name, place.id) for place in destinations]
    joined = " and " if language == "en" else None
    texts = [messages["greeting"].format(names=(joined or "と、").join(names)),
             messages["list"].format(names=(joined or "、").join(names))]
    for name in names:
        texts += [messages["confirm"].format(name=name), messages["accepted"].format(name=name)]
    return texts + [messages[key] for key in ("retry", "unheard", "canceled", "rejected", "unknown", "sleep")]


def clean_transcript(text: str) -> str:
    """音声認識の結果から、音の説明（「(拍手)」「[音楽]」など）と、雑音から作り出された決まり文句を除く。"""
    text = re.sub(r"[（(\[［【][^）)\]］】]*[）)\]］】]|♪", "", text).strip()
    return "" if re.sub(r"[\W_]", "", text) in NOISE_PHRASES else text


class SpeechCache:
    """同じ文の音声合成を繰り返さない。決まった文を待たせずに話すため、OpenRouterのクライアントにかぶせて使う。

    音声認識の結果もここで整える（clean_transcript）。
    """

    def __init__(self, client, limit: int = 64):
        self._client, self._limit = client, limit
        self._audio: dict[tuple[str, str], bytes] = {}

    def __getattr__(self, name):
        return getattr(self._client, name)  # chat・transcribeなどはそのまま

    async def transcribe(self, recording, audio_format):
        return clean_transcript(await self._client.transcribe(recording, audio_format))

    async def synthesize(self, text, *, language="ja"):
        key = (language, text)
        if key not in self._audio:
            audio = await self._client.synthesize(text, language=language)
            if len(self._audio) >= self._limit:
                self._audio.pop(next(iter(self._audio)))
            self._audio[key] = audio
        return self._audio[key]

    async def warm(self, texts, language) -> int:
        """textsの音声を先に作る。作れた数を返す（失敗した文は、使うときに改めて作る）。"""
        results = await asyncio.gather(
            *(self.synthesize(text, language=language) for text in texts), return_exceptions=True)
        return sum(not isinstance(result, BaseException) for result in results)


class Go2Speaker:
    """Go2のスピーカー。対話の声（TTSのMP3）と案内（事前に作ったWAV）を、1つのWebRTC接続の音声トラックで流す。"""

    WARMUP = 4.0  # 接続直後に送った音声は先頭が欠ける（go2_stream.pyの実測）ので、最初の再生まで空ける時間[s]
    LAG = 0.8     # 送り終えてからGo2で鳴り終わるまで[s]。利用者の返事を聞き始める前にこれだけ待つ

    def __init__(self, files, volume: float = 1.0):
        from integration.go2_stream import Go2StreamSink
        self.sink = Go2StreamSink(files)
        self.volume = volume
        self.connected_at = 0.0

    async def __aenter__(self):
        await self.sink.__aenter__()
        self.connected_at = time.monotonic()
        self.sink.pcm = {name: self._scaled(samples) for name, samples in self.sink.pcm.items()}
        return self

    async def __aexit__(self, *exc):
        return await self.sink.__aexit__(*exc)

    def check(self) -> None:
        self.sink.check()

    def _scaled(self, samples):
        if self.volume == 1.0:
            return samples
        import numpy as np
        return np.clip(np.round(samples.astype(np.float32) * self.volume), -32768, 32767).astype(np.int16)

    async def _settled(self):
        wait = self.connected_at + self.WARMUP - time.monotonic()
        if wait > 0:
            await asyncio.sleep(wait)

    async def play(self, audio: bytes) -> None:
        """対話の声（MP3）を流し、Go2で鳴り終わるまで待つ。"""
        from integration.go2_stream import decode_audio
        try:
            samples = await asyncio.to_thread(decode_audio, audio)
        except ValueError as exc:
            raise RuntimeError(f"Go2で音声を再生できませんでした（{exc}）。") from exc
        await self._settled()
        await self.sink.play_pcm(self._scaled(samples), tail=self.LAG)

    async def play_clip(self, path: Path) -> None:
        """案内のWAVを流す。"""
        await self._settled()
        await self.sink.play(path)


class SilentSpeaker:
    """どこにも再生しない（--sink none。画面の文字とROSの状態だけで確認する）。"""

    def check(self) -> None:
        pass

    async def play(self, audio: bytes) -> None:
        await asyncio.sleep(0)

    async def play_clip(self, path: Path) -> None:
        await asyncio.sleep(0)


class NavigationLink:
    """ROS 2側の窓口：目的地の送信と取消、走行状態と案内の受信、音声の状態の配信。"""

    def __init__(self, loop, *, announcement_topic: str, voice_status_topic: str):
        import rclpy
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Bool, String

        self._rclpy, self._Bool, self._String = rclpy, Bool, String
        self._loop, self._announcement_topic = loop, announcement_topic
        self._voice_status = None
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("guide_session")
        self._destination = self.node.create_publisher(String, "/go2_nav/destination", 10)
        self._cancel = self.node.create_publisher(Bool, "/go2_nav/cancel", 10)
        self._voice = self.node.create_publisher(String, voice_status_topic, 10)

    def start(self, on_status, on_announcement, voice_status) -> None:
        """受信と状態の配信を始める。on_status・on_announcementはイベントループ上で呼ぶ。voice_status()は配信する状態。"""
        def forward(callback):
            def receive(message):
                try:
                    data = json.loads(message.data)
                except (TypeError, ValueError):
                    return
                if isinstance(data, dict):
                    with contextlib.suppress(RuntimeError):  # 終了処理でループが閉じた後
                        self._loop.call_soon_threadsafe(callback, data)
            return receive

        self._voice_status = voice_status
        self.node.create_subscription(self._String, "/go2_nav/status", forward(on_status), 10)
        self.node.create_subscription(self._String, self._announcement_topic, forward(on_announcement), 10)
        self.node.create_timer(1.0, self.publish_voice_status)
        threading.Thread(target=self._rclpy.spin, args=(self.node,), daemon=True).start()

    def publish_voice_status(self) -> None:
        if self._voice_status is not None:
            self._voice.publish(self._String(data=json.dumps(self._voice_status(), ensure_ascii=False)))

    def send(self, mat: str, request_id: str) -> bool:
        """目的地（マット番号）を送る。受け取るナビゲーションがなければ送らずにFalse。"""
        if self._destination.get_subscription_count() == 0:
            return False
        self._destination.publish(self._String(data=json.dumps({"destination": mat, "request_id": request_id})))
        return True

    def cancel(self) -> None:
        self._cancel.publish(self._Bool(data=True))

    def online(self) -> bool:
        return self.node.count_publishers("/go2_nav/status") > 0

    def close(self) -> None:
        self.node.destroy_node()
        self._rclpy.try_shutdown()


@dataclass
class Trip:
    """対話から送った1件の目的地。"""
    request_id: str
    mat: str
    reply: asyncio.Future  # ナビゲーションの返事（"accepted" / "rejected"）
    ended: asyncio.Future  # 走行の最後の状態（dict）


class GuideSession(DemoSession):
    """ブラウザーの音声対話（DemoSession）を実際のナビゲーションにつなぎ、走行中の案内も読み上げる。"""

    def __init__(self, places: Places, client, link, *, speaker=None, listener=None, sink: str = "local"):
        super().__init__(places.destinations, client, listener=listener, speaker=speaker,
                         languages=places.languages)
        self.places, self.link = places, link
        self._trip: Trip | None = None
        self._voice = asyncio.Lock()        # 対話の声と案内を重ねない
        self._pending: list[dict] = []      # 読み上げ待ちの案内 {key, priority, t}
        self._more = asyncio.Event()
        self._playing: str | None = None
        self._refused_at = float("-inf")
        self._said: list[str] = []          # Go2が直前に話した文（自分の声を返事と取り違えないため）
        self._polled_at = float("-inf")
        self._status_lock = threading.Lock()
        self._status = {"ready": False, "state": "connecting", "sink": sink, "playing": None, "pending": 0,
                        "last_played": None, "played_count": 0, "error": None}

    # ---- 音声の状態（/navigation/voice_status。走行側が準備完了と生存の確認に使う） ----

    def voice_status(self) -> dict:
        with self._status_lock:
            return dict(self._status, pending=len(self._pending))

    def _set_status(self, **fields) -> None:
        with self._status_lock:
            self._status.update(fields)
        self.link.publish_voice_status()

    def ready(self) -> None:
        self._set_status(ready=True, state="ready")

    def use_browser(self, error: BaseException) -> None:
        """Go2のスピーカーが使えないとき、この後の声を対話の画面（PC）で再生する。音声の不調だけで走行を止めない。"""
        if self.speaker is None:
            return
        self.speaker, self.play_audio = None, self._play_in_browser
        self._set_status(sink="local", error=f"{type(error).__name__}: {error}")
        self._emit("error", text=f"Go2のスピーカーを使えないため、この画面で再生します（{error}）。")

    def failed(self, error: BaseException) -> None:
        self._set_status(ready=False, state="error", error=f"{type(error).__name__}: {error}")

    # ---- 画面とのやりとり ----

    def _emit(self, event_type, **fields):
        super()._emit(event_type, **fields)
        del self.events[:-MAX_EVENTS]
        if event_type in LOGGED:
            self._log(f"{LOGGED[event_type]}: {fields.get('text', '')}".rstrip(": "))
        elif event_type == "destination":
            self._log(f"目的地: {fields['destination']['name']}（{fields.get('target')}） request_id={fields['request_id']}")

    @staticmethod
    def _log(text) -> None:
        print(f"[対話 {time.strftime('%H:%M:%S')}] {text}", flush=True)

    async def get_events(self):
        self._polled_at = time.monotonic()
        return await super().get_events()

    def _page_open(self) -> bool:
        return time.monotonic() - self._polled_at < 3.0

    def _listening_for(self):
        # 案内を読み上げる間は聞かない（Go2の声をPCのマイクが拾い、呼びかけや返事と取り違えるため）。
        if self._playing is not None or (self._pending and self._may_announce()):
            return None
        return super()._listening_for()

    async def reset(self):
        """対話をやめて待機に戻る。案内中なら走行も取り消す（走行側が中止を読み上げる）。"""
        if self._trip is not None:
            self.link.cancel()
        response = await super().reset()
        self._trip = None
        return response

    # ---- 対話 → ナビゲーション ----

    async def _play_audio(self, text, audio):
        self._said = [*self._said[-2:], text]
        async with self._voice:
            try:
                await super()._play_audio(text, audio)
            except RuntimeError as error:
                if self.speaker is None:
                    raise
                self.use_browser(error)
                await super()._play_audio(text, audio)

    def _echo(self, transcript) -> bool:
        """マイクが拾ったGo2自身の声か（Go2の再生が遅れると、話し終えたはずの声が返事として届く）。"""
        def bare(text):
            return re.sub(r"[\W_]", "", text)
        # Whisperは雑音や声の切れ端に「ありがとうございました」を付け足すことがある。
        heard = re.sub(r"(ご視聴)?ありがとうございました", "", bare(transcript))
        return len(heard) >= ECHO_LENGTH and any(heard in bare(said) for said in self._said)

    async def _turn(self, transcript, received_at):
        if self._echo(transcript):
            self._log(f"（Go2自身の声と判断して無視）: {transcript}")
            return False
        heard = await super()._turn(transcript, received_at)
        if self.dialogue is not None and self.dialogue.state == State.UNKNOWN:
            # 返事がなかった指示は_submitで取り消してある。待機に戻り、呼びかけからやり直せるようにする。
            self.dialogue = None
        return heard

    async def _submit(self, destination, request_id):
        """確認できた行き先をナビゲーションへ送り、この指示への返事を待つ。"""
        mat = self.places.mats[destination.id]
        self._emit("destination", destination=asdict(destination), request_id=request_id, target=mat)
        loop = asyncio.get_running_loop()
        trip = self._trip = Trip(request_id, mat, loop.create_future(), loop.create_future())
        if not self.link.send(mat, request_id):
            self._trip = None
            self._show_navigation("offline")
            return "rejected"
        try:
            outcome = await asyncio.wait_for(trip.reply, REPLY_TIMEOUT)
        except asyncio.TimeoutError:
            # 受け付けられたか分からない。後から動き出さないよう取り消してから、利用者に伝える。
            self.link.cancel()
            self._trip = None
            self._show_navigation("no_reply")
            return "unknown"
        if outcome != "accepted":
            self._trip = None
        return outcome

    def on_status(self, data: dict) -> None:
        """/go2_nav/status。対話から送った指示への返事と結果を拾い、画面にも出す。"""
        state, trip = data.get("state"), self._trip
        if trip is not None:
            if state in REFUSED and data.get("rejected_request_id") == trip.request_id:
                if trip.reply.done():  # 受け付けた後で断られた（まれ）。案内は終わり
                    self._end(trip, data)
                else:
                    # 「案内を開始できませんでした」は対話が伝えるので、走行側の同じ案内は読まない。
                    self._refused_at = time.monotonic()
                    self._pending[:] = [item for item in self._pending if item["key"] != "start_failed"]
                    trip.reply.set_result("rejected")
            elif data.get("request_id") == trip.request_id and state in ACCEPTED | FINISHED:
                if not trip.reply.done():
                    trip.reply.set_result("accepted")
                if state in FINISHED:
                    self._end(trip, data)
        self._show_navigation(state, data)

    @staticmethod
    def _end(trip: Trip, data: dict) -> None:
        if not trip.ended.done():
            trip.ended.set_result(data)

    def _show_navigation(self, state, data=None) -> None:
        text = NAVIGATION_TEXT.get(state)
        if text is None:
            return
        data = data or {}
        if state == "planned" and isinstance(data.get("path_length_m"), (int, float)):
            text += f"（約{data['path_length_m']:.1f} m）"
        if data.get("reason"):
            text += f"：{data['reason']}"
        self._emit("navigation", state=state, text=text)

    async def _play_guidance(self):
        """案内を依頼した後、到着・中止まで待つ。案内はannounce()が読み上げ、その間マイクは聞かない。"""
        trip = self._trip
        if trip is None:
            return
        self.guidance_state = "guiding"
        self._emit("state", state=self._state())
        self._more.set()
        try:
            await trip.ended
            # 到着・中止の案内が届いて読み終わるまで、待機に戻らない。
            await asyncio.sleep(0.5)
            until = time.monotonic() + FINAL_WAIT
            while (self._pending or self._playing is not None) and time.monotonic() < until:
                await asyncio.sleep(0.1)
        finally:
            if self._trip is trip:
                self._trip = None
            self.guidance_state = None

    # ---- 走行中の案内の読み上げ ----

    def on_announcement(self, data: dict) -> None:
        """/navigation/announcement（go2_perceptionのguide_hud）。読み上げ待ちに加える。"""
        key = data.get("key")
        if key not in PHRASES:
            return
        now = time.monotonic()
        if key == "start_failed" and now - self._refused_at < 3.0:
            return
        self._pending.append({"key": key, "priority": int(data.get("priority") or 0), "t": now})
        self._more.set()

    def _may_announce(self) -> bool:
        # 対話の途中は読まない。その間に届いた案内は、古くなったものからselect_nextが捨てる。
        return self.guidance_state == "guiding" or self._asleep()

    async def announce(self) -> None:
        """読み上げ待ちの案内を順に再生する。"""
        while True:
            with contextlib.suppress(asyncio.TimeoutError):
                await asyncio.wait_for(self._more.wait(), 0.5)
            self._more.clear()
            while self._may_announce() and (item := select_next(self._pending, time.monotonic())) is not None:
                await self._play_clip(item["key"])

    async def _clip_on_go2(self, key: str) -> bool:
        """案内をGo2のスピーカーで流す。使えなければFalse（途中で切れた場合は、以後ずっと画面で再生する）。"""
        if self.speaker is None:
            return False
        self._emit("speech", text=PHRASES[key])
        try:
            await self.speaker.play_clip(cache_path(key))
        except RuntimeError as error:
            self.use_browser(error)
            return False
        return True

    async def _play_clip(self, key: str) -> None:
        text = PHRASES[key]
        async with self._voice:
            self._playing = key
            self._set_status(playing=key)
            try:
                if await self._clip_on_go2(key):
                    pass
                elif self._page_open():
                    try:
                        await self._play_in_browser(text, cache_path(key).read_bytes(), "audio/wav")
                    except RuntimeError as error:
                        self._emit("error", text=str(error))
                else:
                    self._emit("speech", text=text)  # 画面が開いていない。文字だけ残す
            finally:
                self._playing = None
                self._set_status(playing=None)
        with self._status_lock:
            self._status.update(last_played=key, played_count=self._status["played_count"] + 1)
        self.link.publish_voice_status()

    # ---- 常駐の仕事 ----

    async def watch(self) -> None:
        """Go2との接続とナビゲーションを見張る。接続が切れたら画面の音声に替え、ナビゲーションが消えたら案内中を解く。"""
        missing = 0
        while True:
            await asyncio.sleep(WATCH_PERIOD)
            if self.speaker is not None:
                try:
                    self.speaker.check()
                except RuntimeError as error:
                    self.use_browser(error)
            trip = self._trip
            if trip is None or not trip.reply.done() or self.link.online():
                missing = 0
                continue
            missing += 1
            if missing >= 3:
                self._end(trip, {"state": "offline"})
                self._show_navigation("offline")

    async def warm_speech(self) -> None:
        """決まった文の音声を先に作っておき、呼びかけや確認への返事を待たせない。"""
        if not hasattr(self.client, "warm"):
            return
        language = self.places.languages[0]
        texts = [_spoken_text(text, language) for text in fixed_phrases(self.destinations, language)]
        made = await self.client.warm(texts, language)
        print(f"対話の決まった文の音声を用意しました（{made}/{len(texts)}）。", flush=True)


def problems(sink: str = "go2") -> list[str]:
    """起動前の確認。足りないものを対処法つきの文で返す（空なら準備完了）。"""
    found = []
    try:
        load_places()
    except (OSError, ValueError, KeyError, TypeError) as exc:
        found.append(f"行き先の設定（{PLACES}）を確認してください: {exc}")
    if not openrouter_key():
        found.append("OpenRouterのキーがありません。interaction/LLM/.env の OPENROUTER_API_KEY に書いてください"
                     "（音声認識・対話・音声合成に使います）")
    try:
        from interaction.LLM.openrouter import env_settings
        WakeWord.from_setting(env_settings()("WAKE_WORDS"))
    except ValueError as exc:
        found.append(f"interaction/LLM/.env の WAKE_WORDS を確認してください: {exc}")
    if sink != "none":
        missing = missing_audio()
        if missing:
            found.append("走行中の案内音声がない、または文言が変わっています。一度だけ次を実行してください"
                         "（OpenRouterのキーとffmpegが必要）: ros2 run go2_guide guide_voice prepare　不足: "
                         + ", ".join(missing))
    if sink == "go2":
        try:
            from interaction.go2_voice.config import load_settings
            load_settings()
        except Exception as exc:
            found.append(f"Go2のWebRTC接続設定（interaction/go2_voice/.env）を確認してください: {exc}")
    return found


def make_hotword(setting):
    """呼びかけの検出器（openWakeWord）を作る。使わない設定・未導入ならNone（音声認識の文字で判定する）。"""
    names = tuple(name.strip() for name in (setting("WAKE_MODEL") or WAKE_MODELS).split(",") if name.strip())
    if names == ("off",):
        return None
    try:
        from interaction.LLM.hotword import Hotword
        return Hotword(names, threshold=float(setting("WAKE_THRESHOLD") or 0.5))
    except ValueError:
        raise  # WAKE_MODELの書き間違い
    except Exception as exc:  # 未導入（ImportError）、モデルをダウンロードできない・読めない
        print(f"openWakeWordを使えないため、呼びかけは音声認識の文字で判定します（{type(exc).__name__}: {exc}）。"
              "未導入なら bash scripts/setup_once.sh、モデルの入手にはインターネット接続が必要です。", flush=True)
        return None


def make_speaker(sink: str, volume: float):
    if sink == "go2":
        return Go2Speaker([cache_path(key) for key in PHRASES], volume)
    return SilentSpeaker() if sink == "none" else None  # local：ブラウザーの画面が再生する


async def serve(args) -> None:
    from interaction.LLM.openrouter import OpenRouterClient, env_settings

    places = load_places()
    key = openrouter_key()
    if key:
        os.environ.setdefault("OPENROUTER_API_KEY", key)
    openrouter = OpenRouterClient.from_env()
    if places.languages == ("ja",):
        # 日本語だけで対話するので、音声認識にも日本語と伝え、それに従うモデルを使う（.envの指定があればそちら）。
        openrouter.stt_language = openrouter.stt_language or "ja"
        if not env_settings()("OPENROUTER_STT_MODEL"):
            openrouter.stt_model = JA_STT_MODEL
    wake_word = WakeWord.from_setting(env_settings()("WAKE_WORDS"))

    loop = asyncio.get_running_loop()
    stop = asyncio.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(signum, stop.set)
    link = NavigationLink(loop, announcement_topic=args.topic, voice_status_topic=args.status_topic)
    speaker = make_speaker(args.sink, args.volume / 100)
    # Go2の声は送り終えてから0.4〜0.8秒で鳴り終わる。その後に話し始めた返事の頭を、聞き始める前の音声から拾い直す。
    listener = WakeListener(wake_word, hotword=make_hotword(env_settings()), recover=0.9 if args.sink == "go2" else None)
    session = GuideSession(places, SpeechCache(openrouter), link, speaker=speaker, listener=listener, sink=args.sink)
    link.start(session.on_status, session.on_announcement, session.voice_status)
    stopping = asyncio.ensure_future(stop.wait())
    try:
        async with contextlib.AsyncExitStack() as stack:
            if isinstance(speaker, Go2Speaker):
                # 接続中に終了を求められたら、接続を待たずに終わる。
                connecting = asyncio.ensure_future(stack.enter_async_context(speaker))
                await asyncio.wait({connecting, stopping}, return_when=asyncio.FIRST_COMPLETED)
                if not connecting.done():
                    connecting.cancel()
                    with contextlib.suppress(asyncio.CancelledError, Exception):
                        await connecting
                    return
                try:
                    connecting.result()
                except Exception as exc:
                    print(f"Go2のスピーカーにつながりません（{type(exc).__name__}: {exc}）。声は対話の画面（PC）で再生します。"
                          "スマートフォンのUnitreeアプリが接続中なら終了してください（Go2のWebRTCは同時に1つだけ）。", flush=True)
                    session.use_browser(exc)
            session.ready()
            html = page(wake=listener.prompt, speaker={"local": ""}.get(args.sink, args.sink),
                        navigation=args.navigation)
            names = "、".join(f"{place.name}（{places.mats[place.id]}）" for place in places.destinations)
            print(f"音声対話を始めます（声: {args.sink}、行き先: {names}）。「{listener.prompt}」で呼びかけます。", flush=True)
            print(f"音声認識: {openrouter.stt_model}（言語: {openrouter.stt_language or '自動'}）、呼びかけの検出: "
                  + ("openWakeWord（" + "、".join(listener.hotword.names) + "）" if listener.hotword else "音声認識"), flush=True)
            jobs = [asyncio.ensure_future(job) for job in (
                host(args.port, session, html), session.announce(), session.watch())]
            warming = asyncio.ensure_future(session.warm_speech())
            try:
                done, _ = await asyncio.wait({*jobs, stopping}, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for job in (*jobs, warming):
                    job.cancel()
                await asyncio.gather(*jobs, warming, return_exceptions=True)
            for job in done:
                if job is not stopping and not job.cancelled() and job.exception() is not None:
                    session.failed(job.exception())
                    raise job.exception()
    finally:
        stopping.cancel()
        link.close()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    check = commands.add_parser("check", help="キー・案内音声・行き先の設定を確認する")
    run = commands.add_parser("run", help="音声対話と走行中の案内を行う")
    for command in (check, run):
        command.add_argument("--sink", choices=SINKS, default="go2",
                             help="go2: Go2のスピーカー（既定） / local: ブラウザーの画面で再生 / none: 再生しない")
    run.add_argument("--port", type=int, default=8765, help="対話の画面のポート（既定8765）")
    run.add_argument("--navigation", choices=("live", "plan"), default="live",
                     help="画面の説明に使う。live=実機が動く、plan=経路計算のみ（走行側の設定に合わせる）")
    run.add_argument("--volume", type=int, default=100, metavar="PERCENT",
                     help="Go2のスピーカーの音量。元の音声の振幅に対する割合（0〜100、既定100）")
    run.add_argument("--topic", default="/navigation/announcement")
    run.add_argument("--status-topic", default="/navigation/voice_status")
    args = parser.parse_args(argv)
    if args.command == "run" and not (1 <= args.port <= 65535 and 0 <= args.volume <= 100):
        parser.error("--portは1〜65535、--volumeは0〜100にしてください")
    found = problems(args.sink)
    for line in found:
        print("確認: " + line, file=sys.stderr)
    if args.command == "check" or found:
        if not found:
            print("音声対話の準備はできています。", flush=True)
        return 2 if found else 0
    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # WebRTC接続の失敗・画面のポートが使用中など。走行側はこの終了を検知して止まる。
        print(f"音声対話を開始・継続できません: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
