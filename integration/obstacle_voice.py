"""/navigation/guide_eventの障害物案内を、interactionの文言・TTS・Go2スピーカーで読み上げる。

navigation（障害物担当のobstacle_arbiter）が出すSTATIC_OBSTACLE / MOVING_OBSTACLE / PATH_CLEARを、
interaction/go2_voice/dialogue.pyの同じ文言（MESSAGES）で再生する。移動指令は送らない。

使い方（リポジトリのルートで。run_obstacle_voice.shがROS環境を読み込む）:
  bash integration/run_obstacle_voice.sh prepare            # 一度だけ。OpenRouterでWAVを作りキャッシュする
  bash integration/run_obstacle_voice.sh run --lang ja      # Go2のスピーカーで読み上げる
  bash integration/run_obstacle_voice.sh run --sink local   # PCのスピーカー（実機なしの確認用）

案内は遅れると意味がないので、TTSは起動前にprepareで済ませ、Go2へも起動時に一度だけ
アップロードしておき、イベントでは再生だけを行う。Go2のWebRTCは同時に1接続なので、
他の音声プログラムやスマホアプリのWebRTC接続とは同時に使わない。
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import io
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import wave

from interaction.go2_voice.dialogue import MESSAGES

EVENT_KEYS = {"STATIC_OBSTACLE": "static", "MOVING_OBSTACLE": "moving", "PATH_CLEAR": "resume"}
CACHE = Path(__file__).resolve().parent / "audio_cache"
MAX_EVENT_AGE = 3.0  # これより前のイベントは読み上げない（状況が変わっている）[s]


def phrase(event: str, lang: str) -> str:
    return MESSAGES[lang][EVENT_KEYS[event]]


def cache_path(event: str, lang: str, folder: Path = CACHE) -> Path:
    return folder / f"go2guide_{EVENT_KEYS[event]}_{lang}.wav"


def missing_audio(lang: str, folder: Path = CACHE) -> list[Path]:
    return [cache_path(e, lang, folder) for e in EVENT_KEYS if not cache_path(e, lang, folder).is_file()]


def next_event(pending: list[tuple[str, float]], now: float) -> str | None:
    """古いイベントを捨て、次に読み上げるイベントを返す。

    「人が通ります」と「再開します」が連続で溜まった場合など、最新の状態だけが意味を持つので、
    溜まっている中で最後のMOVING_OBSTACLE/PATH_CLEARより前の同種イベントは読まない。
    """
    fresh = [(e, t) for e, t in pending if now - t <= MAX_EVENT_AGE]
    pending.clear()
    if not fresh:
        return None
    state = [i for i, (e, _) in enumerate(fresh) if e in ("MOVING_OBSTACLE", "PATH_CLEAR")]
    keep = [item for i, item in enumerate(fresh) if not state or i not in state[:-1]]
    pending.extend(keep[1:])
    return keep[0][0]


def prepare(langs: list[str]) -> None:
    """interactionのOpenRouter TTSで各文言のWAVを作り、キャッシュへ置く。"""
    from interaction.go2_voice.check_tts import synthesize
    from interaction.go2_voice.config import load_settings

    settings = load_settings(require_tts=True)
    CACHE.mkdir(exist_ok=True)
    for lang in langs:
        for event in EVENT_KEYS:
            text = phrase(event, lang)
            print(f"TTS {lang} {event}: {text}", flush=True)
            wav = synthesize(settings, lang, text)
            wav.with_suffix(".mp3").unlink(missing_ok=True)
            shutil.move(str(wav), cache_path(event, lang))
    print(f"保存しました: {CACHE}", flush=True)


def duration(path: Path) -> float:
    with wave.open(str(path), "rb") as source:
        return source.getnframes() / source.getframerate()


class LocalSink:
    """PCのスピーカー（macOSはafplay、Ubuntuはaplay。WSLではaplayが音の出口を見つけられないのでffplayに替える）。"""

    PLAYERS = [["afplay"]] if sys.platform == "darwin" else [
        ["aplay", "-q"], ["ffplay", "-nodisp", "-autoexit", "-loglevel", "error"]]

    async def __aenter__(self):
        self.players = [command for command in self.PLAYERS if shutil.which(command[0])]
        if not self.players:
            raise RuntimeError("、".join(command[0] for command in self.PLAYERS) + "が見つかりません")
        return self

    async def __aexit__(self, *exc):
        return False

    async def play(self, path: Path) -> None:
        while True:
            process = await asyncio.create_subprocess_exec(
                *self.players[0], str(path), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if await process.wait() == 0 or len(self.players) == 1:
                return
            self.players.pop(0)   # このPCでは鳴らせない。以後は次の再生方法を使う


class Go2Sink:
    """起動時にWAVをGo2へアップロードし、イベントでは再生だけを行う。終了時に削除する。"""

    def __init__(self, files: list[Path]):
        self.files, self.ids, self.uploaded = files, {}, []
        self.stack = contextlib.AsyncExitStack()

    async def __aenter__(self):
        from unitree_webrtc_connect.webrtc_audiohub import WebRTCAudioHub
        from interaction.go2_voice.audiohub import _audio_items
        from interaction.go2_voice.config import load_settings
        from interaction.go2_voice.connection import open_robot

        robot = await self.stack.enter_async_context(open_robot(load_settings()))
        self.hub = WebRTCAudioHub(robot)
        stems = {p.stem for p in self.files}
        # 前回の異常終了で残った同名の音声は、文言を作り直した後でも古いままなので消して入れ直す。
        stale = {i.get("UNIQUE_ID") for i in _audio_items(await self.hub.get_audio_list())
                 if i.get("CUSTOM_NAME") in stems}
        for audio_id in stale:
            with contextlib.suppress(Exception):
                await self.hub.delete_record(audio_id)
        for path in self.files:
            # このドライバーは音声データをbase64で標準出力に流すので抑止する。
            with contextlib.redirect_stdout(io.StringIO()):
                await self.hub.upload_audio_file(str(path))
            self.uploaded.append(path.stem)
        listed = {}
        for _ in range(10):
            # 削除の反映前に一覧を読んでも、消した古いIDは使わない。
            listed = {i.get("CUSTOM_NAME"): i.get("UNIQUE_ID") for i in _audio_items(await self.hub.get_audio_list())
                      if i.get("UNIQUE_ID") not in stale}
            if all(p.stem in listed for p in self.files):
                break
            await asyncio.sleep(1)
        missing = [p.name for p in self.files if p.stem not in listed]
        if missing:
            await self.stack.aclose()
            raise RuntimeError(f"Go2に音声が登録されません: {missing}")
        self.ids = {p.stem: listed[p.stem] for p in self.files}
        print("Go2スピーカーの準備ができました。", flush=True)
        return self

    async def __aexit__(self, *exc):
        try:
            for stem in self.uploaded:
                with contextlib.suppress(Exception):
                    await self.hub.delete_record(self.ids[stem])
        finally:
            await self.stack.aclose()
        return False

    async def play(self, path: Path) -> None:
        await self.hub.play_by_uuid(self.ids[path.stem])
        await asyncio.sleep(duration(path) + 0.3)  # 次の案内と重ならないようにする


async def serve(lang: str, sink_name: str, topic: str) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    loop = asyncio.get_running_loop()
    pending: list[tuple[str, float]] = []
    wake = asyncio.Event()

    def receive(message):
        if message.data in EVENT_KEYS:
            def add():
                pending.append((message.data, time.monotonic()))
                wake.set()
            loop.call_soon_threadsafe(add)

    # Ctrl+CはPython標準のKeyboardInterruptにし、Go2に置いた音声の削除まで終了処理を行う。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("obstacle_voice")
    node.create_subscription(String, topic, receive, 10)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    files = [cache_path(e, lang) for e in EVENT_KEYS]
    sink = LocalSink() if sink_name == "local" else Go2Sink(files)
    try:
        async with sink:
            print(f"{topic}を待っています（{lang}、{sink_name}）。Ctrl+Cで終了。", flush=True)
            while True:
                await wake.wait()
                wake.clear()
                while (event := next_event(pending, time.monotonic())) is not None:
                    print(f"再生: {event} {phrase(event, lang)}", flush=True)
                    await sink.play(cache_path(event, lang))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    make = commands.add_parser("prepare", help="TTSでWAVを作成（OpenRouterのキーが必要）")
    make.add_argument("--lang", nargs="+", choices=sorted(MESSAGES), default=sorted(MESSAGES))
    play = commands.add_parser("run", help="ROSの案内イベントを読み上げる")
    play.add_argument("--lang", choices=sorted(MESSAGES), default="en")
    play.add_argument("--sink", choices=("go2", "local"), default="go2")
    play.add_argument("--topic", default="/navigation/guide_event")
    args = parser.parse_args(argv)
    if args.command == "prepare":
        prepare(args.lang)
        return 0
    missing = missing_audio(args.lang)
    if missing:
        print("先にprepareを実行してください。不足: " + ", ".join(p.name for p in missing), file=sys.stderr)
        return 2
    try:
        asyncio.run(serve(args.lang, args.sink, args.topic))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
