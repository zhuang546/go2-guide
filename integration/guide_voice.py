"""進行方向・障害物・到着の案内（/navigation/announcement）を日本語でGo2のスピーカーから読み上げる。

障害物担当のguide_hud（go2_perception）が「何を言うか」を決めて/navigation/announcementへ出し、
このプログラムは事前に作った音声を再生するだけ。Go2のWebRTCは同時に1接続なので、
案内の読み上げはこの1プロセスにまとめる（obstacle_voice.py・mat_result_voice.pyとは同時に使わない）。

使い方（リポジトリのルートで。ROS 2とgo2_perceptionのワークスペースを読み込んだ端末）:
  python3 -m integration.guide_voice prepare           # 一度だけ。OpenRouter TTSで日本語のWAVを作る
  python3 -m integration.guide_voice run --sink go2    # Go2のスピーカー（通常はmat_navigate.pyが起動する）
                                                       # PCのWAVをWebRTC音声トラックで流す（integration/go2_stream.py）
  python3 -m integration.guide_voice run --sink local  # PCのスピーカー（実機なしの確認用）
  python3 -m integration.guide_voice run --sink none   # 再生せず表示だけ
ros2 run go2_guide guide_voice prepare でも同じ。

状態は/navigation/voice_status（JSON、約1Hz）に出す。mat_navigate.pyはreadyになるまで走行を始めず、
到着・中止の案内を読み終えてから終了する。
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import os
from pathlib import Path
import shutil
import signal
import sys
import threading
import time

try:
    from go2_perception.announcer import DIRECTION_KEYS, PHRASES
except ImportError:  # ワークスペースを読み込んでいない端末（prepareのみ）でもソースから読む。
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "navigation/ros2_ws/src/go2_perception"))
    from go2_perception.announcer import DIRECTION_KEYS, PHRASES

CACHE = Path(__file__).resolve().parent / "audio_cache"
MANIFEST = CACHE / "go2guide_nav_ja.json"
DIRECTIONS = set(DIRECTION_KEYS.values())
PERSON = {"person_stop", "resume"}
MAX_AGE = {0: 3.0, 1: 4.0, 2: 15.0}   # 優先度ごとに、これより古い案内は読まない[s]


def cache_path(key: str, folder: Path = CACHE) -> Path:
    return folder / f"go2guide_nav_{key}_ja.wav"


def missing_audio(folder: Path = CACHE) -> list[str]:
    """WAVがない、または文言が変わった後に作り直していないキー。"""
    try:
        made = json.loads((folder / MANIFEST.name).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        made = {}
    return [key for key, text in PHRASES.items()
            if not cache_path(key, folder).is_file() or made.get(key) != text]


def openrouter_key() -> str:
    """OpenRouterのキー。環境変数、interaction/go2_voice/.env、interaction/LLM/.envの順に探す（なければ空文字）。

    案内音声の作成（go2_voice）と音声対話（LLM）は別々の.envを読むので、どちらか一方に書けば両方で使えるようにする。
    """
    key = os.environ.get("OPENROUTER_API_KEY", "").strip()
    for name in ("go2_voice", "LLM"):
        path = Path(__file__).resolve().parents[1] / "interaction" / name / ".env"
        if key or not path.is_file():
            continue
        for line in path.read_text(encoding="utf-8-sig").splitlines():
            field, _, value = line.strip().partition("=")
            if field.strip() == "OPENROUTER_API_KEY":
                key = value.strip().strip("\"'")
    return key


def prepare() -> None:
    """interactionのOpenRouter TTSで全文言のWAVを作る（OpenRouterのキーとffmpegが必要）。"""
    from interaction.go2_voice.check_tts import synthesize
    from interaction.go2_voice.config import load_settings

    key = openrouter_key()
    if key:
        os.environ.setdefault("OPENROUTER_API_KEY", key)
    settings = load_settings(require_tts=True)
    CACHE.mkdir(exist_ok=True)
    for key, text in PHRASES.items():
        print(f"TTS {key}: {text}", flush=True)
        wav = synthesize(settings, "ja", text)
        wav.with_suffix(".mp3").unlink(missing_ok=True)
        shutil.move(str(wav), cache_path(key))
    MANIFEST.write_text(json.dumps(PHRASES, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"保存しました: {CACHE}", flush=True)


def select_next(pending: list[dict], now: float) -> dict | None:
    """読み上げ待ちから次の1件を選ぶ。pendingは{key, priority, t}のリストで、残りはpendingに戻す。

    - 古い案内は捨てる（状況が変わっている）。
    - 進行方向は最新の1件だけ、人の停止・再開も最新の1件だけを残す。
    - 優先度の高いもの（停止・再開・到着・中止）から、同じ優先度は古い順に読む。
    """
    fresh = [item for item in pending if now - item["t"] <= MAX_AGE.get(item["priority"], 3.0)]
    pending.clear()
    for group in (DIRECTIONS, PERSON):
        latest = [item for item in fresh if item["key"] in group][-1:]
        fresh = [item for item in fresh if item["key"] not in group or item in latest]
    if not fresh:
        return None
    chosen = min(fresh, key=lambda item: (-item["priority"], item["t"]))
    pending.extend(item for item in fresh if item is not chosen)
    return chosen


class NullSink:
    """再生しない（表示とROSの状態確認だけ）。"""

    async def __aenter__(self):
        return self

    async def __aexit__(self, *exc):
        return False

    async def play(self, path: Path) -> None:
        await asyncio.sleep(0.1)


SINKS = ("go2", "go2-upload", "local", "none")


def make_sink(name: str):
    from integration.obstacle_voice import Go2Sink, LocalSink
    files = [cache_path(key) for key in PHRASES]
    if name == "go2":
        # PCのWAVをWebRTCの音声トラックで流す。アップロード不要で、接続後すぐに使える。
        from integration.go2_stream import Go2StreamSink
        return Go2StreamSink(files)
    if name == "go2-upload":
        # 予備: AudioHubへ全WAVをアップロードしてから再生する（12文で約3分40秒かかる）。
        return Go2Sink(files)
    return LocalSink() if name == "local" else NullSink()


async def pc_sink(error: BaseException):
    """Go2のスピーカーが使えないときの代わり。PCのスピーカー、それも無ければ文字だけ。音声の不調だけで走行を止めない。"""
    from integration.obstacle_voice import LocalSink
    print(f"Go2のスピーカーを使えないため、PCで再生します（{type(error).__name__}: {error}）。"
          "スマートフォンのUnitreeアプリが接続中なら終了してください（Go2のWebRTCは同時に1つだけ）。", flush=True)
    try:
        return await LocalSink().__aenter__()
    except RuntimeError as exc:
        print(f"PCでも再生できません（{exc}）。文字だけ残します。", flush=True)
        return NullSink()


async def serve(sink_name: str, topic: str, status_topic: str) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    loop = asyncio.get_running_loop()
    pending: list[dict] = []
    wake = asyncio.Event()
    lock = threading.Lock()
    state = {"ready": False, "state": "connecting", "sink": sink_name, "playing": None, "pending": 0,
             "last_played": None, "played_count": 0, "error": None}

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("guide_voice")
    publisher = node.create_publisher(String, status_topic, 10)

    def publish_status():
        with lock:
            state["pending"] = len(pending)
            data = json.dumps(state, ensure_ascii=False)
        publisher.publish(String(data=data))

    def note_fallback(error):
        with lock:
            state.update(sink="local", error=f"{type(error).__name__}: {error}")

    def receive(message):
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict) or data.get("key") not in PHRASES:
            return
        item = {"key": data["key"], "priority": int(data.get("priority") or 0), "t": time.monotonic()}

        def add():
            pending.append(item)
            wake.set()
        loop.call_soon_threadsafe(add)

    node.create_subscription(String, topic, receive, 10)
    node.create_timer(1.0, publish_status)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    # SIGINT/SIGTERM（mat_navigate.pyの終了処理）では、再生中の案内の後でGo2との接続を正しく閉じてから終わる。
    stop = asyncio.Event()

    def request_stop():
        stop.set()
        wake.set()
    for signum in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(signum, request_stop)
    try:
        try:
            sink = make_sink(sink_name)
            entering = asyncio.ensure_future(sink.__aenter__())
            stopping = asyncio.ensure_future(stop.wait())
            await asyncio.wait({entering, stopping}, return_when=asyncio.FIRST_COMPLETED)
            stopping.cancel()
            if not entering.done():  # 接続・準備中に終了を求められた
                entering.cancel()
                with contextlib.suppress(asyncio.CancelledError, Exception):
                    await entering
                return
            try:
                entering.result()
            except Exception as exc:
                if sink_name != "go2":
                    raise
                sink = await pc_sink(exc)
                note_fallback(exc)
        except Exception as exc:
            with lock:
                state.update(state="error", error=f"{type(exc).__name__}: {exc}")
            publish_status()
            raise
        try:
            with lock:
                state.update(ready=True, state="ready")
            publish_status()
            print(f"{topic}の案内を読み上げます（{sink_name}）。", flush=True)
            while not stop.is_set():
                try:
                    await asyncio.wait_for(wake.wait(), 1.0)
                except asyncio.TimeoutError:
                    # 案内がない間も接続を確かめる。切れていれば、以後はPCで再生する。
                    if hasattr(sink, "check"):
                        try:
                            sink.check()
                        except RuntimeError as exc:
                            await sink.__aexit__(None, None, None)
                            sink = await pc_sink(exc)
                            note_fallback(exc)
                    continue
                wake.clear()
                while not stop.is_set() and (item := select_next(pending, time.monotonic())) is not None:
                    key = item["key"]
                    with lock:
                        state["playing"] = key
                    publish_status()
                    print(f"再生: {PHRASES[key]}", flush=True)
                    try:
                        await sink.play(cache_path(key))
                    except RuntimeError as exc:
                        if sink_name != "go2" or not hasattr(sink, "check"):
                            raise
                        await sink.__aexit__(None, None, None)
                        sink = await pc_sink(exc)
                        note_fallback(exc)
                        await sink.play(cache_path(key))
                    with lock:
                        state.update(playing=None, last_played=key, played_count=state["played_count"] + 1)
                    publish_status()
        finally:
            await sink.__aexit__(None, None, None)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("prepare", help="TTSで日本語のWAVを作成（OpenRouterのキーとffmpegが必要）")
    commands.add_parser("check", help="WAVが揃っているか確認する")
    play = commands.add_parser("run", help="ROSの案内を読み上げる")
    play.add_argument("--sink", choices=SINKS, default="go2",
                      help="go2: WebRTC音声トラックで送る（既定） / go2-upload: AudioHubへアップロード（遅い）")
    play.add_argument("--topic", default="/navigation/announcement")
    play.add_argument("--status-topic", default="/navigation/voice_status")
    args = parser.parse_args(argv)
    if args.command == "prepare":
        prepare()
        return 0
    missing = missing_audio()
    if missing and (args.command == "check" or args.sink != "none"):
        print("案内音声がない、または文言が変わっています。先に prepare を実行してください"
              "（ros2 run go2_guide guide_voice prepare）。不足: " + ", ".join(missing), file=sys.stderr)
        return 2
    if args.command == "check":
        print("案内音声は揃っています: " + str(CACHE), flush=True)
        return 0
    try:
        asyncio.run(serve(args.sink, args.topic, args.status_topic))
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # WebRTC接続・音声の登録の失敗など。走行側はこの終了を検知して止まる。
        print(f"音声案内を開始・継続できません: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
