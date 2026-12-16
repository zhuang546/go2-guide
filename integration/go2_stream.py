"""PCのWAVをWebRTCの音声トラックでGo2へ送り、Go2のスピーカーで鳴らす（AudioHubへのアップロード不要）。

Go2とのWebRTC接続は音声をsendrecvで交渉しているので、接続後に送信トラックを差し替える
（RTCRtpSender.replaceTrack、再交渉なし）だけでPCからの音声がGo2のスピーカーで再生される。
2026-12-09の実機で、Go2のマイクで拾った音量がAudioHubの再生（最大3786）と同程度（最大3105）に
上がることを確認した。AudioHubは4KB×約1000ブロックのアップロードに約3分40秒かかり、
走行前の準備待ちに間に合わなかったため、案内の読み上げはこちらを使う。

トラックは接続中ずっと20msごとにフレームを出し、案内がない間は無音を送る
（送信を止めたり時刻印を巻き戻したりしないので、Go2側の受信が乱れない）。

2026-12-16の実機（有線、同じ接続でGo2のマイクを録音して測定）：接続は約0.6秒。音が出始めるのは
送信開始の0.4〜0.8秒後で、送り終えた後もその分だけ鳴り続ける。接続の1.5秒後に送った音は先頭の
約0.4秒が欠け、5秒後以降は欠けなかった（接続直後の音声は捨てられる）。
"""

from __future__ import annotations

import asyncio
import contextlib
import fractions
import io
import time
import wave
from pathlib import Path

import numpy as np

RATE = 48000          # WebRTC（Opus）の標準サンプリング周波数
FRAME = 960           # 20ms
TAIL = 0.3            # 次の案内と重ならないよう、読み終えてから空ける時間[s]


def load_pcm(path: Path, rate: int = RATE) -> np.ndarray:
    """16bit PCMのWAVを、rate[Hz]・モノラルのint16配列にする（線形補間で再標本化）。"""
    with wave.open(str(path), "rb") as source:
        if source.getsampwidth() != 2:
            raise ValueError(f"16bit PCMのWAVが必要です: {path}")
        channels, source_rate = source.getnchannels(), source.getframerate()
        data = np.frombuffer(source.readframes(source.getnframes()), dtype="<i2").astype(np.float32)
    if channels > 1:
        data = data.reshape(-1, channels).mean(axis=1)
    if source_rate != rate and data.size:
        positions = np.arange(int(round(data.size * rate / source_rate))) * (source_rate / rate)
        data = np.interp(positions, np.arange(data.size), data)
    return np.clip(np.round(data), -32768, 32767).astype(np.int16)


def decode_audio(data: bytes, rate: int = RATE) -> np.ndarray:
    """MP3などの音声データ（TTSの出力）を、rate[Hz]・モノラルのint16配列にする。PyAVは実行時だけ読み込む。"""
    import av
    from av.audio.resampler import AudioResampler

    resampler = AudioResampler(format="s16", layout="mono", rate=rate)
    chunks = []
    try:
        with av.open(io.BytesIO(data)) as container:
            for frame in container.decode(audio=0):
                chunks += [converted.to_ndarray().reshape(-1) for converted in resampler.resample(frame)]
            chunks += [converted.to_ndarray().reshape(-1) for converted in resampler.resample(None)]
    except (av.FFmpegError, IndexError) as exc:
        raise ValueError(f"音声データを読めません（{type(exc).__name__}）") from exc
    if not chunks:
        raise ValueError("音声データが空です")
    return np.concatenate(chunks).astype(np.int16)


def make_track():
    """aiortcの音声トラック（PcmQueueTrack）を作る。aiortc・avは実行時だけ読み込む。"""
    from aiortc.mediastreams import MediaStreamTrack
    from av import AudioFrame

    class PcmQueueTrack(MediaStreamTrack):
        kind = "audio"

        def __init__(self):
            super().__init__()
            self.buffer = np.zeros(0, dtype=np.int16)
            self.pts = 0
            self.start = None
            self.last_recv = None

        def queue(self, samples: np.ndarray) -> None:
            self.buffer = np.concatenate([self.buffer, samples])

        def clear(self) -> None:
            """まだ送っていない音声を捨てる（読み上げの途中で止める）。"""
            self.buffer = np.zeros(0, dtype=np.int16)

        @property
        def remaining(self) -> int:
            return int(self.buffer.size)

        async def recv(self):
            if self.start is None:
                self.start = time.monotonic()
            wait = self.start + self.pts / RATE - time.monotonic()
            if wait > 0:
                await asyncio.sleep(wait)
            chunk, self.buffer = self.buffer[:FRAME], self.buffer[FRAME:]
            if chunk.size < FRAME:
                chunk = np.concatenate([chunk, np.zeros(FRAME - chunk.size, dtype=np.int16)])
            frame = AudioFrame.from_ndarray(chunk.reshape(1, -1), format="s16", layout="mono")
            frame.sample_rate, frame.pts, frame.time_base = RATE, self.pts, fractions.Fraction(1, RATE)
            self.pts += FRAME
            self.last_recv = time.monotonic()
            return frame

    return PcmQueueTrack()


CONNECT_ATTEMPTS = 3   # Go2のWebRTCは起動直後や前の接続の切断直後に一時的に断られることがある
CONNECT_RETRY_S = 3.0


class Go2StreamSink:
    """Go2のWebRTCに接続し、音声トラックで案内を流す。play()は読み終えるまで待つ。"""

    def __init__(self, files: list[Path]):
        self.files = list(files)
        self.pcm: dict[str, np.ndarray] = {}
        self.stack = contextlib.AsyncExitStack()
        self.robot = self.track = None

    async def __aenter__(self):
        from interaction.go2_voice.config import load_settings
        from interaction.go2_voice.connection import open_robot

        self.pcm = {path.stem: load_pcm(path) for path in self.files}
        settings = load_settings()
        for attempt in range(1, CONNECT_ATTEMPTS + 1):
            try:
                return await self._connect(open_robot, settings)
            except Exception as exc:  # 中断（CancelledError）はそのまま上げる
                if attempt == CONNECT_ATTEMPTS:
                    raise
                print(f"Go2とのWebRTC接続に失敗しました（{attempt}/{CONNECT_ATTEMPTS}回目: "
                      f"{type(exc).__name__}: {exc}）。{CONNECT_RETRY_S:.0f}秒後に再試行します。", flush=True)
                await asyncio.sleep(CONNECT_RETRY_S)

    async def _connect(self, open_robot, settings):
        self.stack = contextlib.AsyncExitStack()
        self.robot = self.track = None
        try:
            self.robot = await self.stack.enter_async_context(open_robot(settings))
            transceiver = next((t for t in self.robot.pc.getTransceivers() if t.kind == "audio"), None)
            if transceiver is None or "send" not in (transceiver.currentDirection or ""):
                raise RuntimeError("Go2との接続に音声の送信路がありません（WebRTCのaudio transceiver）")
            self.track = make_track()
            transceiver.sender.replaceTrack(self.track)
            # 送信が始まった（aiortcがフレームを取りに来た）ことを確かめてから準備完了にする。
            for _ in range(50):
                if self.track.last_recv is not None:
                    break
                await asyncio.sleep(0.1)
            self.check()
        except BaseException:
            if self.track is not None:
                self.track.stop()
            await self.stack.aclose()
            raise
        print("Go2スピーカーへの音声送信の準備ができました（WebRTC音声トラック）。", flush=True)
        return self

    async def __aexit__(self, *exc):
        if self.track is not None:
            self.track.stop()  # 送信側のループを先に終わらせてから接続を閉じる
        await self.stack.aclose()
        return False

    def check(self) -> None:
        """接続が切れた・送信が止まった場合に例外。案内のない間も定期的に呼ぶ。"""
        state = getattr(self.robot.pc, "connectionState", "")
        if state in ("failed", "closed"):
            raise RuntimeError(f"Go2とのWebRTC接続が切れました（{state}）")
        if self.track.last_recv is None or time.monotonic() - self.track.last_recv > 2.0:
            raise RuntimeError("Go2への音声の送信が止まっています")

    async def play(self, path: Path) -> None:
        samples = self.pcm.get(path.stem)
        if samples is None:
            samples = self.pcm[path.stem] = load_pcm(path)
        await self.play_pcm(samples)

    async def play_pcm(self, samples: np.ndarray, tail: float = TAIL) -> None:
        """RATE[Hz]・モノラルのint16を流し、送り終えてからtail秒待つ。中断されたら残りを捨てる。"""
        self.check()
        self.track.queue(samples)
        deadline = time.monotonic() + samples.size / RATE + 3.0
        try:
            while self.track.remaining > 0:
                if time.monotonic() > deadline:
                    raise RuntimeError("Go2への音声の送信が進みません")
                await asyncio.sleep(0.05)
            await asyncio.sleep(tail)
        except BaseException:
            self.track.clear()
            raise
