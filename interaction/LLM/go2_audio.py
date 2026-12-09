"""Half-duplex audio for the destination demo over one Go2 connection."""

import asyncio
import io
import wave
from contextlib import AsyncExitStack, asynccontextmanager
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4

import av
from av.audio.resampler import AudioResampler

from interaction.go2_voice.audiohub import play_wav
from interaction.go2_voice.config import load_settings
from interaction.go2_voice.connection import open_robot


RECORDING_RATE = 16000
PLAYBACK_RATE = 44100
MAX_RECORDING_SECONDS = 12


def _write_wav(target, rate, chunks):
    with wave.open(target, "wb") as wav:
        wav.setparams((1, 2, rate, 0, "NONE", "not compressed"))
        for chunk in chunks:
            wav.writeframesraw(chunk)


def _pcm(frame, gain=1.0):
    samples = frame.to_ndarray()
    if gain != 1.0:
        samples = (samples * gain).round()
    return samples.astype("<i2", copy=False).tobytes()


def _mp3_to_wav(mp3, path, *, gain):
    resampler = AudioResampler(format="s16", layout="mono", rate=PLAYBACK_RATE)
    with av.open(io.BytesIO(mp3), format="mp3") as container:
        def chunks():
            for frame in container.decode(audio=0):
                for converted in resampler.resample(frame):
                    yield _pcm(converted, gain)
            for converted in resampler.resample(None):
                yield _pcm(converted, gain)

        _write_wav(str(path), PLAYBACK_RATE, chunks())
    with wave.open(str(path), "rb") as wav:
        if not wav.getnframes():
            raise RuntimeError("OpenRouter returned empty Go2 playback audio.")


class Go2Audio:
    def __init__(self, robot, *, volume):
        self.robot = robot
        self.playback_gain = volume / 100
        self.capture = None
        robot.audio.add_track_callback(self._on_audio)

    async def _on_audio(self, frame):
        if self.capture is None:
            return
        resampler, chunks, first_frame = self.capture
        for converted in resampler.resample(frame):
            chunks.append(_pcm(converted))
            first_frame.set()

    async def record(self, stop, on_started):
        if not self.robot.datachannel.data_channel_opened:
            raise RuntimeError("Go2との接続が切れました。デモサーバーを再起動してください。")
        first_frame = asyncio.Event()
        chunks = []
        resampler = AudioResampler(format="s16", layout="mono", rate=RECORDING_RATE)
        self.capture = (resampler, chunks, first_frame)
        try:
            self.robot.audio.switchAudioChannel(True)
            try:
                await asyncio.wait_for(first_frame.wait(), timeout=5)
            except asyncio.TimeoutError:
                raise RuntimeError("Go2から録音データを受信できませんでした。") from None
            on_started()
            try:
                await asyncio.wait_for(stop.wait(), timeout=MAX_RECORDING_SECONDS)
            except asyncio.TimeoutError:
                pass
        finally:
            self.capture = None
            if self.robot.datachannel.data_channel_opened:
                self.robot.audio.switchAudioChannel(False)

        if not self.robot.datachannel.data_channel_opened:
            raise RuntimeError("Go2との接続が切れました。デモサーバーを再起動してください。")
        chunks.extend(_pcm(frame) for frame in resampler.resample(None))
        recording = io.BytesIO()
        _write_wav(recording, RECORDING_RATE, chunks)
        return recording.getvalue()

    async def play(self, mp3):
        if not self.robot.datachannel.data_channel_opened:
            raise RuntimeError("Go2との接続が切れました。デモサーバーを再起動してください。")
        with TemporaryDirectory(prefix="go2-dialogue-") as directory:
            path = Path(directory) / f"go2_dialogue_{uuid4().hex}.wav"
            try:
                _mp3_to_wav(mp3, path, gain=self.playback_gain)
                await asyncio.wait_for(play_wav(self.robot, path, verify_completion=True), timeout=45)
            except (av.FFmpegError, OSError, asyncio.TimeoutError, wave.Error) as error:
                raise RuntimeError(f"Go2で音声を再生できませんでした ({type(error).__name__})。") from error


@asynccontextmanager
async def open_go2_audio(*, volume):
    settings = load_settings()
    async with AsyncExitStack() as stack:
        try:
            robot = await asyncio.wait_for(stack.enter_async_context(open_robot(settings)), timeout=20)
        except asyncio.TimeoutError:
            raise RuntimeError("Timed out while connecting to Go2 over WebRTC.") from None
        yield Go2Audio(robot, volume=volume)
