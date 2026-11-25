"""Save a short sample from the Go2 microphone into a local mono WAV."""

from __future__ import annotations

import argparse
import asyncio
import wave
from pathlib import Path

import numpy as np
from av.audio.resampler import AudioResampler

from .config import load_settings
from .connection import open_robot


async def record(filename: Path, seconds: float) -> None:
    settings = load_settings()
    resampler = AudioResampler(format="s16", layout="mono", rate=48000)
    count = 0
    peak = 0
    samples = 0

    with wave.open(str(filename), "wb") as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(48000)

        async def on_audio(frame) -> None:
            nonlocal count, peak, samples
            count += 1
            for converted in resampler.resample(frame):
                values = converted.to_ndarray().astype(np.int16, copy=False)
                wav.writeframes(values.tobytes())
                samples += values.size
                if values.size:
                    peak = max(peak, int(np.abs(values.astype(np.int32)).max()))

        async with open_robot(settings) as robot:
            robot.audio.add_track_callback(on_audio)
            robot.audio.switchAudioChannel(True)
            try:
                print(f"Speak near Go2 for {seconds:g} seconds...")
                await asyncio.sleep(seconds)
            finally:
                if robot.datachannel.data_channel_opened:
                    robot.audio.switchAudioChannel(False)

    print(f"File: {filename} | frames: {count} | samples: {samples} | peak: {peak}")
    if not samples:
        raise RuntimeError("MIC_TEST_FAILED: no received audio")
    print("MIC_TEST_OK: received audio. Play it locally with aplay.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=8)
    parser.add_argument("--output", type=Path, default=Path("go2-mic-test.wav"))
    args = parser.parse_args()
    if not 0 < args.seconds <= 60:
        parser.error("--seconds must be between 0 and 60")
    asyncio.run(record(args.output, args.seconds))


if __name__ == "__main__":
    main()
