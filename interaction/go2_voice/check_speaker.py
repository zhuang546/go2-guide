"""Play a low-volume short tone on Go2; no motor-control actions."""

from __future__ import annotations

import asyncio
import math
import wave
from pathlib import Path

import numpy as np

from .audiohub import play_wav
from .config import load_settings
from .connection import open_robot


def make_beep(filename: Path) -> None:
    sample_rate, duration = 44100, 0.6
    t = np.arange(int(sample_rate * duration)) / sample_rate
    ramp = np.clip(np.minimum(t, duration - t) / 0.04, 0, 1)
    data = (0.12 * np.sin(2 * math.pi * 660 * t) * ramp * 32767).astype("<i2")
    with wave.open(str(filename), "wb") as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(sample_rate)
        wav.writeframes(data.tobytes())


async def main() -> None:
    filename = Path("go2-speaker-test.wav")
    make_beep(filename)
    async with open_robot(load_settings()) as robot:
        await play_wav(robot, filename)
        print("SPEAKER_TEST_COMMAND_SENT: confirm you actually heard the beep.")


if __name__ == "__main__":
    asyncio.run(main())
