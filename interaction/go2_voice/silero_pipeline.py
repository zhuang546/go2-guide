"""Offline Silero VAD utilities for 16 kHz, mono, signed 16-bit WAV.

    Keep the original PCM samples when extracting speech. Do not amplify a
    segment merely because its TTS/STT output seems quiet; gain also boosts
    background noise and may hurt recognition.
"""

from __future__ import annotations

import wave
from pathlib import Path

import numpy as np
import torch
from silero_vad import get_speech_timestamps, load_silero_vad

RATE = 16000


def read_16k_wav(path: Path) -> np.ndarray:
    path = Path(path)
    with wave.open(str(path), "rb") as src:
        if (
            src.getframerate() != RATE
            or src.getnchannels() != 1
            or src.getsampwidth() != 2
            or src.getcomptype() != "NONE"
        ):
            raise ValueError("WAV PCM 16 bits mono 16000 Hz requis (convertir avec ffmpeg).")
        return np.frombuffer(src.readframes(src.getnframes()), dtype="<i2").copy()


def get_segments(pcm: np.ndarray, model, *, threshold: float = 0.5, pad_ms: int = 200):
    audio = torch.from_numpy(pcm.astype(np.float32) / 32768.0)
    return get_speech_timestamps(
        audio,
        model,
        sampling_rate=RATE,
        threshold=threshold,
        min_speech_duration_ms=200,
        min_silence_duration_ms=700,
        speech_pad_ms=pad_ms,
    )


def make_model():
    """Local ONNX VAD (first use may download model dependencies)."""
    return load_silero_vad(onnx=True)


def write_segment(path: Path, pcm: np.ndarray, start: int, end: int) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as output:
        output.setnchannels(1)
        output.setsampwidth(2)
        output.setframerate(RATE)
        output.writeframes(pcm[start:end].tobytes())
