"""Speak one English and one Japanese phrase through Go2 using OpenRouter."""

from __future__ import annotations

import asyncio
import shutil
import subprocess
import uuid
from pathlib import Path

import requests

from .audiohub import play_wav
from .config import Settings, load_settings
from .connection import open_robot


PHRASES = (
    ("en", "Hello. I am your guide robot. The voice system is working."),
    ("ja", "こんにちは。私は案内ロボットです。音声テストは成功しました。"),
)


def synthesize(settings: Settings, lang: str, text: str) -> Path:
    """Use the OpenRouter speech endpoint already validated in prototyping."""
    if shutil.which("ffmpeg") is None:
        raise RuntimeError("ffmpeg is required: sudo apt install ffmpeg")

    voice = settings.voice_en if lang == "en" else settings.voice_ja
    response = requests.post(
        "https://openrouter.ai/api/v1/audio/speech",
        headers={
            "Authorization": f"Bearer {settings.openrouter_key}",
            "Content-Type": "application/json",
        },
        json={
            "model": settings.tts_model,
            "input": text,
            "voice": voice,
            "response_format": "mp3",
        },
        timeout=60,
    )
    if not response.ok:
        raise RuntimeError(
            f"OpenRouter TTS error {response.status_code}: {response.text[:300]}"
        )
    if "json" in response.headers.get("Content-Type", "").lower():
        raise RuntimeError("OpenRouter did not return audio data")

    name = f"go2_tts_{lang}_{uuid.uuid4().hex[:8]}"
    mp3 = Path(name + ".mp3")
    wav = Path(name + ".wav")
    mp3.write_bytes(response.content)
    subprocess.run(
        [
            "ffmpeg", "-y", "-loglevel", "error", "-i", str(mp3),
            "-ar", "44100", "-ac", "1", "-acodec", "pcm_s16le", str(wav),
        ],
        check=True,
    )
    return wav


async def main() -> None:
    settings = load_settings(require_tts=True)
    files = []
    for lang, text in PHRASES:
        print(f"Generating {lang} speech with {settings.tts_model}...")
        files.append((lang, synthesize(settings, lang, text)))

    async with open_robot(settings) as robot:
        for lang, filename in files:
            print(f"Playing {lang} test on the Go2...")
            await play_wav(robot, filename)

    print("TTS_COMMANDS_SENT: confirm that Go2 spoke clearly in both languages.")


if __name__ == "__main__":
    asyncio.run(main())
