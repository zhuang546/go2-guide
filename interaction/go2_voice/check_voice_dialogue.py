"""Offline end-to-end voice demo: WAV -> Silero -> STT -> dialogue -> PC TTS.

    This never connects to the robot or sends motor commands. The purpose is
    to test dialogue prompts and voice language from recorded utterances.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import requests
from dotenv import dotenv_values

from .check_vad_stt import recognize_segments
from .dialogue import DialogueController
from .silero_pipeline import make_model


def response_language(text: str) -> str:
    return "ja" if re.search(r"[\u3040-\u30ff\u3400-\u9fff]", text) else "en"


def speak_on_pc(text: str, config: dict) -> None:
    """Synthesize a response and play it on the COMPUTER (never on Go2)."""
    if shutil.which("ffmpeg") is None or shutil.which("aplay") is None:
        raise RuntimeError("Install ffmpeg and alsa-utils (aplay) on the PC")
    language = response_language(text)
    voice = (
        (config.get("TTS_VOICE_JA") or "jf_alpha") if language == "ja"
        else (config.get("TTS_VOICE_EN") or "af_heart")
    )
    response = requests.post(
        "https://openrouter.ai/api/v1/audio/speech",
        headers={
            "Authorization": f"Bearer {config['OPENROUTER_API_KEY']}",
            "Content-Type": "application/json",
        },
        json={
            "model": config.get("OPENROUTER_TTS_MODEL") or "hexgrad/kokoro-82m",
            "input": text,
            "voice": voice,
            "response_format": "mp3",
        },
        timeout=90,
    )
    response.raise_for_status()
    if "json" in response.headers.get("Content-Type", "").lower():
        raise RuntimeError("OpenRouter returned JSON instead of audio")
    with tempfile.TemporaryDirectory(prefix="go2-reply-") as directory:
        mp3 = Path(directory) / "reply.mp3"
        wav = Path(directory) / "reply.wav"
        mp3.write_bytes(response.content)
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp3),
             "-ar", "44100", "-ac", "1", "-acodec", "pcm_s16le", str(wav)],
            check=True,
        )
        subprocess.run(["aplay", "-q", str(wav)], check=True)


def run_session(config: dict, language: str, no_tts: bool) -> None:
    controller = DialogueController()
    model = make_model()  # load once for the entire offline session
    print("\n=== GO2 VOICE DIALOGUE — OFFLINE SIMULATION ===")
    print("No Go2 / no robot motion; synthesized voice plays on your PC.")
    print("Enter the path to a 16kHz mono WAV file.")
    print("text:Yes   typed user text | :ROUTE_STARTED navigation event")
    print(":GO_STRAIGHT, :ARRIVED, :STOPPED, :lang en, :lang ja, :quit\n")

    while True:
        try:
            raw = input(f"[{controller.state.value} | {language}] > ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not raw:
            continue
        if raw.lower() in {":quit", ":exit"}:
            break
        if raw.lower().startswith(":lang "):
            requested = raw.split(None, 1)[1].lower()
            if requested in ("auto", "en", "ja"):
                language = requested
                print("STT language :", language)
            else:
                print("Language must be auto, en, or ja")
            continue
        if raw.startswith(":"):
            response = controller.on_navigation_event(raw[1:])
        elif raw.startswith("text:"):
            response = controller.on_user_text(
                raw[5:].strip(),
                language_hint=language if language in ("en", "ja") else None,
            )
        else:
            path = Path(os.path.expanduser(raw))
            if not path.is_file():
                print("File not found :", path)
                continue
            try:
                texts = recognize_segments(
                    path, config, language=language,
                    output_dir=Path("/tmp/go2-vad/pipeline"), model=model,
                )
            except Exception as exc:
                print("STT_ERROR :", type(exc).__name__, str(exc))
                continue
            if not texts:
                print("(no recognized speech)")
                continue
            # One voice command per user turn. A navigation request and an
            # 'yes' within the same recording cannot bypass confirmation.
            if len(texts) > 1:
                print("Multiple speech segments: processing ONLY the first nonempty one; "
                      "record confirmation as a separate turn.")
            response = controller.on_user_text(
                texts[0],
                language_hint=language if language in ("en", "ja") else None,
            )

        if response is None:
            print("(no announcement)")
            continue
        print("Go2 says:", response.speech)
        if response.navigation_command:
            print("NAVIGATION SIMULÉE :", response.navigation_command)
            print("(not sent to any robot)")
        if response.speech and not no_tts:
            try:
                speak_on_pc(response.speech, config)
            except (OSError, RuntimeError, requests.RequestException, subprocess.CalledProcessError) as exc:
                print("TTS_ERROR :", type(exc).__name__, str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--env-file", type=Path, required=True)
    parser.add_argument("--language", choices=("en", "ja", "auto"), default="en")
    parser.add_argument("--no-tts", action="store_true")
    args = parser.parse_args()
    config = dotenv_values(args.env_file)
    if not (config.get("OPENROUTER_API_KEY") or "").strip():
        parser.error("OPENROUTER_API_KEY missing in --env-file")
    run_session(config, args.language, args.no_tts)


if __name__ == "__main__":
    main()
