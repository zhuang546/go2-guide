"""Offline-file test for OpenRouter STT (English and Japanese, no robot)."""

from __future__ import annotations

import argparse
from pathlib import Path

import requests
from dotenv import dotenv_values

STT_URL = "https://openrouter.ai/api/v1/audio/transcriptions"


def transcribe_audio(audio_path, api_key, model, language=None):
    """Upload a WAV and return transcript text. Sends audio to OpenRouter."""
    audio_path = Path(audio_path)
    if not audio_path.is_file():
        raise FileNotFoundError(f"Audio introuvable : {audio_path}")
    if audio_path.suffix.lower() != ".wav":
        raise ValueError("Ce test attend un fichier WAV.")
    if not api_key:
        raise ValueError("OPENROUTER_API_KEY manquante")
    data = {"model": model}
    if language:
        if language not in ("en", "ja"):
            raise ValueError("language must be en, ja, or None (auto)")
        data["language"] = language
    with audio_path.open("rb") as audio:
        response = requests.post(
            STT_URL,
            headers={"Authorization": f"Bearer {api_key}"},
            files={"file": (audio_path.name, audio, "audio/wav")},
            data=data,
            timeout=(15, 90),
        )
    if not response.ok:
        raise RuntimeError(
            f"OpenRouter STT HTTP {response.status_code}: {response.text[:400]}"
        )
    result = response.json()
    if not isinstance(result, dict):
        raise RuntimeError("Unexpected STT response shape")
    return (result.get("text") or "").strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audio_file", type=Path)
    parser.add_argument(
        "--env-file", type=Path,
        default=Path(__file__).resolve().with_name(".env"),
    )
    parser.add_argument("--language", choices=("auto", "en", "ja"), default="auto")
    args = parser.parse_args()
    if not args.env_file.is_file():
        parser.error(f"Configuration introuvable : {args.env_file}")
    config = dotenv_values(args.env_file)
    key = (config.get("OPENROUTER_API_KEY") or "").strip()
    if not key:
        parser.error("OPENROUTER_API_KEY manquante dans le fichier .env")
    model = config.get("OPENROUTER_STT_MODEL") or "openai/gpt-transcribe"
    print("Modèle STT :", model)
    print("Fichier :", args.audio_file)
    print("Langue :", args.language)
    try:
        text = transcribe_audio(
            args.audio_file, key, model,
            None if args.language == "auto" else args.language,
        )
    except (OSError, ValueError, RuntimeError, requests.RequestException) as exc:
        raise SystemExit(f"STT_ERROR : {exc}") from exc
    print("\nTRANSCRIPTION :")
    print(text or "(aucun texte reconnu)")


if __name__ == "__main__":
    main()
