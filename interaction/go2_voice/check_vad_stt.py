"""Offline VAD -> STT test. Uses Silero and merges pauses shorter than 800ms."""

import argparse
from pathlib import Path

from dotenv import dotenv_values

from .check_stt import transcribe_audio
from .silero_pipeline import RATE, get_segments, make_model, read_16k_wav, write_segment
from .speech_segments import merge_segments


def recognize_segments(audio_file, config, *, language="auto", output_dir=None, model=None):
    """Return nonempty recognized strings, one per merged speech segment."""
    pcm = read_16k_wav(audio_file)
    detected = get_segments(pcm, model or make_model(), pad_ms=200)
    segments = merge_segments(detected, sample_rate=RATE, max_gap_ms=800)
    print(f"Segments détectés : {len(segments)}")
    folder = Path(output_dir or "/tmp/go2-vad/pipeline")
    folder.mkdir(parents=True, exist_ok=True)
    transcripts = []
    for n, seg in enumerate(segments, 1):
        path = folder / f"{Path(audio_file).stem}_{n:02d}.wav"
        write_segment(path, pcm, seg["start"], seg["end"])
        print(f"\nSegment {n} ({seg['start']/RATE:.2f}s - {seg['end']/RATE:.2f}s)")
        text = transcribe_audio(
            path,
            config["OPENROUTER_API_KEY"],
            config.get("OPENROUTER_STT_MODEL") or "openai/gpt-transcribe",
            None if language == "auto" else language,
        )
        print("TEXTE RECONNU :" if text else "Aucun texte reconnu : segment ignoré.", text)
        if text:
            transcripts.append(text)
    return transcripts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audio_file", type=Path)
    parser.add_argument("--env-file", type=Path, required=True)
    parser.add_argument("--language", choices=("auto", "en", "ja"), default="auto")
    parser.add_argument("--output-dir", type=Path, default=Path("/tmp/go2-vad/pipeline"))
    args = parser.parse_args()
    config = dotenv_values(args.env_file)
    if not config.get("OPENROUTER_API_KEY"):
        parser.error("OPENROUTER_API_KEY manquante")
    recognize_segments(args.audio_file, config, language=args.language, output_dir=args.output_dir)


if __name__ == "__main__":
    main()
