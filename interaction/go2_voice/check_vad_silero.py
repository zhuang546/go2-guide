"""Test Silero VAD on a noisy Go2 or laptop microphone 16k WAV."""

import argparse
from pathlib import Path

from .silero_pipeline import RATE, get_segments, make_model, read_16k_wav, write_segment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audio_file", type=Path)
    parser.add_argument("--threshold", type=float, default=0.5)
    parser.add_argument("--output-dir", type=Path, default=Path("/tmp/go2-vad/silero"))
    args = parser.parse_args()
    if not 0 < args.threshold < 1:
        parser.error("--threshold must be in (0,1)")
    pcm = read_16k_wav(args.audio_file)
    segments = get_segments(pcm, make_model(), threshold=args.threshold, pad_ms=200)
    print("Durée totale :", round(len(pcm)/RATE, 2), "s")
    print("Segments détectés :", len(segments))
    for n, seg in enumerate(segments, 1):
        path = args.output_dir / f"{args.audio_file.stem}_{n:02d}.wav"
        write_segment(path, pcm, seg["start"], seg["end"])
        print(f"PAROLE {n}: {seg['start']/RATE:.2f}s -> {seg['end']/RATE:.2f}s | {path}")


if __name__ == "__main__":
    main()
