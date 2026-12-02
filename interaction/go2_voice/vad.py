"""Legacy WebRTC VAD experiment, kept for comparison with Silero.

    IMPORTANT: The noisy Go2 test was detected as a single 7.9s segment even
    at aggressiveness mode 3. Use `check_vad_silero` for current tests.
"""

from __future__ import annotations

import argparse
import wave
from collections import deque
from pathlib import Path

import webrtcvad

RATE = 16000
FRAME_MS = 20
FRAME_SAMPLES = RATE * FRAME_MS // 1000
FRAME_BYTES = FRAME_SAMPLES * 2


class SpeechDetector:
    def __init__(self, mode=2):
        self.vad = webrtcvad.Vad(mode)
        self.pre_roll = deque(maxlen=12)
        self.end_window = deque(maxlen=35)
        self.recording = None

    def process(self, frame):
        if len(frame) != FRAME_BYTES:
            raise ValueError("Invalid PCM frame size")
        voiced = self.vad.is_speech(frame, RATE)
        if self.recording is None:
            self.pre_roll.append((frame, voiced))
            if len(self.pre_roll) == 12 and sum(v for _, v in self.pre_roll) >= 7:
                self.recording = [audio for audio, _ in self.pre_roll]
                self.pre_roll.clear()
                self.end_window.clear()
            return None
        self.recording.append(frame)
        self.end_window.append(voiced)
        if len(self.end_window) == 35 and sum(not v for v in self.end_window) >= 30:
            result = b"".join(self.recording)
            self.recording = None
            self.end_window.clear()
            self.pre_roll.clear()
            return result
        return None

    def flush(self):
        if self.recording is None:
            return None
        result = b"".join(self.recording)
        self.recording = None
        return result


def write_pcm(path, pcm):
    with wave.open(str(path), "wb") as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(RATE)
        wav.writeframes(pcm)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audio_file", type=Path)
    parser.add_argument("--output-dir", type=Path, default=Path("/tmp/go2-vad/webrtc"))
    parser.add_argument("--mode", type=int, choices=range(4), default=2)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    detector = SpeechDetector(args.mode)
    count = 0

    def save(data, reason):
        nonlocal count
        count += 1
        path = args.output_dir / f"{args.audio_file.stem}_{count:02d}.wav"
        write_pcm(path, data)
        print(f"PAROLE {count}: {len(data)/(2 * RATE):.2f}s ({reason}) -> {path}")

    with wave.open(str(args.audio_file), "rb") as src:
        if (src.getnchannels(), src.getsampwidth(), src.getframerate(), src.getcomptype()) != (1, 2, RATE, "NONE"):
            raise SystemExit("WAV PCM 16 bits mono 16000 Hz requis.")
        while True:
            frame = src.readframes(FRAME_SAMPLES)
            if len(frame) != FRAME_BYTES:
                break
            completed = detector.process(frame)
            if completed:
                save(completed, "silence détecté")

    remaining = detector.flush()
    if remaining:
        save(remaining, "fin du fichier")
    print(f"Segments détectés : {count}")


if __name__ == "__main__":
    main()
