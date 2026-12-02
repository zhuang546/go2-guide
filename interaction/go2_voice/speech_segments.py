"""Pure-Python helpers to group VAD timestamps into complete utterances."""

from __future__ import annotations


def merge_segments(segments, sample_rate=16000, max_gap_ms=800):
    """Merge Silero intervals separated by short pauses (not a speech limit).

    A real STOP should be delivered through a navigation-side independent
    safety channel: VAD, network STT and delayed merging are not real-time.
    """
    if not 0 <= max_gap_ms <= 5000:
        raise ValueError("max_gap_ms must be in [0, 5000]")
    if sample_rate <= 0:
        raise ValueError("sample_rate must be positive")
    gap_samples = round(sample_rate * max_gap_ms / 1000)
    merged = []
    for segment in sorted(segments, key=lambda s: s["start"]):
        start, end = int(segment["start"]), int(segment["end"])
        if start < 0 or end <= start:
            raise ValueError("Invalid speech interval")
        if merged and start - merged[-1]["end"] <= gap_samples:
            merged[-1]["end"] = max(merged[-1]["end"], end)
        else:
            merged.append({"start": start, "end": end})
    return merged
