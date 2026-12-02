"""Offline interval merging tests; no robot and no external dependencies."""

import unittest

from interaction.go2_voice.speech_segments import merge_segments


class MergeSegmentsTests(unittest.TestCase):
    def test_japanese_pause_is_merged(self):
        segments = [
            {"start": 11680, "end": 38080},
            {"start": 43360, "end": 67200},
        ]
        merged = merge_segments(segments, max_gap_ms=800)
        self.assertEqual(merged, [{"start": 11680, "end": 67200}])
        self.assertEqual(len(segments), 2)

    def test_separate_utterances_stay_separate(self):
        data = [{"start": 100, "end": 500}, {"start": 16000, "end": 20000}]
        self.assertEqual(len(merge_segments(data)), 2)

    def test_overlap_merges_without_modifying_source(self):
        original = [{"start": 20, "end": 60}, {"start": 40, "end": 100}]
        self.assertEqual(merge_segments(original), [{"start": 20, "end": 100}])
        self.assertEqual(original[0]["end"], 60)

    def test_bad_interval_rejected(self):
        with self.assertRaises(ValueError):
            merge_segments([{"start": 100, "end": 100}])


if __name__ == "__main__":
    unittest.main()
