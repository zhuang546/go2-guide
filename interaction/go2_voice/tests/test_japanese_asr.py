"""Regression tests based on the actual Japanese STT outputs from the user."""

import unittest

from interaction.go2_voice.dialogue import DialogueController, State


class JapaneseSpeechTests(unittest.TestCase):
    def test_japanese_location_a_real_transcript(self):
        controller = DialogueController()
        result = controller.on_user_text("場所をAまで案内してください。")
        self.assertIn("地点A", result.speech)
        self.assertNotIn("Please", result.speech)
        self.assertIsNone(result.navigation_command)
        self.assertEqual(controller.state, State.WAIT_CONFIRMATION)
        result = controller.on_user_text("はい")
        self.assertEqual(result.navigation_command, {"type": "START_ROUTE", "destination": "A"})
        self.assertIn("経路", result.speech)
        result = controller.on_navigation_event("ROUTE_STARTED")
        self.assertIn("開始", result.speech)
        self.assertIn("地点A", controller.on_navigation_event("ARRIVED").speech)

    def test_japanese_response_when_asr_emits_latin_words(self):
        controller = DialogueController()
        result = controller.on_user_text("Location B", language_hint="ja")
        self.assertIn("地点B", result.speech)
        self.assertEqual(controller.language, "ja")

    def test_unrecognized_japanese_asks_in_japanese(self):
        controller = DialogueController()
        result = controller.on_user_text("案内してください")
        self.assertIn("地点A", result.speech)
        self.assertNotIn("Please", result.speech)

    def test_stop_remains_separate_from_confirmation(self):
        controller = DialogueController()
        controller.on_user_text("場所Aまで案内してください")
        result = controller.on_user_text("停止してください")
        self.assertEqual(result.navigation_command, {"type": "STOP_REQUEST"})
        self.assertEqual(controller.state, State.IDLE)


if __name__ == "__main__":
    unittest.main()
