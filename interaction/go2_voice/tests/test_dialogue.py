"""No robot, OpenRouter credentials, or ROS 2 needed for these tests."""

import unittest

from interaction.go2_voice.dialogue import DialogueController, State


class DialogueControllerTests(unittest.TestCase):
    def test_confirm_before_route(self):
        session = DialogueController()
        request = session.on_user_text("Take me to Location A")
        self.assertIn("Do you want", request.speech)
        self.assertIsNone(request.navigation_command)
        self.assertEqual(session.state, State.WAIT_CONFIRMATION)
        accepted = session.on_user_text("Yes")
        self.assertEqual(accepted.navigation_command, {"type": "START_ROUTE", "destination": "A"})
        self.assertEqual(session.state, State.STARTING)
        session.on_navigation_event("ROUTE_STARTED")
        self.assertEqual(session.state, State.NAVIGATING)

    def test_rejection_does_not_start_motion(self):
        session = DialogueController()
        session.on_user_text("I'd like to go to Location B")
        response = session.on_user_text("No")
        self.assertIsNone(response.navigation_command)
        self.assertEqual(session.state, State.IDLE)

    def test_japanese_confirmation(self):
        session = DialogueController()
        response = session.on_user_text("B地点に行きたい")
        self.assertIn("地点B", response.speech)
        accepted = session.on_user_text("はい")
        self.assertEqual(accepted.navigation_command["destination"], "B")

    def test_moving_obstacle_pause_and_resume(self):
        session = DialogueController()
        session.on_user_text("Take me to Location A")
        session.on_user_text("Yes")
        session.on_navigation_event("ROUTE_STARTED")
        blocked = session.on_navigation_event("MOVING_OBSTACLE")
        self.assertIn("stop and wait", blocked.speech)
        self.assertEqual(session.state, State.PAUSED)
        self.assertIsNone(session.on_navigation_event("TURN_LEFT"))
        resumed = session.on_navigation_event("PATH_CLEAR")
        self.assertIn("continue", resumed.speech)
        self.assertEqual(session.state, State.NAVIGATING)

    def test_static_obstacle_guidance(self):
        session = DialogueController()
        session.on_user_text("Location B")
        session.on_user_text("Yes")
        session.on_navigation_event("ROUTE_STARTED")
        message = session.on_navigation_event("STATIC_OBSTACLE")
        self.assertIn("obstacle ahead", message.speech)
        self.assertIsNone(message.navigation_command)

    def test_arrival_ends_navigation(self):
        session = DialogueController()
        session.on_user_text("Location B")
        session.on_user_text("Yes")
        session.on_navigation_event("ROUTE_STARTED")
        message = session.on_navigation_event("ARRIVED")
        self.assertIn("Location B", message.speech)
        self.assertEqual(session.state, State.IDLE)

    def test_stop_always_forwards_to_navigation(self):
        session = DialogueController()
        response = session.on_user_text("Stop")
        self.assertEqual(response.navigation_command, {"type": "STOP_REQUEST"})
        self.assertEqual(session.state, State.IDLE)

    def test_stop_waits_for_navigation_ack(self):
        session = DialogueController()
        session.on_user_text("Location A")
        session.on_user_text("Yes")
        session.on_navigation_event("ROUTE_STARTED")
        response = session.on_user_text("Stop")
        self.assertEqual(response.navigation_command, {"type": "STOP_REQUEST"})
        self.assertEqual(session.state, State.STOPPING)
        self.assertNotIn("stopped", response.speech.lower())
        ack = session.on_navigation_event("STOPPED")
        self.assertIn("stopped", ack.speech.lower())
        self.assertEqual(session.state, State.IDLE)


if __name__ == "__main__":
    unittest.main()
