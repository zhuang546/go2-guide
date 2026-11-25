"""Offline terminal simulation of voice dialogue and navigation messages.

Type a user utterance, or ':GO_STRAIGHT', ':MOVING_OBSTACLE', ':PATH_CLEAR',
':ARRIVED', etc. This script does not connect to the Go2 or move it.
"""

from .dialogue import DialogueController


def main() -> None:
    controller = DialogueController()
    print("Offline guide dialogue (A/B). Type :quit to exit.")
    print("Try: Take me to Location A | Yes | :ROUTE_STARTED | :GO_STRAIGHT | :ARRIVED")
    while True:
        try:
            utterance = input(f"[{controller.state.value}] > ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if utterance.lower() in {":quit", ":exit"}:
            return
        if not utterance:
            continue

        if utterance.startswith(":"):
            result = controller.on_navigation_event(utterance[1:])
        else:
            result = controller.on_user_text(utterance)
        if result is None:
            print("(no announcement)")
            continue
        print("Go2 says:", result.speech)
        if result.navigation_command:
            print("NAV INTEGRATION COMMAND:", result.navigation_command)
            print("(simulation only; no motor command sent)")


if __name__ == "__main__":
    main()
