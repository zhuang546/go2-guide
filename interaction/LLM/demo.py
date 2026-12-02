"""Run the Go2 destination dialogue with a browser microphone or typed input."""

import argparse
import asyncio
import json

from .dialogue import PROMPT_PATH, TOOLS, Destination, Dialogue, State, system_message
from .openrouter import OpenRouterClient


DESTINATIONS = (
    Destination("A", "地点A", ("A地点", "エー", "エー地点", "エーの地点", "地点艾", "地点爱"), x=1.0, y=0.0, yaw=0.0),
    Destination("B", "地点B", ("B地点", "ビー", "ビー地点", "ビーの地点", "BE", "地点比", "地点笔"), x=2.0, y=0.0, yaw=0.0),
)


async def run_text(client):
    async def speak(text):
        print(f"Go2: {text}", flush=True)

    async def submit(destination, request_id):
        target = {"x": destination.x, "y": destination.y, "yaw": destination.yaw, "request_id": request_id}
        print(f"Simulated destination {destination.id}: {json.dumps(target)}", flush=True)
        return "accepted"

    async def chat(messages, tools):
        try:
            return await client.chat(messages, tools)
        except RuntimeError as error:
            print(error, flush=True)
            raise

    dialogue = Dialogue(DESTINATIONS, chat, speak, submit)
    await dialogue.prompt()
    while dialogue.state not in {State.COMPLETE, State.UNKNOWN}:
        try:
            text = await asyncio.to_thread(input, "> ")
        except EOFError:
            return
        if text == ":quit":
            return
        await dialogue.on_text(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--text", action="store_true", help="use terminal input instead of audio")
    mode.add_argument("--show-prompt", action="store_true", help="print the initial system message and tool schemas")
    parser.add_argument("--port", type=int, default=8765, help="loopback port for the browser demo")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    try:
        if args.show_prompt:
            prompt = system_message(PROMPT_PATH.read_text(encoding="utf-8"))
            print(json.dumps({"messages": [prompt], "tools": TOOLS, "tool_choice": "auto"}, ensure_ascii=False, indent=2))
            return
        client = OpenRouterClient.from_env()
        if args.text:
            asyncio.run(run_text(client))
        else:
            from .browser import serve

            serve(args.port, DESTINATIONS, client)
    except (OSError, RuntimeError, UnicodeError) as error:
        parser.exit(1, f"{error}\n")
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
