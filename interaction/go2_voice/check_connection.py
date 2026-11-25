"""Connectivity smoke test; no motion, microphone or speech commands."""

import asyncio

from .config import load_settings
from .connection import open_robot


async def main() -> None:
    settings = load_settings()
    async with open_robot(settings):
        print("WEBRTC_OK: ICE, peer and data channel validated.")


if __name__ == "__main__":
    asyncio.run(main())
