"""AudioHub file upload and one-shot playback on the Go2's loudspeaker."""

from __future__ import annotations

import asyncio
import contextlib
import io
import json
import wave
from pathlib import Path

from unitree_webrtc_connect.webrtc_audiohub import WebRTCAudioHub


def _audio_items(response: dict) -> list[dict]:
    data = response.get("data", {})
    if isinstance(data, dict):
        data = data.get("data", data)
    if isinstance(data, str):
        data = json.loads(data)
    return data.get("audio_list", []) if isinstance(data, dict) else []


async def play_wav(robot, filename: Path, *, delete_after: bool = True) -> None:
    """Upload a WAV, play it once, and optionally remove it from the robot.

    A copy on disk is retained for local playback and inspection. Uploading
    stores the audio temporarily on the robot; it is not a live audio stream.
    """
    filename = Path(filename).resolve()
    if not filename.is_file():
        raise FileNotFoundError(filename)

    with wave.open(str(filename), "rb") as src:
        duration = src.getnframes() / src.getframerate()

    hub = WebRTCAudioHub(robot)
    audio_id = None
    try:
        # This driver prints the base64 contents of each audio chunk.
        # Avoid dumping the sound or a large log into the terminal.
        with contextlib.redirect_stdout(io.StringIO()):
            await hub.upload_audio_file(str(filename))

        for _ in range(10):
            items = _audio_items(await hub.get_audio_list())
            found = next(
                (item for item in items if item.get("CUSTOM_NAME") == filename.stem),
                None,
            )
            if found:
                audio_id = found["UNIQUE_ID"]
                break
            await asyncio.sleep(1)

        if audio_id is None:
            raise RuntimeError(f"Robot did not list uploaded audio: {filename.name}")

        print(f"Playing on Go2 speaker: {filename.name}")
        await hub.play_by_uuid(audio_id)
        await asyncio.sleep(duration + 1.5)
    finally:
        if delete_after and audio_id is not None:
            try:
                await hub.delete_record(audio_id)
            except Exception as exc:
                print(f"Warning: could not remove test audio from Go2: {type(exc).__name__}")
