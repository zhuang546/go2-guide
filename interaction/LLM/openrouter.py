"""OpenRouter chat, transcription and speech transport."""

import asyncio
import base64
import json
import os
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import HTTPRedirectHandler, Request, build_opener


API_URL = "https://openrouter.ai/api/v1"
TTS_MODEL_ZH = "bytedance-seed/seed-tts-3-0"
TTS_VOICE_ZH = "multi_female_cancan_v3_uranus_bigtts"
ENV_FILE = Path(__file__).with_name(".env")


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class OpenRouterHTTPError(RuntimeError):
    def __init__(self, path, status):
        super().__init__(f"OpenRouter {path} returned HTTP {status}.")
        self.status = status


def env_settings():
    """Return a lookup that reads the environment first, then the local `.env`."""
    config = {}
    if ENV_FILE.is_file():
        for line in ENV_FILE.read_text(encoding="utf-8-sig").splitlines():
            line = line.strip()
            if line and not line.startswith("#"):
                name, _, value = line.partition("=")
                config[name.strip()] = value.strip().strip("\"'")
    return lambda name, default="": os.environ.get(name) or config.get(name) or default


class OpenRouterClient:
    def __init__(
        self, key, model, stt_model, tts_model, voice, *,
        stt_language="", voice_zh=TTS_VOICE_ZH, voice_en="af_heart", tts_model_zh=TTS_MODEL_ZH,
    ):
        self.key = key
        self.model = model
        self.stt_model = stt_model
        self.stt_language = stt_language
        # Kokoro speaks Chinese slowly and drops Latin letters such as the "A" in 「地点A」.
        self.tts_models = {"ja": tts_model, "zh": tts_model_zh, "en": tts_model}
        self.voices = {"ja": voice, "zh": voice_zh, "en": voice_en}

    @classmethod
    def from_env(cls):
        setting = env_settings()
        key = setting("OPENROUTER_API_KEY")
        if not key or not key.isascii() or any(char.isspace() for char in key):
            raise RuntimeError(f"Set OPENROUTER_API_KEY in {ENV_FILE}.")
        return cls(
            key,
            setting("OPENROUTER_MODEL", "deepseek/deepseek-v4.1-flash"),
            setting("OPENROUTER_STT_MODEL", "openai/gpt-4o-mini-transcribe"),
            setting("OPENROUTER_TTS_MODEL", "hexgrad/kokoro-82m"),
            setting("TTS_VOICE_JA", "jf_alpha"),
            stt_language=setting("OPENROUTER_STT_LANGUAGE"),
            voice_zh=setting("TTS_VOICE_ZH", TTS_VOICE_ZH),
            voice_en=setting("TTS_VOICE_EN", "af_heart"),
            tts_model_zh=setting("OPENROUTER_TTS_MODEL_ZH", TTS_MODEL_ZH),
        )

    def _post(self, path, payload, *, timeout):
        request = Request(
            f"{API_URL}/{path}",
            data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
            headers={
                "Authorization": f"Bearer {self.key}",
                "Content-Type": "application/json",
            },
        )
        try:
            with build_opener(NoRedirect()).open(request, timeout=timeout) as response:
                return response.read(), response.headers.get_content_type()
        except HTTPError as error:
            status = error.code
            error.close()
            raise OpenRouterHTTPError(path, status) from None
        except (URLError, OSError):
            raise RuntimeError(f"OpenRouter {path} timed out or was unreachable.") from None

    async def _post_json(self, path, payload, *, timeout):
        data, _ = await asyncio.to_thread(self._post, path, payload, timeout=timeout)
        try:
            return json.loads(data)
        except (ValueError, UnicodeError):
            raise RuntimeError(f"OpenRouter {path} returned invalid JSON.") from None

    async def chat(self, messages, tools):
        payload = {
            "model": self.model,
            "messages": messages,
            "tools": tools,
            "tool_choice": "auto",
            "max_tokens": 512,
            "provider": {"require_parameters": True},
        }
        try:
            result = await self._post_json("chat/completions", payload, timeout=15)
        except OpenRouterHTTPError as error:
            if error.status not in {502, 503, 504}:
                raise
            await asyncio.sleep(0.25)
            result = await self._post_json("chat/completions", payload, timeout=15)
        try:
            choice = result["choices"][0]
            message = choice["message"]
            if (
                choice["finish_reason"] not in ("stop", "tool_calls")
                or message["role"] != "assistant"
                or message.get("refusal")
            ):
                raise ValueError
            fields = ("role", "content", "tool_calls", "reasoning_details")
            return {field: message[field] for field in fields if field in message and message[field] is not None}
        except (IndexError, KeyError, TypeError, ValueError):
            raise RuntimeError("OpenRouter returned an incomplete chat reply.") from None

    async def transcribe(self, recording, audio_format):
        payload = {
            "model": self.stt_model,
            "input_audio": {"data": base64.b64encode(recording).decode("ascii"), "format": audio_format},
        }
        if self.stt_language:
            payload["language"] = self.stt_language
        result = await self._post_json("audio/transcriptions", payload, timeout=25)
        text = result.get("text") if isinstance(result, dict) else None
        if not isinstance(text, str):
            raise RuntimeError("OpenRouter returned an invalid transcript.")
        return text.strip()

    async def synthesize(self, text, *, language="ja"):
        audio, content_type = await asyncio.to_thread(
            self._post,
            "audio/speech",
            {"model": self.tts_models[language], "voice": self.voices[language], "input": text, "response_format": "mp3"},
            timeout=25,
        )
        if not audio or content_type not in {"audio/mpeg", "audio/mp3", "application/octet-stream"}:
            raise RuntimeError("OpenRouter returned no MP3 audio.")
        return audio
