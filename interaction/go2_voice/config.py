"""Non-secret settings. Resolve .env from a predictable project location."""

from __future__ import annotations

import os
import re
from dataclasses import dataclass
from ipaddress import IPv4Address
from pathlib import Path

from dotenv import load_dotenv

MODULE_DIR = Path(__file__).resolve().parent


@dataclass(frozen=True)
class Settings:
    robot_ip: str
    aes_key: str
    openrouter_key: str
    tts_model: str
    voice_en: str
    voice_ja: str


def load_settings(require_tts: bool = False) -> Settings:
    """Accept the module .env, or a legacy repo-root .env, or OS variables."""
    env_override = os.getenv("GO2_ENV_FILE")
    if env_override:
        env_path = Path(env_override).expanduser()
        if not env_path.is_file():
            raise RuntimeError(f"GO2_ENV_FILE does not exist: {env_path}")
        load_dotenv(env_path, override=False)
    else:
        for env_path in (MODULE_DIR / ".env", MODULE_DIR.parent.parent / ".env"):
            if env_path.is_file():
                load_dotenv(env_path, override=False)
                break

    robot_ip = os.getenv("UNITREE_ROBOT_IP", "").strip()
    aes_key = os.getenv("UNITREE_AES_128_KEY", "").strip()
    openrouter_key = os.getenv("OPENROUTER_API_KEY", "").strip()

    if not robot_ip:
        raise RuntimeError("UNITREE_ROBOT_IP is missing. Configure go2_voice/.env.")
    try:
        IPv4Address(robot_ip)
    except ValueError as exc:
        raise RuntimeError("UNITREE_ROBOT_IP must be a valid IPv4 address.") from exc

    if not re.fullmatch(r"[0-9a-fA-F]{32}", aes_key):
        raise RuntimeError("UNITREE_AES_128_KEY must be 32 hexadecimal characters.")

    if require_tts and not openrouter_key:
        raise RuntimeError("OPENROUTER_API_KEY is required for TTS; do not commit it.")

    return Settings(
        robot_ip=robot_ip,
        aes_key=aes_key,
        openrouter_key=openrouter_key,
        tts_model=os.getenv("OPENROUTER_TTS_MODEL", "hexgrad/kokoro-82m"),
        voice_en=os.getenv("TTS_VOICE_EN", "af_heart"),
        voice_ja=os.getenv("TTS_VOICE_JA", "jf_alpha"),
    )
