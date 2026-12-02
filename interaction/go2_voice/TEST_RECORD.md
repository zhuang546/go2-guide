# Reproducible validation log (from interactive development sessions)

This report separates **user-observed results** from **new bundle tests**.
There is no claim that all Python files were retested against the robot.

## Robot / networking — confirmed on original PC

- Ubuntu `6.8.0-138-generic`; the PC had both a Wi-Fi and an Ethernet route.
- Robot controller `192.168.123.161` answered ICMP at 0% packet loss; the
  onboard address `192.168.123.18` did not expose the same local signaling
  service and returned `LocalSignalingPortError` in those tests.
- With `UNITREE_AES_128_KEY` configured, local `con_notify` signaling on
  `192.168.123.161:9991` succeeded. ICE sometimes remained at `checking`
  when PC offered both Wi-Fi and Ethernet candidates, causing
  `DataChannelTimeoutError`.
- Restricting `aioice.ice.get_host_addresses` to the **PC's route-selected**
  Ethernet IPv4 led to `ICE completed`, `Peer connected`, and
  `Data Channel Verification OK`.
- Go2 microphone recorded WAV audio; voice was quiet relative to noise;
  digital +14dB amplification improved subjective audibility.
- Go2 AudioHub speaker emitted a beep; English and Japanese Kokoro speech
  were audible through the robot.

## Offline STT / VAD — confirmed with recorded audio

- `openai/gpt-transcribe` yielded **"Allô ?"** from the full robot WAV.
- EN synthetic voice transcribed: **"Hello, I am your guide robot. The voice
  system is working."**
- JA synthetic voice transcribed: **"こんにちは。私は案内ロボットです。音声テストは成功しました。"**
- Original WebRTC VAD retained full **7.90s** as one segment even in mode 3.
- Silero VAD identified 2 segments from that noisy 7.90s clip. The later
  6.20s–6.98s segment yielded **"Allô ?"** after transcription.
- For real laptop-microphone navigation prompts:
  - EN: **"Take me to the location A."**
  - JA: **"場所Aまで案内してください。"** after merging pauses less than 800ms.
- Using `speech_pad_ms=350` harmed recognition of the short "Allô ?" clip;
  restoring **200 ms** produced successful VAD -> STT.

## Offline dialogue — observed and tested

- EN simulator: request A -> Yes -> `START_ROUTE` command -> `ROUTE_STARTED`
  -> `GO_STRAIGHT` -> `ARRIVED`, returning to idle.
- EN VAD/STT/dialogue/TTS simulation: recognized "Take me to the location
  A."; generated confirmation, planning, direction and arrival responses.
- JA initial voice simulation: STT recognized Japanese, but parsing of
  `場所をAまで案内してください` failed, prompting in English. A new parser fix and
  language hint in **this bundle** address that observed issue and pass
  offline unit tests; user has **not yet verified the new JA TTS run**.

## Verification of this delivered bundle

- `python3 -m unittest discover -s interaction/go2_voice/tests -v`:
  **16/16 unit tests passed** in the packaging environment.
- `python3 -m compileall -q interaction/go2_voice`: **passed**.
- Hardware and paid OpenRouter API calls were **not performed** in the
  packaging environment.

## Re-test checklist on the central PC

Connection, microphone, beep, EN and JA playback, STT commands from real
speakers, Japanese confirmation and navigation events; validate that the
physical stop control remains effective without the voice process.
