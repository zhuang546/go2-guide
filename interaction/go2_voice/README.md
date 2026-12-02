# Go2 Guide — Voice Interaction (EN/JA)

Python module for the **interaction team** of the Go2 classroom guide-dog prototype.
It follows `PROJECT_OVERVIEW_en.md`: destinations **Location A** / **Location B**;
confirm before routing; announce direction, obstacles, stop, and arrival. This
module is independent of the navigation team and **does not actuate motors**.

## What is here?

| Component | Files | Status |
|---|---|---|
| Go2 Ethernet/WebRTC + AES | `connection.py`, `config.py`, `check_connection.py` | Confirmed in terminal tests on development PC; packaged code requires central-PC retest |
| Go2 microphone | `check_microphone.py` | Robot voice captured, initially quiet |
| Go2 loudspeaker | `audiohub.py`, `check_speaker.py` | Audible beep confirmed |
| OpenRouter speech synthesis (EN/JA) | `check_tts.py` | Both languages audible through Go2 |
| OpenRouter speech-to-text | `check_stt.py` | `Allô ?`, EN + JA speech verified on WAV files |
| Original WebRTC VAD | `vad.py` | **Not suitable** for our noisy sample: returned 7.90s at modes 2/3 |
| Silero VAD | `silero_pipeline.py`, `check_vad_silero.py` | Two speech segments in 7.9s sample |
| Combined VAD -> STT | `speech_segments.py`, `check_vad_stt.py` | `Allô ?`, EN navigation phrase, JA navigation phrase verified on recorded samples |
| Speech -> dialogue -> TTS on PC | `check_voice_dialogue.py` | EN console/TTS simulation observed, JA parsing and replies improved with new offline tests; new bundle needs user retest |
| A/B dialogue and navigation event simulator | `dialogue.py`, `demo_dialogue.py` | EN route start, directions and arrival observed; offline tests pass |

**Important distinction:** the Go2's own microphone and speaker were tested
separately. The complete *live* pipeline from the Go2 microphone to the Go2
speaker is **not yet integrated**. `check_voice_dialogue` uses a **WAV file**
as input and plays TTS on the **PC speaker**, not Go2.

## Repository layout

```text
interaction/go2_voice/
  .env.example                Safe environment template
  .gitignore                  Ignore secrets and generated audio
  requirements.txt            Python packages
  config.py / connection.py   AES + route-selected ICE IP for Go2
  audiohub.py                 Robot speaker upload/play helper
  check_connection.py         Robot WebRTC connectivity test
  check_microphone.py         Robot microphone WAV capture test
  check_speaker.py            Robot speaker beep test
  check_tts.py                EN/JA voice test through robot speaker
  check_stt.py                WAV -> OpenRouter STT
  vad.py                      Old WebRTC VAD experiment (reference only)
  silero_pipeline.py          Shared Silero audio helpers
  speech_segments.py          Merge VAD pauses shorter than 800ms
  check_vad_silero.py         WAV -> speech segments
  check_vad_stt.py            WAV -> segments -> STT
  dialogue.py                 Deterministic bilingual A/B dialogue
  demo_dialogue.py            Keyboard-based simulation, no motors
  check_voice_dialogue.py    WAV -> VAD -> STT -> dialogue -> PC TTS
  tests/                      Offline unit tests
  TEST_RECORD.md              What was actually verified
  NAVIGATION_CONTRACT.md      Proposed interface; not finalized ROS schema
  HANDOFF_TO_GITHUB.md        User-run Git steps and central-PC setup
```

## Install on Ubuntu 22.04 / central PC

Run from repository root, using a local Python environment:

```bash
cd ~/go2-guide
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r interaction/go2_voice/requirements.txt
sudo apt install -y ffmpeg alsa-utils
```

Optional PortAudio system libraries may be needed for the WebRTC driver's
requirements. The VAD stack installs Torch and may be large. Run the code
without ROS2 for module-specific testing; agree on ROS2 Humble transport
with navigation team before integration.

Create a **local-only** secret config:

```bash
cp interaction/go2_voice/.env.example interaction/go2_voice/.env
chmod 600 interaction/go2_voice/.env
nano interaction/go2_voice/.env
```

Populate `UNITREE_ROBOT_IP`, `UNITREE_AES_128_KEY` (32 hexadecimal chars for
our observed firmware) and `OPENROUTER_API_KEY`. Never commit `.env`.
You may point hardware test commands to a secret file outside this module by
setting `GO2_ENV_FILE` to the full path. Offline speech commands accept
`--env-file` explicitly.

### Offline tests (no robot)

```bash
cd ~/go2-guide
source .venv/bin/activate
python -m unittest discover -s interaction/go2_voice/tests -v
python -m compileall -q interaction/go2_voice
python -m interaction.go2_voice.demo_dialogue
```

Example keyboard dialogue (type the commands, not including `>`):

```text
> Take me to location A
Go2 says: Do you want to go to Location A?
> Yes
NAV INTEGRATION COMMAND: {'type': 'START_ROUTE', 'destination': 'A'}
> :ROUTE_STARTED
> :GO_STRAIGHT
> :ARRIVED
```

The prefix `:` means a **navigation-side event**, not something the user says.
No actual navigation message leaves the simulator.

### STT only (file from Go2 or laptop)

Use an existing WAV and an OpenRouter key:

```bash
python -m interaction.go2_voice.check_stt \
  /path/to/recording.wav \
  --env-file interaction/go2_voice/.env --language en
```

`--language en` and `--language ja` specify STT language; `auto` omits the
hint. `check_stt` sends the WAV file to the OpenRouter API, which may be billed.

### VAD (16 kHz PCM mono) -> STT

Silero expects a 16 kHz signed 16-bit **mono** WAV. Convert Go2's 48 kHz
captured WAV once with `ffmpeg` (not a new recording):

```bash
mkdir -p /tmp/go2-vad
ffmpeg -y -loglevel error -i /path/to/go2-mic-test.wav \
  -ac 1 -ar 16000 -c:a pcm_s16le /tmp/go2-vad/mic_16k.wav
python -m interaction.go2_voice.check_vad_silero /tmp/go2-vad/mic_16k.wav
python -m interaction.go2_voice.check_vad_stt /tmp/go2-vad/mic_16k.wav \
  --env-file interaction/go2_voice/.env --language auto
```

The tested settings are `threshold=0.5`, `min_silence_duration_ms=700`,
`speech_pad_ms=200`; VAD segments less than **800 ms apart** are merged
for a more complete sentence (especially Japanese). This is **not** a fixed
speech-duration limit. Real-time streaming VAD is **not yet implemented**.

### WAV -> dialogue -> spoken reply on the **PC**

```bash
python -m interaction.go2_voice.check_voice_dialogue \
  --env-file interaction/go2_voice/.env --language en
```

Then type an actual 16 kHz WAV path, or `text:Yes`, or navigation simulator
events prefixed by `:` (e.g. `:ROUTE_STARTED`). Use `:lang ja` to switch STT
language; `--no-tts` to skip the cloud TTS and local speaker playback.

```text
[idle | en] > /tmp/go2-vad/command_en.wav
Go2 says: Do you want to go to Location A?
[wait_confirmation | en] > text:Yes
NAVIGATION SIMULÉE: {'type': 'START_ROUTE', 'destination': 'A'}
[starting | en] > :ROUTE_STARTED
[navigating | en] > :ARRIVED
```

Only the **first nonempty** VAD segment in one WAV file is treated as a user
turn to prevent a single recording from auto-confirming its own destination.
For a spoken "Yes", record it separately. Neither the cloud STT nor VAD is
reliable enough to act as the robot's only emergency-stop mechanism.

### Go2 hardware checks — ONLY on the PC physically linked to the robot

Before connecting, verify route and physical control ownership. A Go2 was
reachable via WebRTC signaling at `192.168.123.161:9991` in our tests; on
that setup `192.168.123.18` did not expose that WebRTC service. Do not hardcode
the **PC Ethernet IP**. `connection.py` asks the OS routing table for its
local source address and selects that address for ICE while preserving Wi-Fi
for OpenRouter. **No script reconfigures network interfaces.**

```bash
ip -4 route get 192.168.123.161
python -m interaction.go2_voice.check_connection
python -m interaction.go2_voice.check_microphone
aplay go2-mic-test.wav
python -m interaction.go2_voice.check_speaker
python -m interaction.go2_voice.check_tts
```

These tests **do not move the robot**. Avoid simultaneous WebRTC clients,
including the official mobile application. The 8-second diagnostic recording
is not a production speech cut-off.

## Unfinished work

1. Integrate live Go2 audio -> real-time Silero VAD -> STT -> dialogue ->
   TTS -> Go2 speaker, and handle echo (robot hearing its own voice).
2. Retest new bilingual parser and full voice simulation on both computers.
3. Harden start/stop handling, timeouts, language detection and noisy-room
   ASR with more speakers; measure false positives and false negatives.
4. Negotiate the real ROS2 navigation command/event transport, including
   explicit, safe and immediate stop semantics, with the navigation team.
5. Add network retry, disconnection handling and a single owner of WebRTC on
   the shared central PC.

**Safety:** Educational classroom prototype only, not an independent travel
or assistive-device safety certification. Do not depend on voice processing
for the physical robot's emergency stop.
