# Go2 voice interaction — reproducible handoff to the central PC

This folder belongs to the **interaction** team. It preserves the working Go2
WebRTC/audio experiments and provides an offline dialogue prototype based on
`PROJECT_OVERVIEW_en.md`. No module here contains motion-control commands.

The reference classroom demo uses **Location A** and **Location B**, not the
older experimental names `reception`, `exit`, and `elevator`.

## Status and verified hardware findings

The following behavior was **observed on the development PC** with a Unitree
Go2, before the code was consolidated into these modules:

| Item | Observation |
|---|---|
| Ethernet / signaling | Controller answered at `192.168.123.161:9991` |
| Authentication | Per-device AES key required for this robot |
| WebRTC | ICE completed and data channel validated after restricting host ICE candidates to the wired local IP |
| Robot microphone | Captured a mono 48 kHz WAV. Voice was audible but quiet; +14 dB digital gain helped playback |
| Robot speaker | Heard a short uploaded AudioHub beep |
| OpenRouter TTS + speaker | Heard both English and Japanese Kokoro voices through AudioHub |

**Important:** The scripts in this folder consolidate the successful terminal
experiments. These *packaged scripts* still need end-to-end revalidation on the
**central PC**, which may use a different Ethernet interface and configuration.
Offline dialogue unit tests are separate from robot hardware tests.

## Repository layout

```text
interaction/go2_voice/
  .gitignore          Excludes secrets, generated audio, caches
  .env.example        Safe configuration template; no credentials
  requirements.txt    Python dependencies
  config.py           Environment loading, validation
  connection.py       WebRTC + route-derived local ICE IPv4 address
  audiohub.py         Upload and play one WAV on the Go2 speaker
  check_connection.py
  check_microphone.py
  check_speaker.py
  check_tts.py
  dialogue.py         Deterministic A/B confirmation state machine
  demo_dialogue.py    Offline navigation-message simulation
  tests/              Offline dialogue tests
```

The audio tests use the built-in Go2 microphone and speaker. `check_tts.py`
produces **WAV files on the computer**, then uploads them using AudioHub.
The audio files can be deleted from the robot after playback.

## Setup on the central Ubuntu PC

1. Check out the team's repository and switch to the feature branch that
   contains this folder (or merge the reviewed pull request).
2. Make sure the Go2 is powered on, connected to the PC through the intended
   Ethernet link, and that the PC has a valid route to the **controller**.
   The robot controller is `192.168.123.161` in the verified lab setup;
   `192.168.123.18` exposed a different onboard host and did not expose
   the expected WebRTC signaling service in our tests.
3. Create a local Python virtual environment at the *repository root*:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r interaction/go2_voice/requirements.txt
sudo apt install -y ffmpeg alsa-utils
```

Depending on the driver installation and Ubuntu environment, PortAudio and
Python build dependencies may be needed (e.g. `portaudio19-dev`).

4. Create **local-only** secrets. Do not commit `.env` or paste keys into
   GitHub Issues, PRs, screenshots or CI logs.

```bash
cp interaction/go2_voice/.env.example interaction/go2_voice/.env
chmod 600 interaction/go2_voice/.env
nano interaction/go2_voice/.env
```

Set `UNITREE_ROBOT_IP`, `UNITREE_AES_128_KEY` and `OPENROUTER_API_KEY` as
appropriate. This Go2 requires a 32-character hexadecimal AES key for local
WebRTC. The target branch never contains this value. If you prefer a separate
secret location, set `GO2_ENV_FILE` to an absolute path before running.

5. Verify routing and the robot's power state **before** attempting WebRTC:

```bash
ip -4 route get 192.168.123.161
ping -c 4 -W 2 192.168.123.161
```

The source IP used to reach the Go2 must be on the working robot network.
The scripts **do not assign an address to the PC**. The local address is
selected from the OS route and used for WebRTC ICE candidate gathering. Wi-Fi
can remain available for OpenRouter. Do not change the central PC's existing
network configuration without consulting its administrator.

## Re-run the four hardware checks on the central PC

Run these commands from the repository root, with `.venv` activated:

```bash
# (1) Signaling + AES + ICE + validated WebRTC data channel
python -m interaction.go2_voice.check_connection

# (2) Speak near Go2; records 8 seconds locally for this test only
python -m interaction.go2_voice.check_microphone
aplay go2-mic-test.wav

# (3) Hear one quiet beep emitted by Go2 (not your PC)
python -m interaction.go2_voice.check_speaker

# (4) Hear English and Japanese TTS emitted by Go2
python -m interaction.go2_voice.check_tts
```

Keep the Unitree mobile app and other WebRTC clients closed while these tests
run; another connection may occupy the robot. A printed `SPEAKER_TEST_*`
or `TTS_*` message confirms only that commands were sent; a human must verify
that the audio was audible. The microphone WAV may be quiet and noisy.
Digital amplification increases background noise as well; it does not solve
speech-recognition accuracy. The fixed 8-second duration is **diagnostic only**,
not a production recording limit.

## Validate voice-dialogue behavior without any robot

From the repository root:

```bash
python3 -m unittest discover -s interaction/go2_voice/tests -v
python3 -m interaction.go2_voice.demo_dialogue
```

Example simulation (no robot motion):

```text
> Take me to Location A
Go2 says: Do you want to go to Location A?
> Yes
Go2 says: Requesting a route to Location A. Please wait.
NAV INTEGRATION COMMAND: {'type': 'START_ROUTE', 'destination': 'A'}
> :ROUTE_STARTED
Go2 says: Starting guidance to Location A.
> :GO_STRAIGHT
Go2 says: Go straight.
> :MOVING_OBSTACLE
Go2 says: Someone is passing. Please stop and wait.
> :PATH_CLEAR
Go2 says: Let's continue.
> :ARRIVED
Go2 says: We've arrived at Location A.
```

## Integration boundary (proposal, pending team agreement)

`dialogue.py` proposes two **intents** for the navigation team's adapter:

- `{"type":"START_ROUTE","destination":"A"}` or `"B"` **only after an explicit yes**.
- `{"type":"STOP_REQUEST"}` for an immediate user cancellation; the adapter
  must implement a *real emergency-safe robot stop* separately.

The navigation team's adapter should emit high-level events:
`ROUTE_STARTED`, `START_FAILED`, `STOPPED`, `GO_STRAIGHT`, `TURN_LEFT`,
`TURN_RIGHT`, `STOP`, `STATIC_OBSTACLE`, `MOVING_OBSTACLE`, `PATH_CLEAR`,
`ARRIVED`. The dialogue controller only turns
these events into short spoken cues. Physical movement, obstacle sensing,
route changes, and deciding that an obstacle has cleared all remain in the
**navigation** subsystem. A `START_ROUTE` request does not produce a "guidance started" announcement
until `ROUTE_STARTED` arrives. A `STOP_REQUEST` does not produce a
"guidance stopped" announcement until `STOPPED` arrives. These
messages are a proposal, **not a finalized ROS 2 topic or service schema**.

**Critical safety condition:** navigation should stop the robot before
reporting `MOVING_OBSTACLE`, and should resume only after the crossing is
confirmed clear. The voice subsystem cannot independently certify clearance.

## Remaining work — not yet validated

1. Integrate streaming microphone audio with voice activity detection (VAD),
   adaptive gain/noise suppression, and Japanese/English STT. No forced
   4-second speech cutoff.
2. Evaluate the planned OpenRouter STT model (`openai/gpt-transcribe`) in a
   noisy classroom; measure recognition of Location A/B and yes/no.
3. Map recognized speech to **validated, structured dialogue intents**, not
   arbitrary robot motion or unrestricted LLM commands.
4. Decide with the navigation team on the command/event transport (e.g. ROS 2
   Humble), message schema, acknowledgements, stop semantics and timeouts.
5. Add connection retries and a single-owner WebRTC process on the central PC.
6. Demonstrate static-obstacle detours and moving-pedestrian stop/resume only
   after the navigation team confirms a safe route and stop procedure.

This is an **educational classroom prototype**, not a validated independent
mobility aid for real-world use by visually impaired people.
