# GitHub transfer — commands for the developer (do not let ChatGPT push)

Repository: https://github.com/zhuang546/go2-guide

This ZIP expands to **only** `interaction/go2_voice/`. It intentionally
contains no `.env`, robot recording, model weights, or API credentials.
Do not overwrite other teams' `navigation/`, `integration/` or root files.

## 1. Work on the existing feature branch

```bash
cd ~/go2-guide
git status --short
git branch --show-current
# If needed, switch to your existing branch:
git switch feat/voice-webrtc-audio
```

Do not recreate the branch if it already exists. If you have uncommitted
local changes, make a backup of `interaction/go2_voice` before overwriting
files with this ZIP (the archive updates existing files as well as adding
new ones). Prefer inspect/diff and manually reconcile modifications.

## 2. Extract safely

```bash
unzip -l ~/Téléchargements/go2-guide-voice-complete.zip
mkdir -p ~/go2-voice-backup
cp -a interaction/go2_voice ~/go2-voice-backup/  # if it already exists
unzip -o ~/Téléchargements/go2-guide-voice-complete.zip -d .
```

If your download path is `~/Downloads`, adjust it. If the `cp` source does
not exist because this is a fresh clone, skip that command.

## 3. Run tests; review everything before commit

```bash
python3 -m unittest discover -s interaction/go2_voice/tests -v
python3 -m compileall -q interaction/go2_voice
git add interaction/go2_voice
git diff --cached --check
git diff --cached --stat
git diff --cached --name-only
git status --short
```

Expected staged paths all begin with `interaction/go2_voice/`. The nested
`.gitignore` excludes `.env`, `*.wav`, `*.mp3`, caches and virtualenvs.
**Inspect every staged file** to ensure no secrets or unrelated changes.
Do not use `git add .` and do not commit the private `.env`.

## 4. Commit, push and propose PR

```bash
git commit -m "feat: integrate voice STT VAD and bilingual dialogue demos"
git push -u origin feat/voice-webrtc-audio
```

Then open https://github.com/zhuang546/go2-guide/compare/main...feat/voice-webrtc-audio
and create a PR targeting `main`. Do not merge before peer review.

Suggested PR title: `feat: Add Go2 VAD/STT voice dialogue test pipeline`

Suggested PR description:

- Adds OpenRouter speech-to-text, Silero VAD and offline VAD→STT tests.
- Adds voice-to-dialogue-to-PC-TTS demo for EN/JA recorded commands.
- Fixes Japanese destination phrases seen in ASR output and preserves the
  A/B confirmation before navigation request.
- Preserves earlier Go2 WebRTC/microphone/speaker/TTS tests.
- Offline tests: 16 passed; hardware tests to be repeated on central PC.
- Limitations: live robot voice loop and navigation/ROS integration pending;
  voice commands are not emergency stops.

## 5. Central PC setup

After PR review/merge (or by explicitly checking out this branch), install
requirements and create **local** `interaction/go2_voice/.env` from `.env.example`.
Never transfer private secrets through GitHub. Follow this module's `README.md`.
