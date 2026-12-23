# integration：音声案内

## guide_session（音声対話で行き先を決めて案内する。目的地なしの統合起動で使う）

`ros2 run go2_guide guide D10`（目的地を付けない待機）が自動で起動します。行き先を決める対話（`interaction/LLM`）と
走行中の案内の読み上げ（下の`guide_voice`と同じWAV）を1つのプロセスで行い、Go2のWebRTCはこのプロセスだけが使います。

- マイクはPC（画面 `http://127.0.0.1:8765`、ChromeかEdge）、声はGo2のスピーカー（`--voice local`ならPC）。
  Go2とのWebRTC接続が切れたときは、走行を続けたまま、続きをこの画面（PCのスピーカー）で読み上げます。
  Go2が話している間と案内中は聞きません。案内の中止は画面の「案内を中止する」、端末の`停止`、リモコンで行います。
- 呼びかけ：openWakeWordで「Hey Jarvis」「Alexa」を聞き分けます（英語の呼びかけのみ）。`interaction/LLM/.env`の
  `WAKE_MODEL`（例 `hey_jarvis`。`off`で音声認識による判定）と`WAKE_THRESHOLD`（既定0.5）で変えます。
- 行き先：`guide_places.json`に名前・別名・マット番号を書きます（現在は「トイレ」=J23）。対話は日本語のみです。
- 音声認識は`elevenlabs/scribe-v2`（日本語を指定）。`interaction/LLM/.env`の`OPENROUTER_STT_MODEL`で変えられます
  （例 `openai/whisper-large-v3`。無音から「ありがとうございました」などを作り出しやすい）。
- 画面は同時に1つだけ使えます（新しく開いた画面が有効）。対話の記録は`go2_mat_navigation/logs/guide_session_*.log`。

```bash
python -m integration.guide_session check               # キー・案内音声・行き先の設定を確認
python -m integration.guide_session run --sink local    # ナビゲーションなしで対話だけ確認（声はブラウザー）
```

## guide_voice（統合起動で使う日本語の案内。推奨）

`go2_perception`の`guide_hud`が`/navigation/announcement`へ出す案内（進行方向・人の前での一時停止・減速・迂回・到着・中止）を、
事前に作った日本語のWAVでGo2のスピーカーから読み上げます。文言は`go2_perception/announcer.py`の`PHRASES`です。
`ros2 run go2_guide guide`（`mat_navigate.py --voice go2`）が自動で起動し、Go2のWebRTCはこの1プロセスだけが使います。

```bash
ros2 run go2_guide guide_voice prepare          # 一度だけ（OpenRouterのキーとffmpegが必要）。文言を変えたら再実行
ros2 run go2_guide guide_voice check            # WAVが揃っているか確認
ros2 run go2_guide guide_voice run --sink local # PCのスピーカーで単体確認
```

Go2とのWebRTC接続を開けない・切れたときは、走行を止めずにPCのスピーカーで読み上げ、それも使えなければ文字だけにします。
状態は`/navigation/voice_status`（JSON）に出します。下の`obstacle_voice`・`mat_result_voice`とは同時に使いません。

Go2への送り方（`--sink go2`、既定）：PCのWAVをWebRTCの音声トラックで流し、Go2のスピーカーで鳴らします
（`integration/go2_stream.py`）。Go2へのアップロードが不要なので、接続から約1.5秒で準備ができます。
以前のAudioHubへのアップロード方式は12文で約3分40秒かかり、走行前の準備待ち（120秒）に間に合わなかったため、
予備（`--sink go2-upload`）として残しています。2026-12-09の実機で、Go2のマイクで拾った音量が
両方式で同程度（最大3105と3786、無音時は約430）になることを確認しました。

## obstacle_voice（障害物の3イベントだけを読み上げる単体版）

navigationの`obstacle_arbiter`が`/navigation/guide_event`に出す案内イベントを、
interaction（`interaction/go2_voice`）の文言・TTS・Go2スピーカーで読み上げます。移動指令は送りません。

| イベント | 読み上げ（`dialogue.py`のMESSAGES） |
|---|---|
| `STATIC_OBSTACLE` | en: There's an obstacle ahead. Please go around it carefully. / ja: 前方に障害物があります。気をつけて迂回してください。 |
| `MOVING_OBSTACLE` | en: Someone is passing. Please stop and wait. / ja: 人が通ります。止まってお待ちください。 |
| `PATH_CLEAR` | en: Let's continue. / ja: 案内を再開します。 |

文言はinteractionのMESSAGESをそのまま使うので、変更はinteraction側で行います（変更後は`prepare`をやり直す）。

## 仕組み

- `prepare`：interactionの`check_tts.synthesize`（OpenRouter TTS）で文言をWAVにし、`integration/audio_cache/`へ保存します。
  案内は遅れると意味がないので、TTSは事前に一度だけ行います（Git管理外）。
- `run`：起動時にWAVをGo2へ一度だけアップロードし（同名の古い音声は消して入れ直す。interactionの`open_robot`とAudioHubを使用）、
  イベントを受けたら再生だけを行います。3秒以上前のイベントは読まず、停止/再開が連続した場合は最新だけを読みます。
  終了時（Ctrl+C）にアップロードした音声をGo2から削除します。
- `--sink local`はPCのスピーカーで再生します（`aplay`、使えなければ`ffplay`）。Go2なしの確認用です。

## 準備（中央PC、一度だけ）

ROSの`rclpy`とinteractionの依存を同じPythonで使うため、navigationのvenv（`--system-site-packages`）へ入れます。

```bash
source navigation/.venv/bin/activate
uv pip install -r interaction/go2_voice/requirements.txt
cp interaction/go2_voice/.env.example interaction/go2_voice/.env   # 未作成なら。キーを記入する
bash integration/run_obstacle_voice.sh prepare            # en/jaの6ファイルを作成
```

## 実行

```bash
bash integration/run_obstacle_voice.sh run --lang ja      # Go2のスピーカー
bash integration/run_obstacle_voice.sh run --sink local   # PCのスピーカー
# 動作確認（別端末）：ros2 topic pub --once /navigation/guide_event std_msgs/msg/String "{data: STATIC_OBSTACLE}"
```

## 注意

- Go2のWebRTCは同時に1接続です。`check_*.py`などinteractionの他のスクリプトやスマホアプリと同時に使いません。
  interactionが常駐の音声プログラムを作る場合は、そのプログラムが`/navigation/guide_event`を購読し、
  このプログラムは使わない構成に切り替えます。
- interactionの`DialogueController`（目的地の確認など）はまだROSにつながっていないため、このプログラムは
  障害物の3イベントだけを直接読み上げます。方向案内（直進・左折）は対象外です。

## テスト（ROS・実機不要）

```bash
python -m pytest -q integration/tests
```
