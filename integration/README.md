# integration：障害物案内の読み上げ（obstacle_voice）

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
- `--sink local`はPCのスピーカー（Ubuntuは`aplay`）で再生します。Go2なしの確認用です。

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
