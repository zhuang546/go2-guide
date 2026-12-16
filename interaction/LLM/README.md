# Go2 语音交互演示

## Go2 实机模式

在连接 Go2 的电脑上安装 [Go2 音频依赖](../go2_voice/README.md#setup-on-the-central-ubuntu-pc)，并在 `interaction/go2_voice/.env` 中配置控制器 IP 和设备 AES 密钥。OpenRouter 配置使用 `interaction/LLM/.env`。退出正在连接机器人的 Unitree App 或其他 WebRTC 客户端后，从仓库根目录运行：

```bash
python -m interaction.LLM.demo --go2
```

实机播报默认使用原始音频振幅的 50%。可以用 `--go2-volume` 调整，例如 `python -m interaction.LLM.demo --go2 --go2-volume 30`。取值为 0–100，0 静音，100 使用原始振幅。

实机模式不使用唤醒词。打开 `http://127.0.0.1:8765`，点击「開始」。听到 Go2 的开场白后点击「録音開始」，等页面显示录音中，再对着 Go2 说「Bに行きたいです」，然后点击「録音終了」。等 Go2 复述完毕，用相同步骤录下「はい、お願いします」。页面应该显示地点 B，Go2 会播放模拟引导。录音每轮最多 12 秒，发给 OpenRouter 转写。目的地只交给模拟导航，Go2 不会移动。

## PC 模式

从仓库根目录运行。已有的 `interaction/LLM/.env` 提供 `OPENROUTER_API_KEY` 和 `OPENROUTER_MODEL`，使用当前项目的 Python 3 即可。对话模型默认是 `deepseek/deepseek-v4.1-flash`。用户是否同意由模型判断，换模型前请先看 [DESIGN.md](DESIGN.md) 第 3 节的实测对比。

```bash
python3 -m interaction.LLM.demo
```

1. 用 Chrome 或 Edge 打开 `http://127.0.0.1:8765`，点击「マイクを有効にする」并允许使用麦克风。页面显示待机后，Go2 开始等待唤醒词。
2. 说「ロボット」或「ハロー、ロボット」。Go2 被唤醒后先播报可去的地点。之后不用再按任何按钮，说完一句停顿约 1 秒，这一轮就会自动结束。
3. 说「どこに行けるの？」，Go2 可以查询并介绍可选地点。接着说「じゃあ、二つ目でお願いします」。等 Go2 复述后，再说「ええ、そこまでお願いします」。页面会显示提交给模拟导航的目的地和坐标。
4. 确认后会用当前语言连续播报六条模拟引导。听完到达提示，Go2 回到待机，再说一次唤醒词就可以重新开始。

可以试试在确认 A 时说「AじゃなくてBにしてください」。页面会重新询问是否去 B。说「いいえ」可取消当前候选。任何时候点「最初からやり直す」都会中断当前的播报和处理，清空对话并回到待机。终端按 Ctrl+C 结束演示。

### 唤醒词

默认接受「问候语 + ロボット / robot / 机器人」，例如「ハロー、ロボット」「ねえ、ロボット」「Hello, robot」「你好，机器人」，也接受整句只有「ロボット」的呼叫。以 Go2 开头的呼叫也算，例如「ねえ、Go2」「すみません、Go2」。呼叫要放在一句话的开头，句子中间提到机器人不会唤醒。

唤醒判定和对话一样使用 OpenRouter 转写，再对文字做匹配。用 TTS 合成的语音实测，单独一句很短的「ゴーツー」常被写成「ごうず」「Go to」等，由普通词组成的「ハロー、ロボット」稳定。但真人实测（2026-12-16）中，默认的 `gpt-4o-mini-transcribe` 不遵守语言设置，把「ロボット」写成了「Robotto」「Hej, roboto.」「阿婆家」。待机时页面会显示听到但没有匹配的内容，可以据此调整。

统一入口（`integration/guide_session.py`）因此不用转写判定唤醒，而是用 `hotword.py`（openWakeWord，本地运行，只有英语唤醒词「Hey Jarvis」「Alexa」等），唤醒后的对话转写改用 `openai/whisper-large-v3` 并指定日语。`WakeListener(hotword=...)` 接入后，待机时听到的声音不再发送给 OpenRouter。本演示（`python3 -m interaction.LLM.demo`）仍使用转写判定。

- 在 `.env` 里用 `WAKE_WORDS=ハチ,Hachi` 换成自己的唤醒词，多个写法用半角逗号分隔。设置后只接受这些词，前面可以带问候语，页面提示显示第一个。
- 唤醒后，Go2 只回应对它说的话。旁人之间的聊天、自言自语和杂音会被忽略，页面上这类内容显示为灰色的「周りの声」。是否在对 Go2 说话由对话模型判断。
- 说完一句后静音约 0.8 秒就算说完并开始识别。想让它多等一会儿，可以调大 `wake.py` 里 `UtteranceSegmenter` 的 `end_silence`，每轮回复会相应变慢。
- 从说完到页面显示自己的话大约 2 秒：等待静音 0.8 秒，云端转写约 0.7 到 0.8 秒，其余是音频分块上传和页面轮询。等待期间页面会先显示「聞き取った声を認識しています。」。
- 唤醒后大约 30 秒没有人对 Go2 说话，Go2 会说「ご用のときは、また呼んでください。」并回到待机。被忽略的声音不会重新计时。
- Go2 播报和处理期间不收音，播报结束后说的话才算回复。
- 待机期间麦克风检测到的每段人声都会发给 OpenRouter 转写，旁人的说话声也包括在内。请在可以接受这一点的环境里演示。
- 想用原来的按钮流程，加上 `--push-to-talk`：点击「開始」，每轮点击「録音開始」和「録音終了」。Go2 实机模式（`--go2`）目前仍是按钮流程，唤醒词尚未接到 Go2 的麦克风上。

PC 模式使用电脑麦克风和扬声器，浏览器会启用回声消除和降噪。两种模式都使用 OpenRouter 转写，默认模型是 `openai/gpt-4o-mini-transcribe`，可通过 `.env` 里的 `OPENROUTER_STT_MODEL` 改用其他模型。转写默认自动识别语言，可用 `OPENROUTER_STT_LANGUAGE=ja` 指定日语。页面显示原始转写，送给对话模型前会去掉明显的片头致谢。A/B 坐标是演示数据，提交由模拟导航接收。

开场默认使用日语。说中文或英语后，对话、确认和途中提示会切换到相应语言。只说地点编号等无法判断语言时，沿用上一轮。日语和英语用 Kokoro 合成，音色由 `TTS_VOICE_JA` 和 `TTS_VOICE_EN` 配置。中文用豆包的 `bytedance-seed/seed-tts-3-0`，默认音色是「灿灿」，可以用 `OPENROUTER_TTS_MODEL_ZH` 和 `TTS_VOICE_ZH` 换成其他模型和音色。Kokoro 的中文语速偏慢，还会漏读「地点A」里的字母，不建议换回去。

如果只想调试对话，可以使用终端文本模式：

```bash
python3 -m interaction.LLM.demo --text
```

完整日语系统提示词在 [SYSTEM_PROMPT.md](SYSTEM_PROMPT.md)。可以用下面的命令查看初始系统消息和实际发送的工具定义：

```bash
python3 -m interaction.LLM.demo --show-prompt
```

正式接入时，将团队语音模块给出的最终文本交给 `Dialogue.on_text()`，注入等待播报完成的 TTS 回调和接收确认后坐标的导航回调。需要唤醒词时，把 16 kHz 单声道的麦克风音频交给 `wake.py` 的 `WakeListener.feed()`。接口和状态约定见 [DESIGN.md](DESIGN.md)。
