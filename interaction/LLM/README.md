# Go2 语音交互演示

## Go2 实机模式

在连接 Go2 的电脑上安装 [Go2 音频依赖](../go2_voice/README.md#setup-on-the-central-ubuntu-pc)，并在 `interaction/go2_voice/.env` 中配置控制器 IP 和设备 AES 密钥。OpenRouter 配置使用 `interaction/LLM/.env`。退出正在连接机器人的 Unitree App 或其他 WebRTC 客户端后，从仓库根目录运行：

```bash
python -m interaction.LLM.demo --go2
```

实机播报默认使用原始音频振幅的 50%。可以用 `--go2-volume` 调整，例如 `python -m interaction.LLM.demo --go2 --go2-volume 30`。取值为 0–100，0 静音，100 使用原始振幅。

打开 `http://127.0.0.1:8765`，点击「開始」。听到 Go2 的开场白后点击「録音開始」，等页面显示录音中，再对着 Go2 说「Bに行きたいです」，然后点击「録音終了」。等 Go2 复述完毕，用相同步骤录下「はい、お願いします」。页面应该显示地点 B，Go2 会播放模拟引导。录音每轮最多 12 秒，发给 OpenRouter 转写。目的地只交给模拟导航，Go2 不会移动。

## PC 模式

从仓库根目录运行。已有的 `interaction/LLM/.env` 提供 `OPENROUTER_API_KEY` 和 `OPENROUTER_MODEL`，使用当前项目的 Python 3 即可。

```bash
python3 -m interaction.LLM.demo
```

1. 用 Chrome 或 Edge 打开 `http://127.0.0.1:8765`，点击「開始」。Go2 会先播报可去的地点。
2. 听完提示后点击录音，说「どこに行けるの？」再点一次结束录音。Go2 可以查询并介绍可选地点。
3. 接着说「じゃあ、二つ目でお願いします」。等 Go2 复述后，再说「ええ、そこまでお願いします」。页面会显示提交给模拟导航的目的地和坐标。
4. 确认后会用当前语言连续播报六条模拟引导。听完到达提示，就可以再试一次。

可以试试在确认 A 时说「AじゃなくてBにしてください」。页面会重新询问是否去 B。说「いいえ」可取消当前候选。完成一次后可以重新开始。终端按 Ctrl+C 结束演示。

PC 模式使用电脑麦克风和扬声器。浏览器支持时，录音会启用回声消除和降噪，并裁掉首尾多余静音。两种模式都使用 OpenRouter 转写，默认模型是 `openai/gpt-4o-mini-transcribe`，可通过 `.env` 里的 `OPENROUTER_STT_MODEL` 改用其他模型。转写默认自动识别语言，可用 `OPENROUTER_STT_LANGUAGE=ja` 指定日语。页面显示原始转写，送给对话模型前会去掉明显的片头致谢。A/B 坐标是演示数据，提交由模拟导航接收。

开场默认使用日语。说中文或英语后，对话、确认和途中提示会切换到相应语言。只说地点编号等无法判断语言时，沿用上一轮。Kokoro 的日语、中文和英语音色分别由 `TTS_VOICE_JA`、`TTS_VOICE_ZH` 和 `TTS_VOICE_EN` 配置。

如果只想调试对话，可以使用终端文本模式：

```bash
python3 -m interaction.LLM.demo --text
```

完整日语系统提示词在 [SYSTEM_PROMPT.md](SYSTEM_PROMPT.md)。可以用下面的命令查看初始系统消息和实际发送的工具定义：

```bash
python3 -m interaction.LLM.demo --show-prompt
```

正式接入时，将团队语音模块给出的最终文本交给 `Dialogue.on_text()`，注入等待播报完成的 TTS 回调和接收确认后坐标的导航回调。接口和状态约定见 [DESIGN.md](DESIGN.md)。
