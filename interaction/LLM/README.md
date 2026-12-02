# Go2 语音交互演示

从仓库根目录运行。已有的 `interaction/LLM/.env` 提供 `OPENROUTER_API_KEY` 和 `OPENROUTER_MODEL`，使用当前项目的 Python 3 即可。

```bash
python3 -m interaction.LLM.demo
```

1. 用 Chrome 或 Edge 打开 `http://127.0.0.1:8765`，点击「開始」。Go2 会先播报可去的地点。
2. 听完提示后点击录音，说「どこに行けるの？」再点一次结束录音。Go2 可以查询并介绍可选地点。
3. 接着说「じゃあ、二つ目でお願いします」。等 Go2 复述后，再说「ええ、そこまでお願いします」。页面会显示提交给模拟导航的目的地和坐标。
4. 确认后会用当前语言连续播报六条模拟引导。听完到达提示，就可以再试一次。

可以试试在确认 A 时说「AじゃなくてBにしてください」。页面会重新询问是否去 B。说「いいえ」可取消当前候选。完成一次后可以重新开始。终端按 Ctrl+C 结束演示。

演示使用电脑麦克风和扬声器。浏览器支持时，录音会启用回声消除和降噪，并裁掉首尾多余静音，再交给 OpenRouter 转写。默认转写模型是 `openai/gpt-4o-mini-transcribe`，可通过 `.env` 里的 `OPENROUTER_STT_MODEL` 改用其他模型。转写默认自动识别语言，可用 `OPENROUTER_STT_LANGUAGE=ja` 指定日语。页面显示原始转写，送给对话模型前会去掉明显的片头致谢。A/B 坐标是演示数据，提交由模拟导航接收。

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
