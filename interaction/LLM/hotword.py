"""Spot a wake phrase in the microphone stream with openWakeWord, without transcribing it.

The models listen to 16 kHz mono 16-bit audio in 80 ms frames and answer at once, where the
transcription route waits for the utterance to end and for speech recognition to reply.
openWakeWord ships English phrases only: "Hey Jarvis", "Alexa", "Hey Mycroft", "Hey Rhasspy".
"""

from __future__ import annotations

PHRASES = {"hey_jarvis": "Hey Jarvis", "alexa": "Alexa", "hey_mycroft": "Hey Mycroft", "hey_rhasspy": "Hey Rhasspy"}
FRAME_BYTES = 2560  # 80 ms
FLUSH_FRAMES = 38   # 3 s of silence pushes what was heard before out of the models' window


class Hotword:
    """Tell when one of the wake phrases has just been said."""

    def __init__(self, names=("hey_jarvis",), *, threshold=0.5):
        """Load the models, downloading them on first use. Raise ValueError for an unknown name."""
        unknown = [name for name in names if name not in PHRASES]
        if unknown or not names:
            raise ValueError(f"Choose wake models from {', '.join(PHRASES)}.")
        import numpy
        import openwakeword.utils
        from openwakeword.model import Model

        openwakeword.utils.download_models(list(names))
        self._numpy = numpy
        self._model = Model(wakeword_models=list(names), inference_framework="onnx")
        self._threshold = threshold
        self._pending = bytearray()
        self.names = tuple(names)
        self.prompt = "」か「".join(PHRASES[name] for name in names)
        self.heard = ""  # the phrase and score of the last call, for the log

    def says(self, text):
        """Whether typed `text` is one of the phrases."""
        said = "".join(text.casefold().split()).strip("。.!！、,")
        return any(said == "".join(PHRASES[name].casefold().split()) for name in self.names)

    def reset(self):
        """Forget the audio heard so far, so that an old call cannot count again."""
        self._pending.clear()
        silence = self._numpy.zeros(FRAME_BYTES // 2, dtype=self._numpy.int16)
        for _ in range(FLUSH_FRAMES):
            self._model.predict(silence)
        self._model.reset()

    def feed(self, pcm):
        """Add microphone audio. Return True when a wake phrase ends in it."""
        self._pending += pcm
        called = False
        while len(self._pending) >= FRAME_BYTES:
            frame = self._numpy.frombuffer(bytes(self._pending[:FRAME_BYTES]), dtype="<i2")
            del self._pending[:FRAME_BYTES]
            name, score = max(self._model.predict(frame).items(), key=lambda item: item[1])
            if score >= self._threshold and not called:
                called = True
                phrase = next((PHRASES[key] for key in self.names if name.startswith(key)), name)
                self.heard = f"{phrase}（{score:.2f}）"
        return called
