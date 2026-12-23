"""Wake-word gate for hands-free dialogue.

Feed `WakeListener` a 16 kHz mono 16-bit microphone stream. It cuts the stream into utterances
and says what each one is for: a wake-word candidate while the robot is asleep, or the user's
turn once it is awake. The caller transcribes the audio; `WakeWord` judges the transcript.
"""

from __future__ import annotations

import io
import math
import re
import sys
import unicodedata
import wave
from array import array
from collections import deque
from dataclasses import dataclass


SAMPLE_RATE = 16000
FRAME_BYTES = 640  # 20 ms
FRAMES_PER_SECOND = SAMPLE_RATE * 2 // FRAME_BYTES
ONSET_FRAMES = 3  # consecutive loud frames that start an utterance
WAKE_MAX_SECONDS = 5
TURN_MAX_SECONDS = 12
# Speech recognition writes everyday words reliably and a short invented name such as "Go2"
# unreliably, so the call shown to users is an everyday word. Measured on 2026-12-16 with seven
# synthetic voices: 「ロボット」 was written correctly 14 times out of 14 and 「ハロー、ロボット」 woke
# 14 times out of 14, while 「ゴーツー」 alone woke once (written as "Go to", 「豪図」, 「五島」, 「ごつ」...).
DEFAULT_PROMPT = "ロボット"
ROBOT_NAMES = ("Go2", "Go two", "ゴーツー", "ごうつう", "ゴー2", "ゴートゥー", "勾兔", "狗兔")
# Too ordinary to wake at the start of a sentence: 「ロボットが動きました」 is talk about the robot.
# They wake after a greeting, or when the utterance is nothing but the call: 「ロボット」「ロボットさん」.
# "Robotto" and "roboto" are how recognition wrote a real 「ロボット」 when it took the speech for another language.
CALLED_ALONE = ("ロボット", "robot", "robotto", "roboto", "机器人", "機器人")
# "Go to" is how English recognition often writes "Go2". It wakes only after a greeting.
GREETED_WORDS = CALLED_ALONE + ("go to", "go too", "go tu")
CALL_ENDINGS = ("さん", "くん", "ちゃん", "君")
# Words people put in front of a name when they call someone.
GREETINGS = (
    "ハロー", "ねえ", "ねぇ", "ねー", "ねい", "ね", "おい", "おーい", "おおい", "へい", "すみません",
    "こんにちは", "こんばんは", "おはよう",
    "hey", "hi", "hello", "ok", "okay", "excuse me",
    "你好", "您好", "嗨", "嘿", "喂", "哈喽",
)
KATAKANA_TO_HIRAGANA = {code: code - 0x60 for code in range(0x30A1, 0x30F7)}


def _normalize(text):
    text = unicodedata.normalize("NFKC", text).casefold().translate(KATAKANA_TO_HIRAGANA)
    return " ".join(re.sub(r"[\W_]", " ", text).split())


def _pattern(phrase):
    # Transcripts space and punctuate a name freely: "Go2", "Go 2", "GO-2".
    letters = _normalize(phrase).replace(" ", "")
    if not letters:
        raise ValueError("A wake word needs at least one letter or digit.")
    spaced = r"\s*".join(re.escape(letter) for letter in letters)
    return spaced + (r"(?![a-z0-9])" if letters[-1].isascii() else "")


class WakeWord:
    """Recognize an utterance that calls the robot, such as 「ロボット」 or 「ハロー、ロボット」."""

    def __init__(self, words=None, *, prompt=None):
        """Use the built-in calls, or `words`, each of which wakes alone or after a greeting."""
        greeted = alone = ()
        if words is None:
            words, greeted, alone, prompt = ROBOT_NAMES, GREETED_WORDS, CALLED_ALONE, prompt or DEFAULT_PROMPT
        if not words:
            raise ValueError("Provide at least one wake word.")
        self.prompt = prompt or words[0]

        def any_of(phrases):
            return "|".join(_pattern(phrase) for phrase in phrases)

        greeting = rf"(?:(?:{any_of(GREETINGS)})\s*)"
        call = rf"{greeting}*(?:{any_of(words)})"
        if greeted:
            call += rf"|{greeting}+(?:{any_of(greeted)})"
        if alone:
            call += rf"|(?:{any_of(alone)})\s*(?:{any_of(CALL_ENDINGS)})?\s*$"
        self._call = re.compile(call)

    @classmethod
    def from_setting(cls, value):
        """Read comma-separated wake words. An empty setting keeps the built-in calls."""
        words = tuple(word.strip() for word in value.split(",") if word.strip())
        return cls(words or None)

    def matches(self, transcript):
        # A name in the middle of a sentence is talk about the robot, not a call to it.
        return bool(self._call.match(_normalize(transcript)))


def _rms(frame):
    samples = array("h", frame)
    if sys.byteorder == "big":
        samples.byteswap()
    return math.sqrt(sum(sample * sample for sample in samples) / len(samples))


def _wav(frames):
    recording = io.BytesIO()
    with wave.open(recording, "wb") as wav:
        wav.setparams((1, 2, SAMPLE_RATE, 0, "NONE", "not compressed"))
        wav.writeframes(b"".join(frames))
    return recording.getvalue()


class UtteranceSegmenter:
    """Cut a PCM stream into utterances with an energy threshold that follows the room noise."""

    def __init__(self, *, end_silence=0.8, min_speech=0.2, pre_roll=0.3, min_rms=200.0, noise_ratio=3.0):
        self._end_frames = round(end_silence * FRAMES_PER_SECOND)
        self._min_frames = round(min_speech * FRAMES_PER_SECOND)
        self._tail_frames = round(0.2 * FRAMES_PER_SECOND)
        self._min_rms = min_rms
        self._noise_ratio = noise_ratio
        self._floor = min_rms / noise_ratio
        self._lead = deque(maxlen=round(pre_roll * FRAMES_PER_SECOND) + ONSET_FRAMES)
        self._pending = bytearray()
        self._clear()

    def _clear(self):
        self._lead.clear()
        self._speech = None
        self._onset = self._voiced = self._quiet = 0

    def reset(self):
        """Forget unfinished audio. The noise estimate carries over."""
        self._pending.clear()
        self._clear()

    @property
    def speaking(self):
        return self._speech is not None

    def after_pause(self, pcm, pause=0.12):
        """The part of `pcm` from its first pause on, or nothing when it never falls quiet."""
        threshold = max(self._min_rms, self._floor * self._noise_ratio)
        quiet, needed = 0, round(pause * FRAMES_PER_SECOND)
        for end in range(FRAME_BYTES, len(pcm) + 1, FRAME_BYTES):
            quiet = quiet + 1 if _rms(pcm[end - FRAME_BYTES:end]) < threshold else 0
            if quiet >= needed:
                return pcm[end - quiet * FRAME_BYTES:]
        return b""

    def feed(self, pcm, *, max_seconds=TURN_MAX_SECONDS):
        """Add audio. Return one finished utterance as WAV and drop the audio after it."""
        self._pending += pcm
        offset = 0
        try:
            while len(self._pending) - offset >= FRAME_BYTES:
                frame = bytes(self._pending[offset:offset + FRAME_BYTES])
                offset += FRAME_BYTES
                utterance = self._add(frame, max_seconds * FRAMES_PER_SECOND)
                if utterance is not None:
                    offset = len(self._pending)
                    return utterance
            return None
        finally:
            del self._pending[:offset]

    def _add(self, frame, max_frames):
        level = _rms(frame)
        voiced = level >= max(self._min_rms, self._floor * self._noise_ratio)
        # Follow a quieter room at once and a louder one slowly, so speech barely lifts the floor
        # while a steady noise stops counting as speech after about fifteen seconds.
        self._floor += (level - self._floor) * (0.05 if level < self._floor else 0.0005)
        if self._speech is None:
            self._lead.append(frame)
            self._onset = self._onset + 1 if voiced else 0
            if self._onset >= ONSET_FRAMES:
                self._speech, self._voiced = list(self._lead), self._onset
                self._lead.clear()
            return None
        self._speech.append(frame)
        if voiced:
            self._voiced += 1
            self._quiet = 0
        else:
            self._quiet += 1
        if self._quiet < self._end_frames and len(self._speech) < max_frames:
            return None
        frames, voiced_frames, quiet = self._speech, self._voiced, self._quiet
        self._clear()
        if voiced_frames < self._min_frames:
            return None  # a click or a cough
        return _wav(frames[:len(frames) - max(0, quiet - self._tail_frames)])


@dataclass(frozen=True)
class Heard:
    # "wake": candidate heard while asleep, to transcribe and judge. "call": the hotword model heard the wake phrase.
    # "turn": speech while awake. "idle": nobody spoke to the robot.
    kind: str
    audio: bytes = b""


class WakeListener:
    """Route microphone audio by what the robot is waiting for."""

    def __init__(self, wake_word=None, *, idle_timeout=30.0, settle=0.3, recover=None, segmenter=None, hotword=None):
        """With `hotword` (see hotword.py), its model spots the call and nothing heard while asleep is transcribed.

        People often answer before the robot has begun to listen, which used to cut the first word:
        「トイレに行きたいです」 arrived as 「に行きたいです」 (2026-12-16). Of the last `recover` seconds before
        listening starts, whatever follows a pause is therefore kept. The robot's own fading voice has no pause before it.
        """
        self.wake_word = wake_word or WakeWord()
        self.hotword = hotword
        self._segmenter = segmenter or UtteranceSegmenter()
        self._idle_bytes = round(idle_timeout * SAMPLE_RATE) * 2
        self._settle_bytes = round(settle * SAMPLE_RATE) * 2
        self._recover_bytes = round((settle if recover is None else recover) * SAMPLE_RATE) * 2
        self._before = bytearray()
        self._mode = None
        self._skip = self._silence = self._unanswered = self._carried = 0

    @property
    def speaking(self):
        return self._segmenter.speaking

    @property
    def prompt(self):
        """The call to show to users."""
        return self.hotword.prompt if self.hotword is not None else self.wake_word.prompt

    def calls(self, text):
        """Whether typed or transcribed `text` calls the robot."""
        return self.wake_word.matches(text) or (self.hotword is not None and self.hotword.says(text))

    def _remember(self, pcm):
        self._before += pcm
        del self._before[:max(0, len(self._before) - self._recover_bytes)]

    def ignored(self):
        """The last turn was not meant for the robot, so it does not restart the idle timeout."""
        self._carried = self._unanswered

    def feed(self, pcm, mode):
        """Add audio heard in `mode`: "wake" while asleep, "turn" while awaiting a reply, None when deaf.

        Return `Heard` when an utterance ends, or when nobody has spoken to the robot for the idle timeout.
        Pass None while the robot speaks or thinks, so that nothing said then counts as a reply.
        """
        if mode != self._mode:
            self._segmenter.reset()
            self._mode = mode
            # Let the tail of the robot's own speech die away before listening.
            self._skip, self._silence = self._settle_bytes, self._carried if mode == "turn" else 0
            self._carried = 0
            if mode == "wake" and self.hotword is not None:
                self.hotword.reset()
        if mode is None:
            self._remember(pcm)
            return None
        skipped = min(self._skip, len(pcm))
        self._skip -= skipped
        if mode == "turn":
            self._remember(pcm[:skipped])
        else:
            self._before.clear()
        pcm = pcm[skipped:]
        early = b""
        if self._before and not self._skip:
            early = self._segmenter.after_pause(bytes(self._before))
            self._before.clear()
        if mode == "wake" and self.hotword is not None:
            if not self.hotword.feed(pcm):
                return None
            self._mode, self._unanswered = None, 0
            return Heard("call")
        audio = self._segmenter.feed(early + pcm, max_seconds=WAKE_MAX_SECONDS if mode == "wake" else TURN_MAX_SECONDS)
        if audio is not None:
            self._mode = None
            self._unanswered = self._silence + len(audio)
            return Heard(mode, audio)
        if mode == "turn" and not self._segmenter.speaking:
            self._silence += len(pcm)
            if self._silence >= self._idle_bytes:
                self._mode = None
                return Heard("idle")
        return None
