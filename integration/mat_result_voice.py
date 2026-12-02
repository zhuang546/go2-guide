"""マットナビの到着結果を日本語でGo2のスピーカーから案内する。"""

import argparse
import asyncio
from pathlib import Path
import shutil
import sys
import tempfile


CACHE = Path(__file__).resolve().parent / 'audio_cache'
PHRASES = {
    'arrived': '目的地に到着しました。',
    'interrupted': '目的地に到着できなかったため、案内を中止します。',
}


def clip(result):
    return CACHE / f'go2guide_mat_{result}_ja.wav'


def prepare():
    from interaction.go2_voice.check_tts import synthesize
    from interaction.go2_voice.config import load_settings

    settings = load_settings(require_tts=True)
    CACHE.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as folder:
        for result, text in PHRASES.items():
            wav = synthesize(settings, 'ja', text)
            try:
                wav.replace(Path(folder) / clip(result).name)
            finally:
                wav.with_suffix('.mp3').unlink(missing_ok=True)
        for result in PHRASES:
            (Path(folder) / clip(result).name).replace(clip(result))
    print(f'案内音声を保存しました: {CACHE}', flush=True)


async def speak(result):
    path = clip(result)
    if not path.is_file():
        raise FileNotFoundError(f'{path.name} がありません。先に音声をprepareしてください')
    from interaction.go2_voice.audiohub import play_wav
    from interaction.go2_voice.config import load_settings
    from interaction.go2_voice.connection import open_robot

    # Go2に残った別の録音とファイル名が衝突しないようにする。
    with tempfile.TemporaryDirectory(prefix='go2-mat-voice-') as folder:
        unique = Path(folder) / (Path(folder).name + '.wav')
        shutil.copyfile(path, unique)
        async with open_robot(load_settings()) as robot:
            await play_wav(robot, unique)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('prepare', *PHRASES))
    args = parser.parse_args()
    try:
        if args.command == 'prepare':
            prepare()
        else:
            print(PHRASES[args.command], flush=True)
            asyncio.run(asyncio.wait_for(speak(args.command), timeout=20))
    except (Exception, KeyboardInterrupt) as exc:
        print(f'Go2音声案内を実行できませんでした: {exc or type(exc).__name__}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
