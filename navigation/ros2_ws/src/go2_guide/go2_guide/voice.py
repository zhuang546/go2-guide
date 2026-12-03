"""日本語の案内音声の準備・確認・単体実行（integration/guide_voice.py）を、どのフォルダーからでも呼ぶ。

  ros2 run go2_guide guide_voice prepare           # 一度だけ。OpenRouter TTSでWAVを作る
  ros2 run go2_guide guide_voice check             # WAVが揃っているか確認
  ros2 run go2_guide guide_voice run --sink local  # PCのスピーカーで単体確認
"""

import os
import sys

from go2_guide.repo import find_repo, python_for


def main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    try:
        repo = find_repo()
    except RuntimeError as exc:
        print("中止: " + str(exc), file=sys.stderr)
        return 2
    if not arguments or arguments[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    python = python_for(repo)
    os.chdir(repo)
    os.execv(python, [python, "-u", "-B", "-m", "integration.guide_voice", *arguments])


if __name__ == "__main__":
    sys.exit(main())
