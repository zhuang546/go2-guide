"""go2-guideリポジトリのソース（マット走行・音声）の場所と、実行に使うPythonを決める。"""

import os
from pathlib import Path
import sys

MAT_ENTRY = Path("navigation/ros2_ws/src/go2_mat_navigation/mat_navigate.py")


def find_repo():
    """環境変数GO2_GUIDE_REPO、このファイル、インストール先の順に、リポジトリのルートを探す。

    通常はnavigation/ros2_wsでビルドするので、install/go2_guideの上位にリポジトリがある。
    """
    candidates = []
    if os.environ.get("GO2_GUIDE_REPO"):
        candidates.append(Path(os.environ["GO2_GUIDE_REPO"]).expanduser())
    here = Path(__file__).resolve()
    candidates += list(here.parents)
    try:
        from ament_index_python.packages import get_package_prefix
        prefix = Path(get_package_prefix("go2_guide")).resolve()
        candidates += [prefix, *prefix.parents]
    except Exception:  # パッケージ未インストール（単体テスト等）
        pass
    for folder in candidates:
        if (folder / MAT_ENTRY).is_file() and (folder / "integration").is_dir():
            return folder
    raise RuntimeError("go2-guideリポジトリが見つかりません。navigation/ros2_wsでビルドするか、"
                       "環境変数GO2_GUIDE_REPOにリポジトリのパスを設定してください")


def mat_dir(repo):
    return repo / MAT_ENTRY.parent


def python_for(repo):
    """音声（unitree_webrtc_connect）とYOLOの依存を入れたvenvのPython。なければ今のPython。

    環境変数GO2_VENVがあればそれを優先する（Docker：/opt/go2venv。ホストのnavigation/.venvを使わないため）。
    """
    base = os.environ.get("GO2_VENV")
    venv = (Path(base) if base else repo / "navigation" / ".venv") / "bin" / "python"
    return str(venv) if venv.is_file() else sys.executable


def import_paths(repo):
    """マット走行のモジュール（map_model等）とintegrationをimportできるようにする。"""
    for path in (str(mat_dir(repo)), str(repo)):
        if path not in sys.path:
            sys.path.insert(0, path)
