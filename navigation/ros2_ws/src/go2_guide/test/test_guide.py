"""統合起動のコマンドが、マット走行・障害物・表示・音声をまとめて指定することを確認する（ROS不要）。"""

import pytest

from go2_guide import guide
from go2_guide.repo import find_repo


def command(*argv):
    args = guide.parser().parse_args(list(argv))
    return guide.build_command(args, find_repo(), "python3")


def test_live_command_enables_everything():
    cmd = command("D10", "F03", "--network-interface", "eth0")
    joined = " ".join(cmd)
    for part in ("--initial-mat D10", "--initial-yaw-deg 0.0", "--goal F03", "--with-perception", "--rviz",
                 "--voice go2", "--live --map-verified", "--network-interface eth0"):
        assert part in joined
    assert cmd[2].endswith("go2_mat_navigation/mat_navigate.py")
    assert "--max-speed" not in cmd  # 速度はCLIで渡さず、motion_guard.pyの既定値を使う


def test_yaw_and_options():
    cmd = command("D10", "F03", "--start-yaw", "90", "--plan-only",
                  "--voice", "none", "--no-rviz", "--camera", "none")
    assert "--live" not in cmd and "--rviz" not in cmd and "--voice" not in cmd
    assert cmd[cmd.index("--initial-yaw-deg") + 1] == "90.0"
    assert cmd[cmd.index("--camera") + 1] == "none"


def test_without_goal_waits_for_a_spoken_destination():
    cmd = command("D10", "--network-interface", "eth0", "--plan-only", "--dialogue-port", "9000")
    assert "--goal" not in cmd and "--live" not in cmd
    assert cmd[cmd.index("--dialogue") + 1:cmd.index("--dialogue") + 3] == ["--dialogue-port", "9000"]
    assert cmd[cmd.index("--voice") + 1] == "go2"
    # 音声なしの待機では、目的地を端末に入力する（対話のプログラムは起動しない）。
    silent = command("D10", "--voice", "none")
    assert "--goal" not in silent and "--dialogue" not in silent and "--voice" not in silent


@pytest.mark.parametrize("argv", [("Z99", "F03"), ("D10", "D10"), ("Z99",)])
def test_invalid_inputs_are_rejected_before_starting(argv):
    with pytest.raises(ValueError):
        command(*argv)


def test_speed_option_is_removed():
    with pytest.raises(SystemExit):
        guide.parser().parse_args(["D10", "F03", "--speed", "0.3"])


def test_dry_run_prints_without_starting(capsys):
    assert guide.main(["D10", "F03", "--voice", "none", "--network-interface", "eth0", "--dry-run"]) == 0
    assert "mat_navigate.py" in capsys.readouterr().out


def test_python_for_prefers_go2_venv(tmp_path, monkeypatch):
    # Dockerでは/opt/go2venvを使い、ホストで作ったnavigation/.venv（別のPython版）を使わない。
    from go2_guide.repo import python_for
    venv = tmp_path / "venv" / "bin"
    venv.mkdir(parents=True)
    (venv / "python").write_text("")
    (tmp_path / "navigation" / ".venv" / "bin").mkdir(parents=True)
    (tmp_path / "navigation" / ".venv" / "bin" / "python").write_text("")
    monkeypatch.setenv("GO2_VENV", str(tmp_path / "venv"))
    assert python_for(tmp_path) == str(venv / "python")
    monkeypatch.delenv("GO2_VENV")
    assert python_for(tmp_path) == str(tmp_path / "navigation" / ".venv" / "bin" / "python")
