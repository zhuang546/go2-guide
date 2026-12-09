"""統合起動のコマンドが、マット走行・障害物・表示・音声をまとめて指定することを確認する（ROS不要）。"""

import pytest

from go2_guide import guide
from go2_guide.repo import find_repo


def command(*argv):
    args = guide.parser().parse_args(list(argv))
    return guide.build_command(args, find_repo(), "python3")


def test_live_command_enables_everything():
    cmd, speed = command("D10", "F03", "--network-interface", "eth0")
    assert speed == pytest.approx(0.3)
    joined = " ".join(cmd)
    for part in ("--initial-mat D10", "--initial-yaw-deg 0.0", "--goal F03", "--with-perception", "--rviz",
                 "--voice go2", "--live --map-verified", "--max-speed 0.3", "--network-interface eth0"):
        assert part in joined
    assert cmd[2].endswith("go2_mat_navigation/mat_navigate.py")


def test_speed_yaw_and_options():
    cmd, speed = command("D10", "F03", "--speed", "0.25", "--start-yaw", "90", "--plan-only",
                         "--voice", "none", "--no-rviz", "--camera", "none")
    assert speed == pytest.approx(0.25)
    assert "--live" not in cmd and "--rviz" not in cmd and "--voice" not in cmd
    assert cmd[cmd.index("--initial-yaw-deg") + 1] == "90.0"
    assert cmd[cmd.index("--camera") + 1] == "none"


@pytest.mark.parametrize("argv", [("Z99", "F03"), ("D10", "D10"), ("D10", "F03", "--speed", "1.5"),
                                  ("D10", "F03", "--speed", "0.15")])
def test_invalid_inputs_are_rejected_before_starting(argv):
    with pytest.raises(ValueError):
        command(*argv)


def test_dry_run_prints_without_starting(capsys):
    assert guide.main(["D10", "F03", "--voice", "none", "--network-interface", "eth0", "--dry-run"]) == 0
    assert "mat_navigate.py" in capsys.readouterr().out
