"""教材の位置/yaw差分と、指令・実測の分離を確認する。"""

from math import pi

import pytest

from go2_perception.sport_motion import PoseVelocity, request_velocity


def test_body_velocity_and_wraparound():
    state = PoseVelocity()
    assert state.update(0, 0, pi / 2, 0) is None
    assert state.update(0, .02, pi / 2, .1) == pytest.approx((.2, 0, 0))
    state = PoseVelocity()
    state.update(0, 0, pi - .01, 0)
    assert state.update(0, 0, -pi + .01, .1)[2] == pytest.approx(.2)


def test_gap_clock_reset_and_no_sample_are_unknown():
    state = PoseVelocity()
    state.update(0, 0, 0, 1)
    assert state.update(.1, 0, 0, 3) is None
    assert state.update(.2, 0, 0, 2) is None
    assert state.update(float('nan'), 0, 0, 2.1) is None


def test_only_known_move_requests_are_interpreted():
    assert request_velocity(1008, '{"x":0.1,"y":0,"z":-0.2}') == (.1, 0, -.2)
    assert request_velocity(1003, '') == (0, 0, 0)
    assert request_velocity(1004, '') is None
    assert request_velocity(1008, '{}') is None
    assert request_velocity(1008, 'invalid') is None
