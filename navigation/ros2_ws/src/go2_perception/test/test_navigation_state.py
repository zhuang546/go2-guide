"""Nav2のgoal交代、通信断、実測速度、迂回推定の根拠を確認する。"""

from math import pi

import numpy as np

from go2_perception.navigation_state import (
    NavigationState, classify_motion, first_blocked, route_blocked, route_change,
)


def test_goal_lifecycle_feedback_and_old_goals():
    state = NavigationState()
    assert state.state(0, 3) == "IDLE"
    assert state.update([("a", (1, 0), 2)], 0)
    state.on_feedback("a", {"distance_remaining_m": 2}, 1)
    assert state.state(3.5, 3) == "EXECUTING"
    assert state.state(5, 3) == "NAVIGATION_STALE"
    assert state.update([("a", (1, 0), 5), ("b", (2, 0), 2)], 5)
    assert state.feedback is None
    state.on_feedback("a", {"distance_remaining_m": 0}, 6)
    assert state.feedback is None
    state.update([("a", (1, 0), 4)], 7)
    assert state.goal_id == "b"
    for code, name in [(3, "CANCELING"), (4, "ARRIVED"), (5, "CANCELED"), (6, "FAILED")]:
        state.update([("b", (2, 0), code)], 8)
        assert state.state(8, 3) == name


def test_observed_motion_is_not_command_or_path_direction():
    assert classify_motion(0, 0, 0) == "STOPPED"
    assert classify_motion(0, 0, 0.2) == "ROTATING_LEFT"
    assert classify_motion(0, 0, -0.2) == "ROTATING_RIGHT"
    assert classify_motion(-0.2, 0, 0.2) == "REVERSING"
    assert classify_motion(0.2, 0, 0.2) == "TURNING_LEFT"
    assert classify_motion(0.2, 0, -0.2) == "TURNING_RIGHT"
    assert classify_motion(0.2, 0, 0) == "MOVING_FORWARD"
    assert classify_motion(0, 0.2, 0) == "MOVING_LEFT"
    assert classify_motion(0, -0.2, 0) == "MOVING_RIGHT"
    assert classify_motion(float("nan"), 0, 0) == "UNKNOWN"


def test_replanning_alone_is_not_obstacle_evidence():
    old = [(0.5, 0.5), (1.5, 0.5), (2.5, 0.5)]
    new = [(0.5, 0.5), (1.5, 1.5), (2.5, 0.5)]
    assert route_change(old, old[1:]) == 0
    assert route_change(old, new) == 1
    cells = np.zeros((3, 3), dtype=int)
    cells[0, 1] = 100
    args = (cells.ravel(), 3, 3, 1.0, (0, 0), 0)
    assert route_blocked(old, *args)
    assert not route_blocked(new, *args)
    cells[0, 1] = -1
    assert not route_blocked(old, *args)
    assert not route_blocked([(-1, -1)], *args)


def test_first_blocked_point_is_nearest_along_path_and_ignores_outside_cells():
    cells = np.zeros((1, 5), dtype=int)
    cells[0, 2] = cells[0, 4] = 100
    args = (cells.ravel(), 5, 1, 1.0, (0, 0), 0)
    path = [(-1.5, 0.5), (0.5, 0.5), (2.5, 0.5), (4.5, 0.5)]
    assert first_blocked(path, *args) == 2
    assert first_blocked(path[:2], *args) is None
    assert first_blocked([], *args) is None


def test_rotated_costmap_origin():
    cells = np.zeros((3, 3), dtype=int)
    cells[0, 1] = 99
    assert route_blocked([(9.5, 11.5)], cells.ravel(), 3, 3, 1, (10, 10), pi / 2)
