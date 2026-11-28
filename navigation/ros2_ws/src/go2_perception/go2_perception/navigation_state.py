"""Nav2の観測状態と実測速度の分類。移動指令は発行しない。"""

from math import cos, hypot, sin

import numpy as np

STATUS = {0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING",
          4: "ARRIVED", 5: "CANCELED", 6: "FAILED"}
ACTIVE = {1, 2, 3}


class NavigationState:
    def __init__(self):
        self.goal_id = None
        self.goal_stamp = (-1, -1)
        self.status = 0
        self.updated = float("-inf")
        self.feedback = None

    def update(self, entries, now):
        """entriesは(uuid, (sec,nanosec), status)。古いgoalによる巻き戻りを防ぐ。"""
        if not entries:
            return False
        goal_id, stamp, status = max(entries, key=lambda entry: entry[1])
        if stamp < self.goal_stamp:
            return False
        changed_goal = goal_id != self.goal_id
        if changed_goal:
            self.feedback = None
        self.goal_id, self.goal_stamp = goal_id, stamp
        self.status, self.updated = status, now
        return changed_goal

    def on_feedback(self, goal_id, feedback, now):
        if goal_id == self.goal_id and self.status in ACTIVE:
            self.feedback = feedback
            self.updated = now

    def state(self, now, timeout):
        if self.goal_id is None:
            return "IDLE"
        if self.status in ACTIVE and now - self.updated > timeout:
            return "NAVIGATION_STALE"
        return STATUS.get(self.status, "UNKNOWN")


def classify_motion(vx, vy, wz, linear_threshold=0.03, angular_threshold=0.1):
    """base_link基準の実測速度[m/s, rad/s]。並進しながらの回転も分類する。"""
    if not all(np.isfinite(v) for v in (vx, vy, wz)):
        return "UNKNOWN"
    if hypot(vx, vy) < linear_threshold:
        if abs(wz) < angular_threshold:
            return "STOPPED"
        return "ROTATING_LEFT" if wz > 0 else "ROTATING_RIGHT"
    if vx < -linear_threshold:
        return "REVERSING"
    if abs(vy) > abs(vx):
        return "MOVING_LEFT" if vy > 0 else "MOVING_RIGHT"
    if abs(wz) >= angular_threshold:
        return "TURNING_LEFT" if wz > 0 else "TURNING_RIGHT"
    return "MOVING_FORWARD"


def route_change(previous, current):
    """新経路から旧経路への最大横ずれ[m]。点数を制限して定期的な再計画を比較。"""
    old = np.asarray(previous, dtype=float).reshape(-1, 2)[::max(1, len(previous) // 300)]
    new = np.asarray(current, dtype=float).reshape(-1, 2)[::max(1, len(current) // 300)]
    if len(old) == 0 or len(new) == 0:
        return 0.0
    return float(np.linalg.norm(new[:, None] - old[None, :], axis=2).min(axis=1).max())


def first_blocked(path, data, width, height, resolution, origin, yaw):
    """経路上で最初にcostmapの致命的占有(99/100)に入る点の番号。なければNone。未知セルは根拠にしない。"""
    path = np.asarray(path, dtype=float).reshape(-1, 2)
    if not len(path):
        return None
    delta = path - np.asarray(origin)
    local = delta @ np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])
    cells = np.floor(local / resolution).astype(int)
    valid = ((cells[:, 0] >= 0) & (cells[:, 0] < width)
             & (cells[:, 1] >= 0) & (cells[:, 1] < height))
    lethal = np.zeros(len(path), dtype=bool)
    lethal[valid] = np.asarray(data)[cells[valid, 1] * width + cells[valid, 0]] >= 99
    hits = np.flatnonzero(lethal)
    return int(hits[0]) if len(hits) else None


def route_blocked(path, data, width, height, resolution, origin, yaw):
    """旧経路上にcostmapの致命的占有(99/100)があるか。未知セルは根拠にしない。"""
    return first_blocked(path, data, width, height, resolution, origin, yaw) is not None
