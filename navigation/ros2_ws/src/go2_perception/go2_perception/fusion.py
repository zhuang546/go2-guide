"""カメラとLiDARの対応付けのための小さな部品。ROS非依存。

- CloudHistory：直近の点群を時刻つきで保持し、画像の時刻に最も近いものを選ぶ（時刻の対応付け）。
- DistanceFilter：人までの距離の直近数フレームの中央値（1フレームだけの外れ値を除く）。
"""

from collections import deque
from statistics import median


class CloudHistory:
    """直近keep_s秒の点群を(時刻[s], 点群)で保持する。時刻はPCの時計に揃っている前提（go2_restamp）。"""

    def __init__(self, keep_s=1.0):
        self.keep_s = keep_s
        self.items = deque()

    def add(self, stamp, cloud):
        self.items.append((stamp, cloud))
        latest = max(item[0] for item in self.items)
        while self.items and latest - self.items[0][0] > self.keep_s:
            self.items.popleft()

    def nearest(self, target, tolerance):
        """targetに最も近い(時刻, 点群)。tolerance秒以内のものがなければNone。"""
        if not self.items:
            return None
        best = min(self.items, key=lambda item: abs(item[0] - target))
        return best if abs(best[0] - target) <= tolerance else None


class DistanceFilter:
    """直近size回の距離の中央値。今回の値がNoneなら、残りの値が過半数あるときだけ中央値を返す。

    瞬間的な外れ値（別の物体の点が1フレームだけ混ざる等）を除く。急に近づく人への反応は1フレーム遅れる。
    """

    def __init__(self, size=3):
        self.values = deque(maxlen=size)

    def update(self, value):
        self.values.append(value)
        present = [v for v in self.values if v is not None]
        if value is None and len(present) * 2 <= len(self.values):
            return None
        return median(present) if present else None
