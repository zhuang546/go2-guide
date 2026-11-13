"""YOLOの検出結果を「前方に何が現れたか」という通知に変換する純粋なロジック。"""

from math import degrees

import numpy as np

# 正面とみなす方位の半幅（度）。これより外側は左または右とする。
FRONT_HALF_ANGLE_DEG = 15.0


def image_to_bgr(encoding, height, width, step, data):
    """sensor_msgs/Imageのrgb8/bgr8を、Ultralyticsが期待するBGR配列(H, W, 3)にする。

    UltralyticsはNumPy入力をBGRとして扱う。対応外のencodingや
    データ長の不足はNoneを返す。stepは1行のバイト数で、行末に詰め物があっても
    先頭のwidth*3バイトだけを使う。
    """
    if encoding not in ("rgb8", "bgr8") or step < width * 3 or len(data) < height * step:
        return None
    rows = np.frombuffer(data, dtype=np.uint8, count=height * step).reshape(height, step)
    image = rows[:, :width * 3].reshape(height, width, 3)
    if encoding == "rgb8":
        image = image[:, :, ::-1]
    return np.ascontiguousarray(image)


def make_event(label, confidence, distance, bearing):
    """他ノードへJSONで渡す辞書を作る。bearingはrad（正が左）。"""
    angle = degrees(bearing)
    if abs(angle) <= FRONT_HALF_ANGLE_DEG:
        side = "FRONT"
    elif angle > 0.0:
        side = "LEFT"
    else:
        side = "RIGHT"
    return {
        "label": label,
        "confidence": round(float(confidence), 2),
        "distance_m": round(float(distance), 2),
        "bearing_deg": round(angle, 1),
        "side": side,
    }


class AnnouncementGate:
    """同じ種類の物体を短時間に何度も通知しないための、ラベルごとの待ち時間。"""

    def __init__(self, cooldown):
        self.cooldown = cooldown
        self._last = {}

    def allow(self, label, now):
        """通知してよければ時刻を記録してTrueを返す。待ち時間内ならFalse。"""
        last = self._last.get(label)
        if last is not None and now - last < self.cooldown:
            return False
        self._last[label] = now
        return True
