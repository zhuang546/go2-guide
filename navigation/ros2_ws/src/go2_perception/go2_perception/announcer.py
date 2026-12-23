"""案内の文言（日本語）と、いつ何を表示・読み上げるかを決める。ROS非依存。

入力は次の4つで、guide_hudノードがROSのTopicから渡す。
- 目的地プログラムの状態（/go2_nav/status のJSON。planning / navigating / arrived / failed など）
- turn_guideの進行方向（STRAIGHT / LEFT / RIGHT / ARRIVING / NO_PATH など）
- obstacle_arbiterの案内イベント（MOVING_OBSTACLE / PATH_CLEAR / STATIC_OBSTACLE / SLOW_DOWN）
- obstacle_arbiterの状態（obstacle_guard のJSON。hold / slow）

出力は読み上げ（Announcement）と画面表示（view()）。読み上げの音声ファイルはPHRASESのキーごとに
integration/guide_voice.pyが事前に作るので、文言を変えたら`prepare`をやり直す。
"""

from dataclasses import dataclass

# 読み上げと画面表示に使う文言。キーは音声ファイル名にも使う。
PHRASES = {
    "start": "目的地への案内を開始します。",
    "straight": "直進します。",
    "left": "左に曲がります。",
    "right": "右に曲がります。",
    "arriving": "まもなく目的地に到着します。",
    "person_stop": "前方に人がいるため、一時停止します。",
    "resume": "前方が空きました。案内を再開します。",
    "static": "前方に障害物があります。迂回します。",
    "slow": "障害物が近いため、ゆっくり進みます。",
    "arrived": "目的地に到着しました。",
    "stopped": "目的地に到着できなかったため、案内を中止します。",
    "start_failed": "案内を開始できませんでした。",
}

# 優先度。高いものは読み上げ待ちの低いものより先に読み、古くなっても捨てにくい。
PRIORITY = {"person_stop": 2, "resume": 2, "arrived": 2, "stopped": 2, "start_failed": 2,
            "static": 1, "slow": 1, "start": 1}
DIRECTION_KEYS = {"STRAIGHT": "straight", "LEFT": "left", "RIGHT": "right", "ARRIVING": "arriving"}
EVENT_KEYS = {"MOVING_OBSTACLE": "person_stop", "PATH_CLEAR": "resume",
              "STATIC_OBSTACLE": "static", "SLOW_DOWN": "slow"}
# 方向の案内の間隔。机の間を曲がりながら進むと方向が次々に変わるので、続けて読み上げない[s]。
DIRECTION_GAP = 4.0
STRAIGHT_SETTLE = 2.0         # 「直進します」は、この秒数まっすぐが続いてから
FINAL_KEYS = ("arrived", "stopped", "start_failed")
FAILED_STATES = ("failed", "canceled", "cancel_unconfirmed")
REJECTED_STATES = ("rejected", "rejected_by_server")

# 画面の見出し（短い表示）。
TITLES = {"idle": "待機中", "planning": "経路を計算中", "straight": "直進", "left": "左折",
          "right": "右折", "arriving": "まもなく到着", "hold": "一時停止中",
          "arrived": "到着しました", "stopped": "案内を中止しました", "navigating": "案内中"}


@dataclass(frozen=True)
class Announcement:
    key: str
    text: str
    priority: int


def announcement(key):
    return Announcement(key, PHRASES[key], PRIORITY.get(key, 0))


class GuideAnnouncer:
    """状態機械。時刻は単調増加の秒。各on_*とtickが今回読み上げるAnnouncementのリストを返す。"""

    def __init__(self, settle_time=1.0):
        self.settle_time = settle_time
        self.phase = "idle"           # idle / planning / navigating / arrived / stopped
        self.request_id = None
        self.destination = None
        self.remaining_m = None
        self.direction = None         # 画面に出す現在の方向キー（straight等）
        self.hold = self.slow = False
        self.person_hold = True       # holdの理由（True=人の通過待ち、False=カメラ・YOLOの途切れ）
        self.last_text = ""
        self._pending = None          # (方向キー, 最初に見た時刻)
        self._announced_direction = None
        self._direction_time = float("-inf")
        self._said_start = self._said_arriving = False

    def _say(self, key):
        item = announcement(key)
        self.last_text = item.text
        return [item]

    def _reset_route(self):
        self.direction, self._pending, self._announced_direction = None, None, None
        self._said_start = self._said_arriving = False
        self.hold = self.slow = False
        self.remaining_m = None

    def on_status(self, data, now):
        state = data.get("state")
        request = data.get("request_id") or None
        destination = data.get("destination")
        if isinstance(destination, dict) and destination.get("id"):
            self.destination = str(destination["id"])
        if state == "planning":
            if request != self.request_id or self.phase not in ("planning", "navigating"):
                self._reset_route()
            self.phase, self.request_id = "planning", request
            return []
        if state == "navigating":
            if request != self.request_id:
                self._reset_route()
                self.request_id = request
            self.phase = "navigating"
            if not self._said_start:
                self._said_start = True
                return self._say("start")
            return []
        if state == "arrived":
            if self.phase == "arrived":
                return []
            self._reset_route()
            self.phase = "arrived"
            return self._say("arrived")
        if state in FAILED_STATES:
            if self.phase not in ("planning", "navigating"):
                return []
            self._reset_route()
            self.phase = "stopped"
            return self._say("stopped")
        if state in REJECTED_STATES:
            if self.phase in ("arrived", "stopped"):
                return []
            self._reset_route()
            self.phase = "stopped"
            return self._say("start_failed")
        if state == "plan_complete":
            self._reset_route()
            self.phase = "idle"
        return []

    def on_direction(self, value, now):
        key = DIRECTION_KEYS.get(value)
        if self.phase != "navigating" or key is None:
            # NO_PATH / PATH_STALE等は「方向が分からない」。前の方向を言い直さない。
            self._pending = None
            if self.phase != "navigating":
                self.direction = None
            return []
        self.direction = key
        if self._pending is None or self._pending[0] != key:
            self._pending = (key, now)
        return self.tick(now)

    def tick(self, now):
        """方向が settle_time 秒続いたら読み上げる（経路の再計画による一瞬の揺れでは話さない）。"""
        if self.phase != "navigating" or self.hold or self._pending is None:
            return []
        key, since = self._pending
        settle = max(self.settle_time, STRAIGHT_SETTLE) if key == "straight" else self.settle_time
        if now - since < settle or key == self._announced_direction:
            return []
        if key != "arriving" and now - self._direction_time < DIRECTION_GAP:
            return []
        if key == "arriving":
            if self._said_arriving:
                return []
            self._said_arriving = True
        self._announced_direction, self._direction_time = key, now
        return self._say(key)

    def on_event(self, event, now):
        key = EVENT_KEYS.get(event)
        if key is None:
            return []
        if key == "person_stop":
            self.hold = self.person_hold = True
        elif key == "resume":
            self.hold = False
            # 止まっている間に変わった方向は、再開後に落ち着いてから改めて読む。
            if self._pending is not None:
                self._pending = (self._pending[0], now)
        elif key == "slow":
            self.slow = True
        return self._say(key)

    def on_guard(self, data):
        """obstacle_arbiterの状態で画面の停止・減速表示を合わせる（読み上げはイベントだけ）。"""
        if isinstance(data.get("hold"), bool):
            self.hold = data["hold"]
            # holdの理由。person_holdが無い古い配信側は人の通過待ちとみなす。
            self.person_hold = bool(data.get("person_hold", self.hold))
        if isinstance(data.get("slow"), bool):
            self.slow = data["slow"]

    def on_feedback(self, remaining_m):
        self.remaining_m = remaining_m

    def view(self):
        """画面表示: icon（straight/left/right/arriving/hold/arrived/stopped/idle/planning）、
        title（見出し）、detail（補足）、level（normal/warn/stop/done）。"""
        if self.phase == "navigating":
            if self.hold:
                icon, level = "hold", "stop"
            else:
                icon, level = (self.direction or "navigating"), ("warn" if self.slow else "normal")
        else:
            icon, level = self.phase, {"arrived": "done", "stopped": "stop"}.get(self.phase, "normal")
        title = TITLES.get(icon, "")
        notes = []
        if self.phase == "navigating" and self.hold:
            notes.append("前方に人がいます" if self.person_hold else "カメラの映像を確認しています")
        elif self.phase == "navigating" and self.slow:
            notes.append("減速中（障害物が近い）")
        if self.destination and self.phase in ("planning", "navigating", "arrived"):
            notes.append("目的地 " + self.destination)
        if self.phase == "navigating" and self.remaining_m is not None:
            notes.append(f"残り {self.remaining_m:.1f} m")
        return {"icon": icon, "title": title, "detail": "　".join(notes),
                "level": level, "last_text": self.last_text}
