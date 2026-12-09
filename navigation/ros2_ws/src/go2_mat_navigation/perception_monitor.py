"""障害物担当（go2_perception）と音声（integration/guide_voice.py）の状態を監視・表示する。駆動指令は発行しない。

go2_destination_navigation/perception_monitor.pyをマット走行用に移し、案内文言と音声の状態を加えたもの。
"""

import json
import time

FIELDS = {
    'proximity': ('status', 'sectors'),
    'navigation_state': ('navigation', 'motion', 'guidance', 'avoidance', 'detour_obstacle'),
    'obstacle_event': ('label', 'distance_m', 'bearing_deg', 'side'),
    'obstacle_guard': ('status', 'hold', 'camera_hold', 'slow', 'person_blocking', 'lidar_front_m'),
    'builtin_avoid': ('status', 'original_enable', 'current_enable'),
}
# 1回の目的地の最後に読み上げる案内（go2_perception/announcer.pyのFINAL_KEYS）。
FINAL_VOICE_KEYS = ('arrived', 'stopped', 'start_failed')
# カメラ・YOLOの検出が途切れても、この秒数まではobstacle_arbiterのholdで止まって待つだけにする。
# 2コアのVMでは検出が数秒途切れることがあり（2026-12-09実機で最大約4秒）、1回の途切れで案内全体を
# 中止しないため。途切れている間は停止しているので、人の前で進むことはない。
CAMERA_STALE_GRACE = 5.0


class PerceptionMonitor:
    def __init__(self, node, require_guard=False, verbose=False):
        from std_msgs.msg import String

        self.proximity = None
        self.received = -float('inf')
        self.require_guard = require_guard
        self.verbose = verbose
        self.guard, self.guard_received = None, -float('inf')
        self.camera_stale_since = None
        self.printed = {}
        for topic in tuple(FIELDS) + ('guide_event', 'announcement'):
            node.create_subscription(String, '/navigation/' + topic,
                                     lambda message, topic=topic: self.receive(topic, message), 10)

    def receive(self, topic, message):
        if topic == 'guide_event':
            # 障害物担当の案内イベント（STATIC_OBSTACLE / MOVING_OBSTACLE / PATH_CLEAR / SLOW_DOWN）。JSONではない。
            print(f'[障害物] {message.data}', flush=True)
            return
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict):
            return
        now = time.monotonic()
        if topic == 'announcement':
            print(f"[案内] {data.get('text', '')}", flush=True)
            return
        if topic == 'proximity':
            self.proximity, self.received = data, now
        elif topic == 'obstacle_guard':
            self.guard, self.guard_received = data, now
            if data.get('status') != 'CAMERA_STALE':
                self.camera_stale_since = None
            elif self.camera_stale_since is None:
                self.camera_stale_since = now
        if not self.verbose and topic in ('proximity', 'navigation_state'):
            return
        summary = {key: data.get(key) for key in FIELDS[topic]}
        previous, printed_at = self.printed.get(topic, (None, -float('inf')))
        if topic != 'obstacle_event' and (summary == previous or now - printed_at < 1.0):
            return
        self.printed[topic] = (summary, now)
        print(f'[{topic}] ' + json.dumps(summary, ensure_ascii=False), flush=True)

    def ready_reason(self):
        now = time.monotonic()
        if now - self.received > 1.0:
            return '障害物監視の近接通知が未受信または古いです: /navigation/proximity'
        if self.proximity.get('status') != 'OK':
            return '障害物監視の入力・TFを確認してください: ' + str(self.proximity.get('status'))
        if self.require_guard:
            # カメラが止まると人の前で停止できないため、案内を始めない／中止する。
            if now - self.guard_received > 1.0:
                return '人の検出による停止判定が未受信または古いです: /navigation/obstacle_guard'
            status = self.guard.get('status')
            if self.guard.get('person_stop') is False:
                return None  # 人で止まらない設定ではカメラを動きに使わないので、映像の有無で止めない
            if status == 'CAMERA_STALE' and self.camera_stale_since is not None:
                stale = now - self.camera_stale_since
                if stale < CAMERA_STALE_GRACE:
                    return None  # holdで停止して検出の再開を待っている
                return f'カメラ・YOLOの検出が{stale:.1f}秒途切れています: CAMERA_STALE'
            if status != 'OK':
                return 'カメラ・YOLOの検出を確認してください: ' + str(status)
        return None


class VoiceMonitor:
    """integration/guide_voice.pyの/navigation/voice_status（JSON、約1Hz）を受ける。"""

    def __init__(self, node):
        from std_msgs.msg import String

        self.status, self.received = None, -float('inf')
        node.create_subscription(String, '/navigation/voice_status', self.receive, 10)

    def receive(self, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if isinstance(data, dict):
            self.status, self.received = data, time.monotonic()

    def ready_reason(self):
        if self.status is None or time.monotonic() - self.received > 3.0:
            return 'Go2の音声案内プログラムの準備を待っています: /navigation/voice_status'
        if not self.status.get('ready'):
            return 'Go2の音声案内の準備中: ' + str(self.status.get('error') or self.status.get('state') or '')
        return None

    def played_count(self):
        return int((self.status or {}).get('played_count') or 0)

    def finished_after(self, count):
        """countの後に最後の案内（到着・中止）を読み終え、待ちがなくなったか。"""
        status = self.status or {}
        return (self.played_count() > count and status.get('last_played') in FINAL_VOICE_KEYS
                and not status.get('playing') and not status.get('pending'))
