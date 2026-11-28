"""統合実機テストの通知表示とLiDAR監視。駆動指令は発行しない。"""

import json
import time

FIELDS = {
    'proximity': ('status', 'sectors'),
    'navigation_state': ('navigation', 'motion', 'guidance', 'avoidance', 'detour_obstacle'),
    'obstacle_event': ('label', 'distance_m', 'bearing_deg', 'side'),
    'obstacle_guard': ('status', 'hold', 'person_blocking', 'lidar_front_m'),
    'builtin_avoid': ('status', 'original_enable', 'current_enable'),
}


class PerceptionMonitor:
    def __init__(self, node, require_guard=False):
        from std_msgs.msg import String

        self.proximity = None
        self.received = -float('inf')
        self.require_guard = require_guard
        self.guard, self.guard_received = None, -float('inf')
        self.printed = {}
        for topic in tuple(FIELDS) + ('guide_event',):
            node.create_subscription(String, '/navigation/' + topic,
                                     lambda message, topic=topic: self.receive(topic, message), 10)

    def receive(self, topic, message):
        if topic == 'guide_event':
            # 障害物担当の案内イベント（STATIC_OBSTACLE / MOVING_OBSTACLE / PATH_CLEAR）。JSONではない。
            print(f'[guide_event] {message.data}', flush=True)
            return
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict):
            return
        now = time.monotonic()
        if topic == 'proximity':
            self.proximity, self.received = data, now
        elif topic == 'obstacle_guard':
            self.guard, self.guard_received = data, now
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
            if self.guard.get('status') != 'OK':
                return 'カメラ・YOLOの検出を確認してください: ' + str(self.guard.get('status'))
        return None
