"""統合実機テストの通知表示とLiDAR監視。駆動指令は発行しない。"""

import json
import time


class PerceptionMonitor:
    def __init__(self, node):
        from std_msgs.msg import String

        self.proximity = None
        self.received = -float('inf')
        self.printed = {}
        for topic in ('proximity', 'navigation_state', 'obstacle_event'):
            node.create_subscription(String, '/navigation/' + topic,
                                     lambda message, topic=topic: self.receive(topic, message), 10)

    def receive(self, topic, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict):
            return
        now = time.monotonic()
        if topic == 'proximity':
            self.proximity, self.received = data, now
            fields = ('status', 'sectors')
        elif topic == 'navigation_state':
            fields = ('navigation', 'motion', 'guidance', 'avoidance')
        else:
            fields = ('label', 'distance_m', 'bearing_deg', 'side')
        summary = {key: data.get(key) for key in fields}
        previous, printed_at = self.printed.get(topic, (None, -float('inf')))
        if topic != 'obstacle_event' and (summary == previous or now - printed_at < 1.0):
            return
        self.printed[topic] = (summary, now)
        print(f'[{topic}] ' + json.dumps(summary, ensure_ascii=False), flush=True)

    def ready_reason(self):
        if time.monotonic() - self.received > 1.0:
            return '障害物監視の近接通知が未受信または古いです: /navigation/proximity'
        if self.proximity.get('status') != 'OK':
            return '障害物監視の入力・TFを確認してください: ' + str(self.proximity.get('status'))
        return None
