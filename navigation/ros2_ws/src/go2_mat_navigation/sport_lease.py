"""Unitree Sportのリースを取得し、期限前に更新する。"""

import json
import math
import os
import socket
import time


class SportLease:
    def __init__(self, node, request_type, response_type):
        self.request_type = request_type
        self.publisher = node.create_publisher(request_type, '/api/sport_lease/request', 10)
        self.subscription = node.create_subscription(response_type, '/api/sport_lease/response', self.receive, 10)
        self.context = f'{socket.gethostname()}/sport/{os.getpid()}'
        self.lease_id = 0
        self.term = 0.
        self.expires = self.renew_at = 0.
        self.pending = None
        self.failure = None

    def valid(self):
        return self.lease_id > 0 and self.failure is None and time.monotonic() < self.expires

    def restart(self):
        """失効・失敗したリースを捨て、次のtick()で取り直す。機体を動かしていない間だけ呼ぶ。"""
        self.lease_id, self.term = 0, 0.
        self.expires = self.renew_at = 0.
        self.pending = self.failure = None

    def tick(self):
        if self.failure is not None or not self.publisher.get_subscription_count():
            return
        now = time.monotonic()
        if self.lease_id and now >= self.expires:
            self.failure = 'Sportリースの有効期限が切れました'
            return
        if self.pending is not None:
            _, api, sent = self.pending
            timeout = min(.5, self.term * .4) if api == 102 else 1.
            if now - sent > timeout:
                self.failure = 'Sportリースの応答を受信できません'
            return
        if self.lease_id and now < self.renew_at:
            return
        req = self.request_type()
        identity = req.header.identity
        identity.id = time.monotonic_ns()
        identity.api_id = 102 if self.lease_id else 101
        req.header.lease.id = self.lease_id
        req.parameter = '{}' if self.lease_id else json.dumps({'name': self.context})
        self.pending = (identity.id, identity.api_id, now)
        self.publisher.publish(req)

    def receive(self, response):
        if self.pending is None or self.failure is not None:
            return
        request_id, api, sent = self.pending
        identity = response.header.identity
        if (identity.id, identity.api_id) != (request_id, api):
            return
        self.pending = None
        if response.header.status.code != 0:
            self.failure = f'Sportリースが拒否されました: {response.header.status.code}'
            return
        if api == 101:
            try:
                payload = json.loads(response.data)
                lease_id, term = payload['id'], float(payload['term']) / 1e6
                if type(lease_id) is not int or not 0 < lease_id < 2**63 or not math.isfinite(term) or term <= 0:
                    raise ValueError('invalid lease')
            except (TypeError, ValueError, KeyError, OverflowError):
                self.failure = 'Sportリースの応答を解釈できません'
                return
            self.lease_id, self.term = lease_id, term
        # 通信時間を引き、サーバーの期限より早く無効と判定する。
        self.expires = sent + self.term
        self.renew_at = sent + self.term * .3
        if time.monotonic() >= self.expires:
            self.failure = 'Sportリースの応答が遅すぎます'
