"""Nonblocking lease management for the contact observer."""
import time
import uuid

from la77_wrench_interfaces.srv import AcquireStream, StreamLease


class LeaseClient:
    def __init__(self, node, root, on_change, timeout):
        self.node, self.on_change, self.timeout = node, on_change, timeout
        self.acquire = node.create_client(AcquireStream, root+'/acquire')
        self.renew = node.create_client(StreamLease, root+'/renew')
        self.release = node.create_client(StreamLease, root+'/release')
        self.side = self.key = self.pending = None
        self.until = self.retry = 0.
        self.releasing = {}
        self.session = None

    def _release(self, key):
        if key and self.release.service_is_ready():
            future = self.release.call_async(StreamLease.Request(lease_id=key))
            self.releasing[future] = time.monotonic() + self.timeout

    def _drop(self):
        key, self.key = self.key, None
        if key:
            self.on_change(False)
            self._release(key)
        self.until = 0.

    def request(self, side):
        if self.side != side:
            self.side = side
            self._drop()
            self.session = uuid.uuid4().hex if side else None
            self.retry = 0.

    def _complete(self, now):
        client, future, session, sent = self.pending
        if not future.done() and now < sent + self.timeout:
            return
        self.pending = None
        result = None
        if future.done() and not future.cancelled() and future.exception() is None:
            result = future.result()
        else:
            client.remove_pending_request(future)
        is_new = client is self.acquire
        if session != self.session or not self.side:
            if is_new and result and result.accepted:
                self._release(result.lease_id)
            return
        if not result or not result.accepted:
            self._drop()
            self.retry = now + self.timeout
            self.node.get_logger().warning(
                'Net wrench lease unavailable: ' + (result.reason if result else 'timeout'),
                throttle_duration_sec=2.)
            return
        ttl = result.ttl_ms / 1000.
        # Count from request submission. A late reply cannot extend a stale lease.
        if now >= sent + ttl or (is_new and not result.lease_id):
            if is_new:
                self._release(result.lease_id)
            self._drop()
            self.retry = now + self.timeout
            return
        self.until = sent + ttl
        self.retry = sent + ttl / 3
        if is_new:
            self.key = result.lease_id
            self.on_change(True)
            self.node.get_logger().info('Net wrench lease active: ' + self.side + ' / ' + result.strategy)

    def tick(self):
        now = time.monotonic()
        for f, deadline in list(self.releasing.items()):
            if f.done() or now >= deadline:
                self.release.remove_pending_request(f)
                del self.releasing[f]
        if self.key and now >= self.until:
            self._drop()
            self.session = uuid.uuid4().hex
        if self.pending:
            self._complete(now)
        if not self.side or self.pending or now < self.retry:
            return
        if self.key:
            client, req = self.renew, StreamLease.Request(lease_id=self.key)
        else:
            client = self.acquire
            req = AcquireStream.Request(client_id=self.session, side=self.side)
        if client.service_is_ready():
            self.pending = client, client.call_async(req), self.session, now
        else:
            self.retry = now + min(.1, self.timeout)
            self.node.get_logger().warning('Waiting for ' + client.srv_name, throttle_duration_sec=2.)
