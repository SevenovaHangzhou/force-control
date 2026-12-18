"""Bounded session table. All methods run in the node's mutually exclusive group."""
from dataclasses import dataclass
import secrets
import time


@dataclass
class Lease:
    client: str
    sides: tuple
    until: int


class Leases:
    def __init__(self, ttl_ms, now=time.monotonic_ns):
        if type(ttl_ms) is not int or not 1 <= ttl_ms < 2**32:
            raise ValueError('Invalid lease_ttl_ms')
        self.ttl_ms, self.now = ttl_ms, now
        self.entries = {}
        self.next_expiry = None

    def acquire(self, client, side):
        if not client.strip() or len(client) > 64 or side not in ('left', 'right', 'both'):
            raise ValueError('INVALID_CLIENT_OR_SIDE')
        sides = ('left', 'right') if side == 'both' else (side,)
        for key, item in self.entries.items():
            if item.client == client:
                if item.sides != sides:
                    raise ValueError('CLIENT_SIDE_CONFLICT')
                self.renew(key)
                return key
        if len(self.entries) >= 64:
            raise ValueError('TOO_MANY_LEASES')
        key = secrets.token_hex(16)
        self.entries[key] = Lease(client, sides, self.now() + self.ttl_ms * 1_000_000)
        self._schedule()
        return key

    def renew(self, key):
        item = self.entries.get(key)
        now = self.now()
        if item is None or now >= item.until:
            raise ValueError('LEASE_UNKNOWN_OR_EXPIRED')
        item.until = now + self.ttl_ms * 1_000_000
        self._schedule()

    def release(self, key):
        if self.entries.pop(key, None) is None:
            raise ValueError('LEASE_UNKNOWN_OR_EXPIRED')
        self._schedule()

    def _schedule(self):
        self.next_expiry = min((item.until for item in self.entries.values()), default=None)

    def expire(self):
        now = self.now()
        if self.next_expiry is None or now < self.next_expiry:
            return False
        self.entries = {k: v for k, v in self.entries.items() if v.until > now}
        self._schedule()
        return True

    def clear(self):
        self.entries.clear()
        self.next_expiry = None

    def count(self, side):
        return sum(side in item.sides for item in self.entries.values())
