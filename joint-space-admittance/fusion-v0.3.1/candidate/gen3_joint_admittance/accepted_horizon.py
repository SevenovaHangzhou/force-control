"""Transport-independent ledger: only acknowledged batches advance the reference.

Times use one monotonic/ROS clock chosen by the caller. A clock reset requires
discarding the ledger and explicitly re-arming. No hardware I/O here.
"""
from dataclasses import dataclass
import numpy as np


@dataclass
class Horizon:
    sequence: int
    times: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray

    def __post_init__(self):
        self.times = np.array(self.times, dtype=float, copy=True)
        self.positions = np.array(self.positions, dtype=float, copy=True)
        self.velocities = np.array(self.velocities, dtype=float, copy=True)
        if (self.times.ndim != 1 or len(self.times) < 2 or
                self.positions.shape != (len(self.times), 14) or
                self.velocities.shape != self.positions.shape or
                not all(np.isfinite(x).all() for x in (self.times, self.positions, self.velocities)) or
                not (np.diff(self.times) > 0).all()):
            raise ValueError('INVALID_HORIZON')
        for a in (self.times, self.positions, self.velocities):
            a.flags.writeable = False

    def sample(self, stamp):
        if not np.isfinite(stamp) or not self.times[0] <= stamp <= self.times[-1]:
            raise ValueError('REFERENCE_OUTSIDE_ACCEPTED_HORIZON')
        i = min(np.searchsorted(self.times, stamp, side='right') - 1, len(self.times)-2)
        h = self.times[i+1] - self.times[i]
        u = (stamp-self.times[i])/h
        p, q = self.positions[i:i+2]
        v, w = self.velocities[i:i+2]
        position = (2*u**3-3*u**2+1)*p+(u**3-2*u**2+u)*h*v+(-2*u**3+3*u**2)*q+(u**3-u**2)*h*w
        velocity = (6*u*u-6*u)/h*p+(3*u*u-4*u+1)*v+(-6*u*u+6*u)/h*q+(3*u*u-2*u)*w
        return position, velocity


class AcceptedHorizon:
    def __init__(self, epoch, initial):
        self.epoch = epoch
        self.accepted = initial
        self.pending = None
        self.fault = None
        self.last_attempt = initial.sequence

    def propose(self, candidate, now, minimum_lead=.004):
        if self.fault or self.pending is not None:
            raise ValueError('NOT_READY_FOR_PROPOSAL')
        if candidate.sequence <= self.last_attempt:
            raise ValueError('SEQUENCE_NOT_INCREASING')
        if candidate.times[0] < now+minimum_lead:
            raise ValueError('REPLACEMENT_TOO_LATE')
        p, v = self.accepted.sample(candidate.times[0])
        if not (np.allclose(p,candidate.positions[0],atol=1e-10,rtol=0) and
                np.allclose(v,candidate.velocities[0],atol=1e-10,rtol=0)):
            raise ValueError('DISCONTINUOUS_SPLICE')
        self.pending = candidate
        self.last_attempt = candidate.sequence

    def acknowledge(self, epoch, sequence, result):
        if epoch != self.epoch:
            self.fault = 'EPOCH_CHANGED'
            self.pending = None
            raise ValueError(self.fault)
        if self.pending is None or sequence != self.pending.sequence:
            return False
        pending, self.pending = self.pending, None
        if result != 0:
            self.fault = 'CONTROLLER_REJECTED'
            return False
        self.accepted = pending
        return True
