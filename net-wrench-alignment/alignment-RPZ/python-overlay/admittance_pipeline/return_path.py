"""Task-local, bounded replay of the acknowledged Rolling approach, including RP corrections."""
from dataclasses import dataclass
import hashlib
import json
import math
import uuid

import numpy as np


@dataclass(frozen=True)
class ReturnLimits:
    position_tolerance_m: float
    orientation_tolerance_deg: float
    suction_timeout_s: float
    clearance_timeout_s: float
    return_timeout_s: float
    max_points: int

    def __post_init__(self):
        if any(type(x) not in (int, float) or not math.isfinite(x) or x <= 0
               for x in vars(self).values()):
            raise ValueError("INVALID_RETURN_LIMITS")
        if type(self.max_points) is not int or self.max_points < 2:
            raise ValueError("INVALID_RETURN_CAPACITY")


class AcceptedPath:
    """Only replace the unexecuted suffix on an ACK, never on a proposal."""
    def __init__(self, spacing, max_points):
        self.spacing = spacing
        self.max_points = max_points
        self.knots = []
        self.final = False

    def acknowledge(self, stream, snapshot):
        pending = stream.pending
        stream.acknowledge(snapshot)
        if pending is None or stream.pending is not None:
            return
        new = stream.committed
        if not new or self.final:
            raise ValueError("RETURN_INVALID_ACK")
        start, rem = divmod(new[0].time_ns, self.spacing)
        if rem or not 0 <= start <= len(self.knots):
            raise ValueError("RETURN_PATH_GAP")
        if start + len(new) > self.max_points:
            raise ValueError("RETURN_PATH_CAPACITY")
        for i, k in enumerate(new, start):
            if k.time_ns != i * self.spacing:
                raise ValueError("RETURN_PATH_GAP")
        self.knots[start:] = new
        self.final = stream.final_sent

    def reverse(self, source):
        if not self.final or len(self.knots) < 2:
            raise ValueError("RETURN_PATH_INCOMPLETE")
        for k in (self.knots[0], self.knots[-1]):
            if np.any(k.v != 0.) or np.any(k.a != 0.):
                raise ValueError("RETURN_ENDPOINT_MOVING")
        return ReverseSource(source, self.knots, self.spacing)


class ReverseSource:
    """CurrentStream uses the same q/v interpolation in reverse time."""
    def __init__(self, source, path, spacing):
        self.source = source
        self.spacing = spacing
        self.end_ns = path[-1].time_ns
        self.points = [type(k)(self.end_ns-k.time_ns, k.q.copy(), -k.v, k.a.copy())
                       for k in reversed(path)]
        self.anchor = self.points[0]

    def rollout(self, anchor, times, velocity):
        out = []
        for at in times:
            i, rem = divmod(at, self.spacing)
            if rem or i < 0:
                raise ValueError("RETURN_OFF_GRID")
            k = self.points[min(i, len(self.points)-1)]
            out.append(type(k)(at, k.q, k.v, k.a))
        return out

    def validate(self, knots):
        return self.source.validate(knots)

    def proposal(self, task_id, model_id, names, loaded, sessions):
        data = dict(task_id=task_id, request_id=uuid.uuid4().hex, model_id=model_id,
                    joint_names=list(names), loaded_sides=sorted(loaded), sessions=dict(sessions),
                    spacing_ns=self.spacing, position=[k.q.tolist() for k in self.points],
                    velocity=[k.v.tolist() for k in self.points])
        raw = json.dumps(data, allow_nan=False, sort_keys=True, separators=(',', ':'))
        data['path_id'] = hashlib.sha256(raw.encode()).hexdigest()
        return data


def endpoint_errors(model, positions, target, sides, limits, joint_tolerance):
    """Compare FK of fresh feedback against the saved TCP transforms, including orientation."""
    errors = {}
    for side in sides:
        chain = model.chains[side]
        actual = np.array([positions[n] for n in chain.names], dtype=float)
        desired = np.array([target[n] for n in chain.names], dtype=float)
        tol = np.asarray(joint_tolerance, dtype=float)
        if (tol.shape != actual.shape or not np.isfinite([actual, desired, tol]).all()
                or (tol <= 0).any() or (abs(actual-desired) > tol).any()):
            raise ValueError(f"RETURN_JOINT_MISMATCH:{side}")
        a = chain.fk_jacobian(actual)[0]
        b = chain.fk_jacobian(desired)[0]
        distance = float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
        cos_angle = (np.trace(a[:3, :3].T @ b[:3, :3])-1.) / 2.
        angle = math.degrees(math.acos(np.clip(cos_angle, -1., 1.)))
        if (not math.isfinite(distance+angle) or distance > limits.position_tolerance_m
                or angle > limits.orientation_tolerance_deg):
            raise ValueError(f"RETURN_POSE_MISMATCH:{side}")
        errors[side] = dict(position_error_m=distance, orientation_error_deg=angle)
    return errors
