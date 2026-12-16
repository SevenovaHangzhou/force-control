"""Fixed-P return with constant-attitude clearance and a joint-space finish."""
from dataclasses import dataclass
import hashlib
import json
import math
import uuid

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class ReturnLimits:
    position_tolerance_m: float
    orientation_tolerance_deg: float
    suction_timeout_s: float
    clearance_timeout_s: float
    return_timeout_s: float
    max_points: int
    extraction_s: float
    recovery_s: float
    max_extraction_m: float
    held_tolerance: float
    carry_timeout_s: float

    def __post_init__(self):
        if any(type(x) not in (int, float) or not math.isfinite(x) or x <= 0
               for x in vars(self).values()):
            raise ValueError("INVALID_RETURN_LIMITS")
        if type(self.max_points) is not int or self.max_points < 7:
            raise ValueError("INVALID_RETURN_CAPACITY")


def vector(data, size):
    if (not isinstance(data, list) or len(data) != size or
            any(type(x) not in (int, float) or not math.isfinite(x) for x in data)):
        raise ValueError("RETURN_INVALID_VECTOR")
    return np.array(data, dtype=float)


def request_context(request, sides, limits):
    if request.get("protocol") != "fixed-p/2":
        raise ValueError("RETURN_PROTOCOL_REQUIRED")
    data = {k: request.get(k) for k in ("scene_id", "payload_id", "destination_id")}
    if not all(isinstance(v, str) and 0 < len(v.strip()) <= 128 for v in data.values()):
        raise ValueError("RETURN_CONTEXT_REQUIRED")
    moves = request.get("extraction")
    if not isinstance(moves, dict) or set(moves) != set(sides):
        raise ValueError("RETURN_EXTRACTION_REQUIRED")
    for move in moves.values():
        if not isinstance(move, dict) or not isinstance(move.get("frame"), str) or not move["frame"]:
            raise ValueError("RETURN_FRAME_REQUIRED")
        length = np.linalg.norm(vector(move.get("delta_m"), 3))
        if not 0 < length <= limits.max_extraction_m:
            raise ValueError("RETURN_EXTRACTION_RANGE")
    return dict(data, extraction=moves, protocol="fixed-p/2")


def solve(chain, q, goal):
    """Small continuous IK increments, base-frame geometric Jacobian."""
    for _ in range(12):
        pose, jac = chain.fk_jacobian(q)
        error = np.r_[goal[:3, 3]-pose[:3, 3],
                      Rotation.from_matrix(goal[:3, :3] @ pose[:3, :3].T).as_rotvec()]
        if np.isfinite(error).all() and np.linalg.norm(error) < 1e-8:
            return q
        dq = np.linalg.lstsq(jac, error, rcond=1e-6)[0]
        if not np.isfinite(dq).all() or np.max(abs(dq)) > .1:
            break
        q = q+dq
    raise ValueError("RETURN_EXTRACTION_IK")


def segment(knot, controls, spacing, start):
    # Uniform cubic B-spline at knot times. Triple endpoints give v=a=0.
    dt = spacing * 1e-9
    padded = [controls[0]]*2 + controls + [controls[-1]]*2
    for i, (a, b, c) in enumerate(zip(padded, padded[1:], padded[2:])):
        yield knot((start+i)*spacing, b+((a-b)+(c-b))/6, (c-a)/(2*dt), ((a-b)+(c-b))/dt**2)


def tcp_state(model, q, sides):
    state = {}
    for side in sides:
        chain = model.chains[side]
        pose = chain.fk_jacobian(np.array([q[n] for n in chain.names]))[0]
        state[side] = dict(frame=chain.base, tip=chain.tip, xyz=pose[:3, 3].tolist(),
                           xyzw=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist())
    return state


def check_frozen(model, sides, actual, expected, limits):
    active = {n for side in sides for n in model.chains[side].names}
    if any(not abs(actual[n]-expected[n]) <= limits.held_tolerance
           for n in model.names if n not in active):
        raise ValueError("RETURN_HELD_AXIS_DRIFT")


class LoadedPath:
    def __init__(self, source, end, p, model, sides, context, limits, spacing, guard):
        self.source, self.spacing = source, spacing
        if np.any(end.v != 0) or np.any(end.a != 0):
            raise ValueError("RETURN_ENDPOINT_MOVING")
        n, m = [max(3, math.ceil(t*1e9/spacing)) for t in (limits.extraction_s, limits.recovery_s)]
        if n+m+1 > limits.max_points:
            raise ValueError("RETURN_PATH_CAPACITY")
        self.end_ns = (n+m)*spacing
        if self.end_ns >= limits.return_timeout_s*1e9:
            raise ValueError("RETURN_DURATION_EXCEEDS_TIMEOUT")
        self.split = n
        q = end.q.copy()
        target = q.copy()
        tasks = []
        for side in sides:
            chain, move = model.chains[side], context["extraction"][side]
            if move["frame"] != chain.base:
                raise ValueError("RETURN_FRAME_MISMATCH")
            ids = [model.names.index(k) for k in chain.names]
            target[ids] = [p[k] for k in chain.names]
            tasks.append((chain, ids, chain.fk_jacobian(q[ids])[0], vector(move["delta_m"], 3)))
        controls = [q.copy()]
        for i in range(1, n-1):
            guard()
            u = i/(n-2)
            for chain, ids, base, delta in tasks:
                goal = base.copy()
                goal[:3, 3] += delta*(u**3*(10-15*u+6*u*u))
                q[ids] = solve(chain, q[ids], goal)
            controls.append(q.copy())
        self.points = list(segment(type(end), controls, spacing, 0))
        # Recover the original redundant-arm branch exactly, without another endpoint IK.
        recovery = [q+(target-q)*(u**3*(10-15*u+6*u*u)) for u in np.linspace(0., 1., m-1)]
        recovery[-1] = target
        self.points.extend(list(segment(type(end), recovery, spacing, n))[1:])
        self.anchor = self.points[0]
        for i in range(0, len(self.points)-1, 16):
            guard()
            curve = self.validate(self.points[i:i+17])
            for j in range(i*2, min(n, i+16)*2+1):
                point = curve(j*.5*spacing*1e-9)
                for chain, ids, base, delta in tasks:
                    pose = chain.fk_jacobian(point[ids])[0]
                    d = pose[:3, 3]-base[:3, 3]
                    nearest = delta if j == n*2 else np.clip(d@delta/(delta@delta), 0, 1)*delta
                    angle = Rotation.from_matrix(pose[:3, :3] @ base[:3, :3].T).magnitude()
                    if not (np.linalg.norm(d-nearest) <= limits.position_tolerance_m
                            and math.degrees(angle) <= limits.orientation_tolerance_deg):
                        raise ValueError("RETURN_EXTRACTION_DEVIATION")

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

    def proposal(self, request):
        data = dict(request, request_id=uuid.uuid4().hex, r_index=self.split,
                    spacing_ns=self.spacing, position=[k.q.tolist() for k in self.points],
                    velocity=[k.v.tolist() for k in self.points])
        data.pop("stamp_ns")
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
