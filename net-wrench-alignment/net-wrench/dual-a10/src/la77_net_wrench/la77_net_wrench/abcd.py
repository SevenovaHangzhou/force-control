"""Frozen ABCD-20261218-v1 observation models. Never import code from the ZIP."""
import hashlib
import json
from zipfile import ZipFile

import numpy as np

from .stream import positive

VERSION = 'ABCD-20261218-v1'
METHODS = ('A', 'B', 'C', 'D')
SHA256 = {
    'protocol': '7896c30b56f60bb55df6a43d53db2f91c234c3cb60fdac893010e0b4ac0a6318',
    'static': '3b64bbbdc1c2d2c433d28a5cd8446183fbe8a40210e621c823d7f3e428d8cecf',
    'wrist': 'e275b31f7f7ec7d3de831e292e4de54650d893ddcfbbf219e430f01640dc2e88',
}


def load_archive(path, model):
    data = {}
    with ZipFile(path) as archive:
        for key, expected in SHA256.items():
            filename = f'{VERSION}/frozen/{key}.json'
            if archive.namelist().count(filename) != 1 or archive.getinfo(filename).file_size > 200000:
                raise ValueError('ABCD_BAD_MEMBER: ' + filename)
            raw = archive.read(filename)
            if hashlib.sha256(raw).hexdigest() != expected:
                raise ValueError('ABCD_HASH_MISMATCH: ' + filename)
            data[key] = json.loads(raw)
    protocol = data['protocol']
    if model.runtime_model_sha256 != protocol['runtime_model_sha256']:
        raise ValueError('ABCD_RUNTIME_URDF_MISMATCH')
    for side in ('left', 'right'):
        binding = model.bundle['sides'][side]
        static = data['static'][side]
        if (binding['sensor_frame'] != static['sensor_frame']
                or binding['sensor_name'] != data['wrist'][side]['sensor_name']
                or binding['joint_names'] != static['joint_names']
                or binding['raw_units_per_N_Nm'] != protocol['raw_units_per_N_Nm']
                or model.bundle['base_frame'] != static['gravity_frame']
                or binding['model']['kind'] != 'physical'
                or binding['tool_version'] != 'A10' or binding['suction_cups'] != 10):
            raise ValueError('ABCD_BINDING_MISMATCH: ' + side)
    return data


class StaticLoad:
    """Exactly the two static regressors used by A. D needs only torque columns."""
    def __init__(self, spec, torque_only):
        self.cols = slice(3, 6) if torque_only else slice(0, 6)
        self.kind = spec['kind']
        if self.kind == 'harmonic':
            self.mean, self.scale = np.array(spec['mean']), np.array(spec['scale'])
            self.coef = np.array(spec['coefficient'])[:, self.cols].copy()
        elif self.kind == 'physical_rbf':
            p = spec['physical']
            self.mass, self.first = p['mass'], np.array(p['first_moment'])
            self.bias = np.array(p['bias'])[self.cols]
            self.anchors = np.array(spec['anchors'])
            self.norms = np.sum(self.anchors**2, axis=1)
            self.factor = -.5 / spec['lengthscale']**2
            self.alpha = np.array(spec['alpha'])[:, self.cols].copy()
        else:
            raise ValueError('ABCD_UNKNOWN_MODEL')

    def __call__(self, g, q):
        x = np.concatenate((g/9.80665, np.sin(q), np.cos(q)), axis=1)
        if self.kind == 'harmonic':
            design = np.column_stack((np.ones(len(q)), x))
            return ((design-self.mean)/self.scale) @ self.coef
        d2 = np.sum(x*x, axis=1)[:, None] + self.norms - 2*(x @ self.anchors.T)
        correction = np.exp(self.factor * np.maximum(0., d2)) @ self.alpha
        torque = np.cross(self.first, g)
        rigid = torque if self.cols.start == 3 else np.column_stack((self.mass*g, torque))
        return rigid + self.bias + correction


class ABCD:
    """A is absolute. B/C/D use the last completed, explicitly confirmed empty window."""
    version = VERSION

    def __init__(self, model, side, name, data, reference):
        self.name, self.side, self.model = name, side, model
        self.units = np.array(data['protocol']['raw_units_per_N_Nm'])
        self.static = None
        if name in ('A', 'B', 'D'):
            self.static = StaticLoad(data['static'][side]['model'], name == 'D')
        if name in ('C', 'D'):
            spec = data['wrist'][side]
            self.scale = spec['gravity_scale']
            self.coef = np.array(spec['coefficient'])[:, :3 if name == 'D' else 6]
        if name != 'A':
            self._limits(**reference)
        self.reset()

    def _limits(self, *, duration_s, counter_step, max_gap_s, max_speed_rad_s,
                max_joint_span_rad, max_lift_span_m):
        self.duration = round(positive(duration_s, 'duration_s') * 1e9)
        self.gap = round(positive(max_gap_s, 'max_gap_s') * 1e9)
        if type(counter_step) is not int or not 0 < counter_step < 2**32 or self.duration < 1:
            raise ValueError('ABCD_BAD_REFERENCE_CLOCK')
        self.step = counter_step
        self.speed = positive(max_speed_rad_s, 'max_speed_rad_s')
        self.span = np.array([positive(max_joint_span_rad, 'max_joint_span_rad')]*7 +
                             [positive(max_lift_span_m, 'max_lift_span_m')])

    def reset(self):
        self.ready = self.name == 'A'
        self.zero_ns = self.anchor = self.start = None
        self.n = 0
        self.status = 'STATIC' if self.ready else 'WAITING_FOR_UNLOADED_CONFIRMATION'

    def begin(self, stamp, pump):
        if self.name == 'A' or self.start is not None or (pump and pump.at(stamp) is None):
            return False
        self.start = stamp
        self.generation = pump.generation if pump else None
        self.n = 0
        self.total = np.zeros(6 if self.name != 'D' else 3)
        self.status = 'REFRESHING' if self.ready else 'COLLECTING'
        return True

    def cancel(self, reason):
        # An interrupted refresh cannot replace the previous, completed reference.
        self.start = None
        self.status = reason

    def _collect(self, rows, residual, pump):
        for i, ts in enumerate(rows['stamp_ns']):
            t = int(ts)
            if t <= self.start:
                continue
            if pump and (pump.generation != self.generation or pump.at(t) is None):
                self.cancel('REFERENCE_PUMP_CHANGED')
                break
            count = int(rows['counters'][i])
            if (not self.n and t-self.start > self.gap) or (self.n and
                    (count-self.last_counter != self.step or not 0 < t-self.last_t <= self.gap)):
                self.cancel('REFERENCE_GAP')
                break
            pose = np.append(rows['joints'][i], rows['positions']['updown'][i])
            if not self.n:
                self.first_t = t
                self.low, self.high = pose.copy(), pose.copy()
            np.minimum(self.low, pose, out=self.low)
            np.maximum(self.high, pose, out=self.high)
            if (np.max(np.abs(rows['velocities'][i])) > self.speed
                    or np.any(self.high-self.low > self.span)):
                self.cancel('REFERENCE_MOVING')
                break
            self.total += residual[i]
            self.n += 1
            self.last_t, self.last_counter = t, count
            if t-self.first_t >= self.duration:
                self.anchor = self.total / self.n
                self.zero_ns = t
                self.ready, self.status, self.start = True, 'READY', None
                return i+1
        return len(residual)

    def compute(self, rows, pump):
        q = rows['joints']
        if not self.ready and self.start is None:
            return None, None, len(q)
        g = self.model.gravity[self.side].gravity(rows['positions'])
        raw = rows['raw_counts'] / self.units
        if self.name in ('A', 'B'):
            load = self.static(g, q)
        else:
            wrist = q[:, -3:]
            x = np.concatenate((g/self.scale, np.sin(wrist), np.cos(wrist)), axis=1)
            load = x @ self.coef
            if self.name == 'D':
                load = np.column_stack((load, self.static(g, q)))
        first = 0
        if self.name != 'A':
            # For C/D, mean(y - x @ coef) equals mean(y) - mean(x) @ coef.
            # For B the reference is the mean residual of the static model.
            end = len(q)
            previous = self.anchor
            view = load[:, :3] if self.name == 'D' else load
            if self.start is not None:
                original = rows['original_counts'][:, :view.shape[1]] / self.units[:view.shape[1]]
                end = self._collect(rows, original-view, pump)
            if previous is None:
                first = end
            else:
                view[:end] += previous
            if end < len(q):
                view[end:] += self.anchor
        if not np.isfinite(load).all():
            raise ValueError('ABCD_NONFINITE_LOAD')
        return raw-load, load, first
