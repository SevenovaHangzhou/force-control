"""Frozen D-20261218-v1 observation model. Coefficients are read from the frozen archive."""
import hashlib
import json
from zipfile import ZipFile

import numpy as np

from .stream import positive

VERSION = 'ABCD-20261218-v1'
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


class StaticTorque:
    """Only the three torque columns of the frozen static fit are used."""
    def __init__(self, spec):
        self.kind = spec['kind']
        if self.kind == 'harmonic':
            self.mean, self.scale = np.array(spec['mean']), np.array(spec['scale'])
            self.coef = np.array(spec['coefficient'])[:, 3:6].copy()
        elif self.kind == 'physical_rbf':
            p = spec['physical']
            self.first = np.array(p['first_moment'])
            self.bias = np.array(p['bias'])[3:6]
            self.anchors = np.array(spec['anchors'])
            self.norms = np.sum(self.anchors**2, axis=1)
            self.factor = -.5 / spec['lengthscale']**2
            self.alpha = np.array(spec['alpha'])[:, 3:6].copy()
        else:
            raise ValueError('ABCD_UNKNOWN_MODEL')

    def __call__(self, g, q):
        x = np.concatenate((g/9.80665, np.sin(q), np.cos(q)), axis=1)
        if self.kind == 'harmonic':
            design = np.column_stack((np.ones(len(q)), x))
            return ((design-self.mean)/self.scale) @ self.coef
        d2 = np.sum(x*x, axis=1)[:, None] + self.norms - 2*(x @ self.anchors.T)
        correction = np.exp(self.factor * np.maximum(0., d2)) @ self.alpha
        return np.cross(self.first, g) + self.bias + correction


class WristForceStaticTorque:
    """D uses an unloaded reference for force only. Torque is absolute."""
    version = VERSION
    name = 'D'

    def __init__(self, model, side, data, reference):
        self.side, self.model = side, model
        self.units = np.array(data['protocol']['raw_units_per_N_Nm'])
        self.static = StaticTorque(data['static'][side]['model'])
        spec = data['wrist'][side]
        self.scale = spec['gravity_scale']
        self.coef = np.array(spec['coefficient'])[:, :3].copy()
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

    def predicted_force(self, model, positions, joints):
        gravity = model.gravity[self.side].gravity(positions)
        wrist = joints[:, -3:]
        x = np.concatenate((gravity / self.scale, np.sin(wrist), np.cos(wrist)), axis=1)
        return x @ self.coef

    def reset(self):
        self.ready = False
        self.zero_ns = self.anchor = self.start = None
        self.n = 0
        self.status = 'WAITING_FOR_UNLOADED_CONFIRMATION'

    def begin(self, stamp, pump):
        if self.start is not None or (pump and pump.at(stamp) is None):
            return False
        self.start = stamp
        self.generation = pump.generation if pump else None
        self.n = 0
        self.total = np.zeros(3)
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
        wrist = q[:, -3:]
        x = np.concatenate((g/self.scale, np.sin(wrist), np.cos(wrist)), axis=1)
        force = x @ self.coef
        # The sample completing a reference is still scored with the old bias.
        previous = self.anchor
        end = len(q)
        if self.start is not None:
            original = rows['original_counts'][:, :3] / self.units[:3]
            end = self._collect(rows, original - force, pump)
        if previous is not None:
            force[:end] += previous
        if end < len(q):
            force[end:] += self.anchor
        first = end if previous is None else 0
        load = np.column_stack((force, self.static(g, q)))
        if not np.isfinite(load).all():
            raise ValueError('ABCD_NONFINITE_LOAD')
        return raw-load, load, first
