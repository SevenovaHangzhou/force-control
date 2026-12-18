"""Batch inference for the exported physical model plus smooth joint correction."""
import hashlib
import json
from pathlib import Path
import numpy as np
from .kinematics import SensorGravity


class Compensator:
    def __init__(self, bundle_path, model_path, runtime_model_path, *, backend='native'):
        if backend not in ('native', 'numpy'):
            raise ValueError('compute_backend must be native or numpy')
        self.backend = backend
        self.native_models = {}
        self.bundle = json.loads(Path(bundle_path).read_text())
        if self.bundle.get('schema') != 'la77-static-six-axis-compensation-v1':
            raise ValueError('Unsupported compensation bundle schema')
        model_bytes = Path(model_path).read_bytes()
        if hashlib.sha256(model_bytes).hexdigest() != self.bundle['model_sha256']:
            raise ValueError('Frozen model does not match compensation bundle')
        runtime_bytes = Path(runtime_model_path).read_bytes()
        self.runtime_model_sha256 = hashlib.sha256(runtime_bytes).hexdigest()
        runtime_xml = runtime_bytes.decode()
        self.gravity, self.models = {}, {}
        for side, binding in self.bundle['sides'].items():
            frozen = SensorGravity(model_bytes.decode(), binding['sensor_frame'])
            live = SensorGravity(runtime_xml, binding['sensor_frame'])
            if len(frozen.chain) != len(live.chain):
                raise ValueError('Runtime sensor chain length changed: ' + side)
            for old, current in zip(frozen.chain, live.chain):
                if old[:2] != current[:2] or not np.array_equal(old[2], current[2]) or not np.array_equal(old[3], current[3]):
                    raise ValueError('Runtime sensor rotation differs: ' + side)
            if self.bundle['base_frame'] != 'base_footprint' or len(binding['joint_names']) != 7:
                raise ValueError('Unsupported base frame or joint order')
            m = binding['model']
            if m['kind'] == 'physical':
                expected = {'left': ('2640142', 18), 'right': ('2640145', 26)}
                if (set(self.bundle['sides']) != set(expected)
                    or (binding['sensor_serial'], binding['ring_position']) != expected[side]
                    or binding.get('tool_version') != 'A10' or binding.get('suction_cups') != 10
                    or binding['sensor_frame'] != f'{side}_ft_sensor_link'
                    or binding['joint_names'] != [f'{side}_joint{i}' for i in range(1, 8)]
                    or binding['raw_units_per_N_Nm'] != [10000.] * 6):
                    raise ValueError('Physical model requires the installed dual A10 wrist binding')
                if self.runtime_model_sha256 != self.bundle['model_sha256']:
                    raise ValueError('A10 model requires the calibrated production URDF')
                anchors, alpha = np.empty((0, 17)), np.empty((0, 6))
                scale = 1.
            elif m['kind'] == 'physical_rbf':
                anchors, alpha = np.array(m['anchors']), np.array(m['alpha'])
                scale = m['lengthscale']
            else:
                raise ValueError('Unsupported compensation model')
            physical = m['physical']
            first, bias = np.asarray(physical['first_moment']), np.asarray(physical['bias'])
            if first.shape != (3,) or bias.shape != (6,):
                raise ValueError('Invalid dimensions for first moment or session bias')
            values = np.r_[anchors.ravel(), alpha.ravel(), physical['mass'], first, bias, scale]
            if anchors.ndim != 2 or anchors.shape[1] != 17 or alpha.shape != (len(anchors), 6):
                raise ValueError('Invalid RBF coefficient dimensions')
            if not np.isfinite(values).all() or scale <= 0 or physical['mass'] <= 0:
                raise ValueError('Invalid numeric compensation parameters')
            self.gravity[side] = frozen
            self.models[side] = dict(anchors=anchors, alpha=alpha, scale=float(scale),
                                     anchor_norms=np.sum(anchors*anchors, axis=1),
                                     negative_half_inverse_scale_squared=-.5 / float(scale)**2,
                                     mass=float(physical['mass']), first=first, bias=bias)
        if backend == 'native':
            # Import only after all frozen/runtime model and coefficient checks.
            # An unavailable extension fails startup instead of silently falling back.
            from . import _native
            self.native = _native
            for side, binding in self.bundle['sides'].items():
                gravity, model = self.gravity[side], self.models[side]
                names = binding['joint_names']
                rotations = np.array([np.concatenate([origin.ravel(), outer.ravel(), skew.ravel()])
                                      for _, origin, outer, skew in gravity.rotations]).reshape(-1, 27)
                indices = np.array([names.index(name) for name, _, _, _ in gravity.rotations])
                self.native_models[side] = _native.prepare(
                    model['anchors'], model['alpha'], rotations, indices,
                    gravity.final_rotation, model['first'], model['bias'], model['mass'],
                    model['scale'], binding['raw_units_per_N_Nm'])

    def predict(self, side, gravity, joints):
        gravity, joints = np.asarray(gravity, float), np.asarray(joints, float)
        if gravity.ndim != 2 or gravity.shape[1] != 3 or joints.shape != (len(gravity), 7):
            raise ValueError('Expected Nx3 gravity and Nx7 joint arrays')
        if not np.isfinite(gravity).all() or not np.isfinite(joints).all():
            raise ValueError('Nonfinite gravity or joint input')
        m = self.models[side]
        x = np.c_[gravity / 9.80665, np.sin(joints), np.cos(joints)]
        distance = -2 * (x @ m['anchors'].T)
        distance += m['anchor_norms']
        distance += np.sum(x*x, axis=1)[:, None]
        # Norm expansion can round slightly below zero at a training anchor.
        np.maximum(distance, 0., out=distance)
        distance *= m['negative_half_inverse_scale_squared']
        np.exp(distance, out=distance)
        correction = distance @ m['alpha']
        physical = np.c_[m['mass'] * gravity, np.cross(m['first'], gravity)] + m['bias']
        return physical + correction

    def compensate_rows(self, side, rows):
        """Use the binding-ordered N x 7 matrix already gathered by WristSource."""
        if self.backend == 'native':
            return self.native.compensate(self.native_models[side], rows['joints'], rows['raw_counts'])
        return self.compensate(side, rows['raw_counts'], rows['positions'])

    def compensate(self, side, raw_counts, positions):
        binding = self.bundle['sides'][side]
        q = np.column_stack([positions[name] for name in binding['joint_names']])
        if self.backend == 'native':
            return self.native.compensate(self.native_models[side], q, raw_counts)
        gravity = self.gravity[side].gravity(positions)
        raw = np.asarray(raw_counts, float) / binding['raw_units_per_N_Nm']
        if raw.shape != (len(q), 6) or not np.isfinite(raw).all():
            raise ValueError('Expected finite Nx6 raw counts')
        load = self.predict(side, gravity, q)
        return raw - load, raw, load
