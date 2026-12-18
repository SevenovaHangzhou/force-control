"""One-shot validation and coefficient packing. No ROS, live reads or file writes."""
import hashlib
import json
from pathlib import Path
import sys

from .abcd import METHODS
from .compensation import Compensator
from .coverage import TrainingSupport
from .processing import configure


def pack_side(model, training, side, pipe):
    binding = model.bundle['sides'][side]
    names = binding['joint_names']
    gravity = model.gravity[side]
    strategy, bank = pipe.strategy, pipe.bank
    physical = model.models[side]
    if len(set(names)) != 7 or set(gravity.names) - set(names) - {'updown'}:
        raise ValueError('Unsupported joint chain')
    result = dict(
        names=names, sensor=binding['sensor_name'], frame=binding['sensor_frame'],
        serial=str(binding['sensor_serial']), ring=int(binding['ring_position']),
        tool=binding.get('tool_version', ''), kind=binding['model']['kind'],
        mass=physical['mass'], units=pipe.units, lift='updown' in gravity.names,
        rotations=[[names.index(name), origin.ravel(), outer.ravel(), skew.ravel()]
                   for name, origin, outer, skew in gravity.rotations],
        final=gravity.final_rotation.ravel())
    name = strategy.name
    if name == 'profile':
        result['static'] = dict(mass=physical['mass'], first=physical['first'],
                                bias=physical['bias'], anchors=physical['anchors'],
                                alpha=physical['alpha'], factor=physical['negative_half_inverse_scale_squared'])
        result['support'] = training.sides[side]
    elif name in METHODS:
        if strategy.static is not None:
            fit = strategy.static
            if fit.kind == 'harmonic':
                # Fold normalization into the intercept and feature weights.
                weights = fit.coef / fit.scale[:, None]
                weights[0] -= fit.mean @ weights
                result['harmonic'] = weights
            else:
                result['static'] = {k: getattr(fit, k) for k in
                                    ('mass', 'first', 'bias', 'anchors', 'alpha', 'factor')}
        if name in ('C', 'D'):
            weights = strategy.coef.copy()
            weights[:3] *= 9.80665 / strategy.scale
            result['wrist'] = weights
        if name != 'A' and not result['lift']:
            raise ValueError('Missing reference lift')
    result['limits'] = {k: getattr(strategy, k) for k in
                        ('duration', 'step', 'gap', 'speed', 'span', 'frames', 'radius', 'max_std')
                        if hasattr(strategy, k)}
    if bank:
        # The validated filter must run at the physical wrist rate, not the ring rate.
        if bank.period != 2_000_000:
            raise ValueError('LA77 notch requires sample_hz=500')
        result['notch'] = dict(coefficients=bank.coefficients, step=bank.step, period=bank.period,
                               jitter=bank.jitter, frequencies=str(bank.frequencies_hz))
    return result


def prepare(bundle, model_path, runtime, coverage, stream):
    model = Compensator(bundle, model_path, runtime, backend='numpy')
    training = TrainingSupport(coverage, model, bundle)
    pipes, pump, topic = configure(model, stream, 0.)
    if set(pipes) != {'left', 'right'}:
        raise ValueError('Expected two wrists')
    strategy = pipes['left'].strategy
    return dict(strategy=strategy.name, pump_topic=topic or '', timeout=pump.timeout if pump else 0,
                runtime=hashlib.sha256(Path(runtime).read_text().strip().encode()).hexdigest(),
                calibration=getattr(strategy, 'version', model.bundle.get('assembly_id', '')),
                session=str(model.bundle.get('session_zero', {}).get('window_last_ns', '')),
                sides=[pack_side(model, training, side, pipes[side]) for side in ('left', 'right')])


if __name__ == '__main__':
    json.dump(prepare(*sys.argv[1:]), sys.stdout, allow_nan=False, default=lambda x: x.tolist())
