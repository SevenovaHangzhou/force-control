"""One-shot validation, optional startup zero and coefficient packing. No file writes."""
import hashlib
import json
from pathlib import Path
import sys

from .abcd import WristForceStaticTorque
from .compensation import Compensator
from .coverage import TrainingSupport
from .processing import configure


def pack_side(model, training, side, pipe, session_torque=False):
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
    elif name == WristForceStaticTorque.name:
        fit = strategy.static
        if session_torque:
            # Only the torque branch uses the A10 physical fit directly. The
            # force branch also needs an independent check against that fit.
            result['support'] = training.sides[side]
            # The native mixed pipeline adds first_moment x gravity to this 3-axis bias.
            # No pose regression and no second subtraction of the original absolute torque.
            if binding["model"]["kind"] != "physical" or binding["tool_version"] != "A10":
                raise ValueError("Session torque requires physical A10")
            result["static"] = dict(first=physical["first"], bias=physical["bias"][3:],
                                    anchors=[], alpha=[], factor=-0.5)
        elif fit.kind == 'harmonic':
            # Fold normalization into the intercept and feature weights.
            weights = fit.coef / fit.scale[:, None]
            weights[0] -= fit.mean @ weights
            result['harmonic'] = weights
        else:
            result['static'] = {k: getattr(fit, k) for k in
                                ('first', 'bias', 'anchors', 'alpha', 'factor')}
        weights = strategy.coef.copy()
        weights[:3] *= 9.80665 / strategy.scale
        result['wrist'] = weights
        if not result['lift']:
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


def prepare(bundle, model_path, runtime, coverage, stream, directory=None, domain=None,
            slaves=None, age_ns=None, phase=None, cancelled=lambda: False):
    model = Compensator(bundle, model_path, runtime, backend='numpy')
    runtime_digest = hashlib.sha256(Path(runtime).read_text().strip().encode()).hexdigest()
    training = TrainingSupport(coverage, model, bundle)
    pipes, pump, topic = configure(model, stream, 0.)
    if set(pipes) != {'left', 'right'}:
        raise ValueError('Expected two wrists')
    strategy = pipes['left'].strategy
    source, template_id = None, ''
    if directory is not None:
        from .startup_zero import initialize, review_limits
        if strategy.name not in ('profile', WristForceStaticTorque.name):
            raise ValueError('startup_zero supports profile or D')
        limits = [review_limits(model, Path(bundle).parent, side) for side in ('left', 'right')]
        digest = hashlib.sha256(json.dumps(limits, sort_keys=True).encode())
        for path in (bundle, runtime, coverage, stream):
            if path:
                digest.update(hashlib.sha256(Path(path).read_bytes()).digest())
        template_id = digest.hexdigest()
        if phase != 'validate':
            source = initialize(model, bundle, dict(directory=directory, domain=int(domain),
                                expected_slaves=int(slaves), age_s=int(age_ns)*1e-9), cancelled,
                                None if strategy.name == 'profile' else
                                {side: pipes[side].strategy for side in ('left', 'right')})
    session_torque = directory is not None and strategy.name == WristForceStaticTorque.name
    # A template on disk cannot supply proof of this writer's review.
    startup_bias = model.bundle.get('startup_force_bias', {}) if session_torque and source else {}
    if session_torque and phase != 'validate' and set(startup_bias) != {'left','right'}:
        raise ValueError("Missing new dual A10 force reference")
    label = 'D-A10-physical-v1' if session_torque else getattr(strategy, 'version', model.bundle.get('assembly_id', ''))
    sides = []
    for i, side in enumerate(('left', 'right')):
        row = pack_side(model, training, side, pipes[side], session_torque)
        row.update(reference=startup_bias.get(side, []), startup_reference=side in startup_bias)
        if session_torque and source:
            row['physical_force_bias'] = model.models[side]['bias'][:3]
            row['force_limit_N'] = limits[i]['force_N']
        sides.append(row)
    return dict(startup_source=source, template_id=template_id,
                strategy=strategy.name, pump_topic=topic or '', timeout=pump.timeout if pump else 0,
                runtime=runtime_digest,
                calibration=model.bundle.get('assembly_id', ''), algorithm_id=label,
                session=str(model.bundle.get('session_zero', {}).get('window_last_ns', '')),
                sides=sides)


if __name__ == '__main__':
    json.dump(prepare(*sys.argv[1:]), sys.stdout, allow_nan=False, default=lambda x: x.tolist())
