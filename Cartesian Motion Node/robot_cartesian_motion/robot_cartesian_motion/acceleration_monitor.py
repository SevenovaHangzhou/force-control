"""Observer for the Cartesian node. No sender or motion-authority access."""
import math
import time

import numpy as np

from .cartesian.arm_layout import model_chains
from .cartesian.envelope import directional_reserves, serial_bias
from .cartesian.errors import JogError
from .cartesian.real_source import PLANNING_SCALE


class PlanTrace:
    """Publish immutable references to finished splines, never a mutable IK state."""
    def __init__(self):
        self.state = (None, {})

    @property
    def active(self):
        return self.state[0]

    def begin(self, origin, sources, cancelled):
        # One assignment keeps the two planner threads and the diagnostic
        # timer from observing a new plan paired with the previous origin.
        plans = {**self.state[1], **{side: source.info for side, source in sources.items()}}
        self.state = ((origin, sources, cancelled), plans)

    def record_window(self, *, elapsed_ms, compute_ms, lead_ms, required_ms):
        """Keep per-goal aggregates. Do not mutate an observer's snapshot."""
        active, plans = self.state
        if active is None:
            return
        updated = plans.copy()
        for side in active[1]:
            prior = plans[side].get('rolling', {})
            timing = {
                'count': prior.get('count', 0) + 1,
                'first_send_ms': prior.get('first_send_ms', elapsed_ms),
                'max_compute_ms': max(prior.get('max_compute_ms', 0.), compute_ms),
                'min_lead_ms': min(prior.get('min_lead_ms', lead_ms), lead_ms),
                'required_ms': required_ms,
            }
            updated[side] = {**plans[side], 'rolling': timing}
        self.state = (active, updated)

    def end(self):
        self.state = (None, self.state[1])


def reference_at(chain, source, elapsed):
    if source is None or not 0 < elapsed < source.end_ns:
        return np.zeros(6)
    knot = source.at(elapsed)
    _, jac = chain.fk_jacobian(knot.q[source.indices])
    return jac @ knot.a[source.indices] + serial_bias(jac, knot.v[source.indices])


class ObservationSummary:
    """Accumulate per-goal minima in the diagnostic timer, off the sender path."""
    def __init__(self):
        self.origin = None
        self.rows = {}

    def update(self, data):
        origin = data.get('origin_ns')
        completed = None
        if origin is not None and origin != self.origin:
            # Two consecutive goals can fit between polls with no idle sample.
            completed = self.rows or None
            self.origin = origin
            plans = data['plans']
            self.rows = {side: {'limiter': plans[side]['limiter'], 'duration_s': plans[side]['duration_s'],
                                'samples': 0, 'unavailable': 0}
                         for side in data.get('planned_arms', ())}
        if not data.get('planned_arms'):
            # The final send can fall between the last active tick and idle.
            for side, row in self.rows.items():
                plan = data.get('plans', {}).get(side, {})
                if 'rolling' in plan:
                    row['rolling'] = plan['rolling']
            self.origin = None
            rows, self.rows = self.rows, {}
            return rows
        for side, row in self.rows.items():
            row['max_snapshot_ms'] = max(row.get('max_snapshot_ms', 0.), data.get('snapshot_ms', 0.))
            if 'rolling' in data['plans'][side]:
                row['rolling'] = data['plans'][side]['rolling']
            arm = data['arms'].get(side, {})
            axes = arm.get('axes')
            if not axes:
                row['unavailable'] += 1
                row['last_reason'] = arm.get('reason') or data.get('reason')
                continue
            if data['stamp_ns'] < origin:
                continue
            row['samples'] += 1
            row['min_sigma'] = min(row.get('min_sigma', arm['sigma_min']), arm['sigma_min'])
            for key, candidates in [('linear_mps2', axes[:3]), ('angular_rad_s2', axes[3:])]:
                tight = min(candidates, key=lambda x: x['symmetric'])
                if key not in row or tight['symmetric'] < row[key]['symmetric']:
                    row[key] = tight
        return completed


class AccelerationMonitor:
    def __init__(self, console, bridge, settings, limits, trace):
        self.console, self.bridge = console, bridge
        self.settings, self.limits, self.trace = settings, limits, trace
        self.model = self.chains = None

    def snapshot(self, ros_now_ns=None, *, busy=False, blocked=False):
        started = time.perf_counter_ns()
        sample = self._read(ros_now_ns, busy, blocked)
        sample['snapshot_ms'] = round((time.perf_counter_ns() - started) / 1e6, 3)
        return sample

    def _read(self, ros_now_ns, busy, blocked):
        c, b = self.console, self.bridge
        with c._lock:
            state = c.robot
            stamp = state.feedback_stamp_ns
            positions, velocities = state.positions, state.velocities
            received, velocity_error = state.feedback_at, state.velocity_error
            model, error = c.model, c.error
            params, updated = b.rolling_parameters, b.rolling_parameters_at
            bound = c.bound_parameters
        now = time.monotonic()
        active, plans = self.trace.state
        data = {'shadow': True, 'stamp_ns': stamp, 'arms': {}, 'plans': plans,
                'frame': self.settings['base_frame'], 'planning_scale': PLANNING_SCALE,
                'linear_limit_mps2': self.limits.max_linear_acceleration_mps2,
                'angular_limit_deg_s2': self.limits.max_angular_acceleration_deg_s2}
        if active:
            data.update(planned_arms=list(active[1]), origin_ns=active[0])
        if blocked or (active and active[2].is_set()):
            return dict(data, reason='停车或停车确认中，暂停参考轨迹估算')
        if busy and not active:
            return dict(data, reason='规划或收尾中，等待参考轨迹')
        if error or model is None or not params or params != bound:
            return dict(data, reason=error or '等待运行模型及一致的 Rolling 参数')
        data['model_hash'] = model.source_sha256
        if now - min(updated, b.model_at) > 2.5:
            return dict(data, reason='模型或 Rolling 参数反馈过期')
        if velocity_error:
            return dict(data, reason=velocity_error)
        # Read the ROS clock after copying the sample so that a concurrent
        # subscription callback cannot make a fresh stamp appear in the future.
        if ros_now_ns is None:
            ros_now_ns = b.get_clock().now().nanoseconds
        age = (ros_now_ns - stamp) / 1e9
        if age < 0 or max(age, now - received) > c.config.max_feedback_age:
            return dict(data, reason='关节反馈已过期或时钟不同步')
        data['feedback_age_ms'] = round(1000 * max(age, now - received), 2)
        if model is not self.model:
            self.chains = model_chains(model.source_xml, self.settings)
            self.model = model
        names, values = params['joints'], params['joint_acceleration_limits']
        if len(names) != len(set(names)) or len(names) != len(values):
            return dict(data, reason='Rolling 关节名称和加速度限值不匹配')
        limits = dict(zip(names, values))
        origin, sources = active[:2] if active else (0, {})
        for side, chain in self.chains.items():
            metrics = {}
            try:
                q = np.array([positions[n] for n in chain.names])
                dq = np.array([velocities[n] for n in chain.names])
                budget = PLANNING_SCALE * np.array([limits[n] for n in chain.names])
                if not np.isfinite(dq).all():
                    raise JogError('velocity_invalid', '关节速度反馈非有限值')
                _, jac = chain.fk_jacobian(q)
                reference = reference_at(chain, sources.get(side), stamp - origin)
                axes = directional_reserves(jac, serial_bias(jac, dq), budget, reference, chain.names,
                                            metrics=metrics)
                data['arms'][side] = {
                    **metrics, 'axes': axes, 'tracking': side in sources and stamp >= origin,
                    'linear_reference_mps2': float(np.linalg.norm(reference[:3])),
                    'angular_reference_deg_s2': math.degrees(np.linalg.norm(reference[3:])),
                }
            except KeyError as exc:
                data['arms'][side] = {'reason': f'缺少关节反馈或限值 {exc.args[0]}'}
            except (JogError, np.linalg.LinAlgError) as exc:
                data['arms'][side] = {**metrics, 'reason': str(exc),
                                      'error_code': getattr(exc, 'code', 'envelope_invalid')}
        return data
