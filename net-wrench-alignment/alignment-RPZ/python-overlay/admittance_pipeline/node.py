"""Bounded, exact-stamp pairing of validated net wrench and recorder joint data."""
from collections import OrderedDict
from dataclasses import asdict
import json

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from control_msgs.msg import DynamicJointState
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import String, Bool
from .net_input import ROOT, DIAG, qualify, check_graph, check_wrench, TTL_NS
from std_srvs.srv import Trigger, SetBool
from admittance_trial_interfaces.msg import CartesianSuggestion

from .configuration import load
from .core import model_digest


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def bounded_put(buffer, key, value, capacity):
    buffer[key] = value
    while len(buffer) > capacity:
        buffer.popitem(last=False)


class AdmittanceNode(Node):
    def __init__(self, **kwargs):
        super().__init__('admittance_pipeline', **kwargs)
        self.config, self.cores = load(self.declare_parameter('config', '').value)
        admission = self.config.get('admission', {})
        self.static_rpz_closed_loop = admission.get(
            'static_rpz_closed_loop', admission.get('allow_static_only_for_test', False))
        if type(self.static_rpz_closed_loop) is not bool:
            raise ValueError('admission.static_rpz_closed_loop must be boolean')
        self.capacity = int(self.config['pairing_capacity'])
        if not 2 <= self.capacity <= 256:
            raise ValueError('PAIRING_CAPACITY_MUST_BE_2_TO_256')
        self.raw = OrderedDict()
        self.pending = {s: OrderedDict() for s in self.cores}
        self.quality = {}
        self.r6_flags = {}
        self.last_source = {}
        self.model_ok = False
        switch = self.config.get('input_switch', {})
        self.switch_managed = bool(switch)
        self.input_enabled = switch.get('enabled_on_start', True)
        if type(self.input_enabled) is not bool:
            raise ValueError('INPUT_SWITCH_ENABLED_MUST_BE_BOOLEAN')
        self.switch_generation = 0
        self.switch_reason = 'STARTUP'
        self.net_seen = {}
        self.net_received = {s: 0 for s in self.cores}
        self.computed = {s: 0 for s in self.cores}
        self.publish_timing = {s: {"max_age_ms": 0., "max_compute_ms": 0., "expired": 0} for s in self.cores}
        self.last_reason = {}
        self.outputs = {}
        self._subs = []
        qos = QoSProfile(depth=self.capacity, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.status = self.create_publisher(String, '~/status', 10)
        self.input_state = self.create_publisher(String, switch.get('state_topic', '~/input_state'),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self._subs.append(self.create_subscription(DynamicJointState, self.config['feedback_topic'], self.on_raw, qos))
        model_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self._subs.append(self.create_subscription(String, self.config['model_topic'], self.on_model, model_qos))
        for side in self.cores:
            self.outputs[side] = self.create_publisher(CartesianSuggestion, '~/'+side+'/suggestion', 1)
            topics = self.config['inputs'][side]
            prefix = ROOT + '/' + side
            if topics['net_wrench'] != prefix+'/external_wrench' or topics['diagnostics'] != DIAG:
                raise ValueError('R6_TOPICS_REQUIRED')
            for flag in ('source_valid', 'coverage_supported'):
                self._subs.append(self.create_subscription(Bool, prefix+'/'+flag,
                    lambda msg, s=side, f=flag: self.on_flag(s, f, msg), 1))
            self._subs.append(self.create_subscription(WrenchStamped, topics['net_wrench'],
                lambda msg, s=side: self.on_wrench(s, msg), qos))
            self._subs.append(self.create_subscription(DiagnosticArray, topics['diagnostics'],
                lambda msg, s=side: self.on_quality(s, msg), 1))
        self.create_service(Trigger, '~/reset', self.on_reset)
        self.create_service(SetBool, '~/set_input_enabled', self.on_input_switch)
        self.publish_input_state()
        self.create_timer(self.config['status_period_s'], self.expire)

    def publish_input_state(self):
        self.input_state.publish(String(data=json.dumps({
            'enabled': self.input_enabled, 'generation': self.switch_generation,
            'reason': self.switch_reason, 'stamp_ns': self.get_clock().now().nanoseconds,
            'source_sessions': {s: c.session for s, c in self.cores.items()}})))

    def close_input(self, reason):
        self.input_enabled = False
        self.switch_generation += 1
        self.switch_reason = reason
        self.raw.clear()
        self.last_source.clear()
        for side, core in self.cores.items():
            core.reset()
            self.pending[side].clear()
            self.last_reason[side] = reason
            self.outputs[side].publish(CartesianSuggestion(arm=side, session_id=core.session,
                valid=False, reason=reason))
        self.publish_input_state()

    def on_input_switch(self, request, response):
        if not request.data:
            self.close_input('INPUT_DISABLED')
            response.success, response.message = True, 'INPUT_DISABLED; downstream stop confirmation is separate'
            return response
        now = self.get_clock().now().nanoseconds
        if not self.model_ok:
            response.success, response.message = False, 'RUNTIME_MODEL_NOT_READY'
            return response
        for side, core in self.cores.items():
            quality = self.quality.get(side)
            if not (self.ready_r6(side, now) and quality and quality[1] and 0 <= now-quality[0] <= self.config['quality_timeout_s']*1e9
                    and side in self.net_seen and 0 <= now-self.net_seen[side] <= core.age*1e9):
                response.success, response.message = False, 'FRESH_QUALIFIED_NET_INPUT_REQUIRED:' + side
                return response
        if not self.input_enabled:
            self.raw.clear()
            self.last_source.clear()
            for side, core in self.cores.items():
                core.reset()
                self.pending[side].clear()
                self.last_reason[side] = 'WAITING_FOR_FRESH_PAIR'
            self.switch_generation += 1
            self.input_enabled = True
            self.switch_reason = 'USER_ENABLED'
            self.publish_input_state()
        response.success, response.message = True, 'INPUT_ENABLED; continuous execution arms on fresh suggestion'
        return response

    def invalidate(self, side, reason):
        if self.switch_managed and self.input_enabled:
            self.close_input(reason)
        if self.last_reason.get(side) != reason:
            self.cores[side].reset()
            self.pending[side].clear()
            msg = CartesianSuggestion(arm=side, session_id=self.cores[side].session,
                                      valid=False, reason=reason)
            self.outputs[side].publish(msg)
            self.last_reason[side] = reason
        self.status.publish(String(data=json.dumps({'arm': side, 'valid': False, 'reason': reason})))

    def on_model(self, msg):
        self.model_ok = all(c.model_id == model_digest(msg.data) for c in self.cores.values())
        if not self.model_ok:
            for side in self.cores:
                self.invalidate(side, 'RUNTIME_MODEL_MISMATCH')

    def on_flag(self, side, flag, msg):
        self.r6_flags[side, flag] = (msg.data, self.get_clock().now().nanoseconds)
        # Static RPZ admission treats coverage as an advisory diagnostic.  Source
        # validity remains hard, while pose/coverage and dynamic qualification are
        # deliberately outside this low-speed seating gate.
        hard_flag = flag == 'source_valid' or not self.static_rpz_closed_loop
        if not msg.data and self.input_enabled and hard_flag:
            self.invalidate(side, 'R6_' + flag.upper())

    def ready_r6(self, side, now):
        q = self.quality.get(side)
        required_flags = ('source_valid',) if self.static_rpz_closed_loop else ('source_valid', 'coverage_supported')
        return bool(q and q[1] and 0 <= now-q[0] <= self.config['quality_timeout_s']*1e9
                    and 0 <= now-q[2][0] < TTL_NS
                    and all(ok and 0 <= now-t <= 350_000_000 for ok,t in
                            (self.r6_flags.get((side,f), (False,0))
                             for f in required_flags)))

    def on_quality(self, side, msg):
        try:
            check_graph(self, side)
            core = self.cores[side]
            identity = qualify(side, msg, self.get_clock().now().nanoseconds,
                               core.model_id, core.cfg['calibration_id'],
                               static_rpz_closed_loop=self.static_rpz_closed_loop)
            old = self.quality.get(side)
            if old is not None and old[2] != identity:
                self.net_seen.pop(side, None)
                self.invalidate(side, 'COMPENSATION_SESSION_CHANGED')
            self.quality[side] = (ns(msg.header.stamp), True, identity)
        except (ValueError, KeyError, TypeError):
            self.quality.pop(side, None)
            self.invalidate(side, 'BAD_COMPENSATION_DIAGNOSTICS')

    def on_raw(self, msg):
        try:
            if len(msg.joint_names) != len(msg.interface_values) or len(set(msg.joint_names)) != len(msg.joint_names):
                raise ValueError('MALFORMED_FEEDBACK')
            rows = {}
            for name, row in zip(msg.joint_names, msg.interface_values):
                if (len(row.interface_names) != len(row.values)
                        or len(set(row.interface_names)) != len(row.interface_names)):
                    raise ValueError('MALFORMED_INTERFACES')
                rows[name] = dict(zip(row.interface_names, row.values))
            stamp = ns(msg.header.stamp)
            bounded_put(self.raw, stamp, rows, self.capacity)
            for side in self.cores:
                self.pair(side, stamp)
        except ValueError as exc:
            for side in self.cores:
                self.invalidate(side, str(exc))

    def on_wrench(self, side, msg):
        try:
            stamp = check_wrench(side, msg, self.get_clock().now().nanoseconds)
        except ValueError:
            self.net_seen.pop(side, None)
            self.invalidate(side, 'INVALID_R6_SAMPLE')
            return
        self.net_seen[side] = stamp
        self.net_received[side] += 1
        if not self.input_enabled:
            return
        bounded_put(self.pending[side], stamp, msg, self.capacity)
        self.pair(side, stamp)

    def pair(self, side, stamp):
        if not self.input_enabled or stamp not in self.raw or stamp not in self.pending[side]:
            return
        msg = self.pending[side].pop(stamp)
        core = self.cores[side]
        now = self.get_clock().now().nanoseconds
        quality = self.quality.get(side)
        if not (self.ready_r6(side, now) and self.model_ok and quality and quality[1]
                and 0 <= now-quality[0] <= self.config['quality_timeout_s'] * 1e9):
            self.invalidate(side, 'INPUT_QUALIFICATION_MISSING')
            return
        try:
            rows = self.raw[stamp]
            q = [rows[n]['position'] for n in core.chain.names]
            raw_counter = rows[self.config['inputs'][side]['sensor_name']]['sample_counter_raw']
            if not np.isfinite(raw_counter) or int(raw_counter) != raw_counter:
                raise ValueError('INVALID_SAMPLE_COUNTER')
            f, t = msg.wrench.force, msg.wrench.torque
            result = core.step(wrench=[f.x, f.y, f.z, t.x, t.y, t.z], q=q, stamp_ns=stamp,
                counter=int(raw_counter), now_ns=now, frame_id=msg.header.frame_id)
            self.outputs[side].publish(CartesianSuggestion(**asdict(result)))
            self.computed[side] += 1
            self.last_source[side] = stamp
            self.last_reason[side] = 'VALID'
        except (ValueError, KeyError, RuntimeError) as exc:
            reason = str(exc)
            if reason in ('PRIMING', 'DUPLICATE_SAMPLE'):
                return
            self.invalidate(side, reason)

    def expire(self):
        now = self.get_clock().now().nanoseconds
        for side, core in self.cores.items():
            stamp = self.last_source.get(side)
            if stamp is not None and not 0 <= now-stamp <= core.age * 1e9:
                self.invalidate(side, 'SOURCE_TIMEOUT')
        if self.switch_managed and self.input_enabled:
            for side in self.cores:
                quality = self.quality.get(side)
                if not self.ready_r6(side, now) or not quality or not 0 <= now-quality[0] <= self.config['quality_timeout_s']*1e9:
                    self.close_input('COMPENSATION_QUALITY_TIMEOUT')
                    break
        self.status.publish(String(data=json.dumps({'states': self.last_reason, 'model_ok': self.model_ok,
            'publish_timing': self.publish_timing,
            'input_enabled': self.input_enabled, 'switch_generation': self.switch_generation,
            'net_received': self.net_received, 'computed': self.computed})))
        self.publish_input_state()

    def on_reset(self, _, response):
        if self.switch_managed:
            self.close_input('EXPLICIT_RESET')
            response.success, response.message = True, 'Computation reset; input remains disabled'
            return response
        for side in self.cores:
            self.last_reason.pop(side, None)
            self.invalidate(side, 'EXPLICIT_RESET')
        self.raw.clear()
        self.last_source.clear()
        response.success, response.message = True, 'Computation reset; execution is not restarted'
        return response


def main(args=None):
    import signal
    import threading
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    shutdown = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: shutdown.set())
    node = None
    try:
        node = AdmittanceNode()
        while not shutdown.is_set():
            rclpy.spin_once(node, timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
