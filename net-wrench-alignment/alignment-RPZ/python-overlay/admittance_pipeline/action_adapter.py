"""Explicit one-shot conversion to the unchanged r2 Action. Never a servo loop."""
import json
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from robot_cartesian_interfaces.action import MoveCartesian
from admittance_trial_interfaces.msg import CartesianSuggestion
from admittance_trial_interfaces.srv import StartStream
from std_srvs.srv import Trigger
from std_msgs.msg import String

from .configuration import load
from .contracts import from_message, validate, finite_goal


class ActionAdapter(Node):
    def __init__(self, **kwargs):
        super().__init__('admittance_finite_adapter', **kwargs)
        self.config, self.cores = load(self.declare_parameter('config', '').value)
        self.latest = {}
        self.pending = self.goal_handle = self.active = None
        self.cancel_requested = False
        self.blocked = False
        self.status = self.create_publisher(String, '~/status', 10)
        self.client = ActionClient(self, MoveCartesian, self.config['finite']['action'])
        self.subs = [self.create_subscription(CartesianSuggestion, self.config['suggestion_topics'][s],
            lambda m, side=s: self.receive(side, m), 1) for s in self.cores]
        self.create_service(StartStream, '~/submit_once', self.submit)
        self.create_service(Trigger, '~/stop', self.stop)
        self.create_timer(self.config['status_period_s'], self.check)

    def receive(self, side, msg):
        try:
            r = validate(from_message(msg), self.cores[side], self.get_clock().now().nanoseconds)
            old = self.latest.get(side)
            if old and old.session_id == r.session_id and r.sequence <= old.sequence:
                raise ValueError('REPLAY')
            self.latest[side] = r
        except Exception:
            self.latest.pop(side, None)
            if self.active and self.active.arm == side:
                self.request_cancel()

    def submit(self, request, response):
        try:
            if not self.config['finite']['enabled']:
                raise ValueError('FINITE_EXECUTION_DISABLED')
            if self.active or self.blocked:
                raise ValueError('BUSY_OR_STOP_UNCONFIRMED')
            r = self.latest[request.arm]
            if r.session_id != request.source_session_id:
                raise ValueError('SESSION_MISMATCH')
            cfg = self.config['finite']
            target = finite_goal(r, self.cores[r.arm], self.get_clock().now().nanoseconds,
                                 cfg['linear_speed_cap_mps'], cfg['angular_speed_cap_degps'])
            if target is None:
                response.accepted, response.reason = True, 'NO_OP_NOT_SENT'
                return response
            if not self.client.server_is_ready():
                raise ValueError('ACTION_UNAVAILABLE')
            self.active, self.cancel_requested = r, False
            self.pending = self.client.send_goal_async(MoveCartesian.Goal(**vars(target)))
            self.pending.add_done_callback(self.accepted)
            response.accepted, response.reason = True, 'REQUEST_SENT_NOT_EXECUTION_CONFIRMATION'
        except Exception as exc:
            response.accepted, response.reason = False, str(exc)
        return response

    def accepted(self, future):
        try:
            self.goal_handle = future.result()
            self.pending = None
            if not self.goal_handle.accepted:
                self.active = self.goal_handle = None
                self.status.publish(String(data='{"stage":"rejected"}'))
                return
            if self.cancel_requested:
                self.goal_handle.cancel_goal_async()
            self.goal_handle.get_result_async().add_done_callback(self.finished)
        except Exception as exc:
            self.blocked = True
            self.status.publish(String(data=json.dumps({'stage': 'unconfirmed', 'reason': str(exc)})))

    def finished(self, future):
        try:
            result = future.result().result
            self.blocked = not result.stopped
            self.status.publish(String(data=json.dumps({'success': result.success, 'stopped': result.stopped,
                'error_code': result.error_code, 'message': result.message})))
            self.active = self.goal_handle = None
        except Exception as exc:
            self.blocked = True
            self.status.publish(String(data=json.dumps({'stage': 'unconfirmed', 'reason': str(exc)})))

    def request_cancel(self):
        self.cancel_requested = True
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()

    def check(self):
        if self.active:
            try:
                current = self.latest[self.active.arm]
                validate(current, self.cores[current.arm], self.get_clock().now().nanoseconds)
                if current.session_id != self.active.session_id:
                    raise ValueError('SESSION_CHANGED')
            except Exception:
                self.request_cancel()

    def stop(self, _, response):
        response.success = self.active is not None
        self.request_cancel()
        response.message = 'Cancel requested; terminal Action result is authoritative'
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
        node = ActionAdapter()
        while not shutdown.is_set():
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.request_cancel()
            # Allow an outstanding goal acceptance/cancel/result to be processed.
            import time
            deadline = time.monotonic() + node.config['stream']['stop_timeout_s']
            while node.active and rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
