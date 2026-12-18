"""Read a coherent state from the configured motion node. Never set its parameters."""
import time

from rcl_interfaces.msg import ParameterEvent, ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_parameter_events

from .contact import RUNNING, resolve_motion


class MotionWatch:
    def __init__(self, node, cfg, on_motion):
        self.node, self.cfg, self.on_motion = node, cfg, on_motion
        self.name = cfg['motion_node'].rstrip('/')
        if not self.name.startswith('/'):
            raise ValueError('motion_node must be an absolute ROS node name')
        self.keys = [RUNNING]
        for key in ('arm_parameter', 'mode_parameter'):
            if cfg[key]:
                self.keys.append(cfg[key])
        if len(set(self.keys)) != len(self.keys):
            raise ValueError('Motion parameter names must be distinct')
        self.client = node.create_client(GetParameters, self.name+'/get_parameters')
        self.pending = None
        self.until = 0.
        self.closed = False
        self.refreshing = False
        self.events = node.create_subscription(
            ParameterEvent, '/parameter_events', self._event, qos_profile_parameter_events)
        self.poll = node.create_timer(cfg['motion_poll_s'], self.query)
        self.query()

    def _cancel(self):
        if self.pending:
            self.client.remove_pending_request(self.pending)
            self.pending = None

    def _event(self, event):
        if self.closed or event.node != self.name:
            return
        changes = event.new_parameters + event.changed_parameters + event.deleted_parameters
        if not any(p.name in self.keys for p in changes):
            return
        # An in-flight read issued before this event may otherwise reopen a stopped task.
        self._cancel()
        # Suppress decisions until re-read, but do not discard an existing
        # unloaded reference solely because side/top has changed.
        self.refreshing = True
        if any(p.name == RUNNING and (p.value.type != ParameterType.PARAMETER_BOOL
                                      or not p.value.bool_value) for p in changes):
            self.on_motion(None)
        self.query()

    def query(self):
        if self.closed:
            return
        now = time.monotonic()
        if self.pending and now >= self.deadline:
            self._cancel()
        if not self.client.service_is_ready():
            self._cancel()
            self.until = 0.
            self.on_motion(None)
            return
        if self.pending:
            return
        self.deadline = now + self.cfg['motion_timeout_s']
        self.pending = self.client.call_async(GetParameters.Request(names=self.keys))
        self.pending.add_done_callback(self._read)

    def _read(self, future):
        if self.closed or self.pending is not future:
            return
        self.pending = None
        if future.cancelled() or future.exception() or time.monotonic() >= self.deadline:
            self.on_motion(None)
            return
        values = future.result().values
        if (len(values) != len(self.keys) or values[0].type != ParameterType.PARAMETER_BOOL
                or any(v.type != ParameterType.PARAMETER_STRING for v in values[1:])):
            self.node.get_logger().warning('Missing or mistyped Motion parameters: ' +
                                           ', '.join(self.keys), throttle_duration_sec=5.)
            self.on_motion(None)
            return
        data = {k:v.string_value for k,v in zip(self.keys[1:],values[1:])}
        motion = resolve_motion(values[0].bool_value,
                                data.get(self.cfg['arm_parameter'], self.cfg['arm']),
                                data.get(self.cfg['mode_parameter'], self.cfg['mode']))
        if values[0].bool_value and motion is None:
            self.node.get_logger().warning('Invalid arm or suction mode', throttle_duration_sec=5.)
        self.until = self.deadline
        self.refreshing = False
        self.on_motion(motion)

    def close(self):
        self.closed = True
        self.poll.cancel()
        self._cancel()
