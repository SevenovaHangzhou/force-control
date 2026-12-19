"""Single-threaded service callbacks. Stream lifetime is independent of DDS discovery."""
import time

from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool

from .leases import Leases
from .source import WristSource
from .stream import PublishClock
from .abcd import WristForceStaticTorque
from .strategies import ShortWindow


class StreamServices:
    def setup_stream(self, ttl_ms, pump_topic):
        from la77_wrench_interfaces.srv import ConfirmUnloaded, StreamLease
        self.leases = Leases(ttl_ms)
        self.active = set()
        self.started_ns = {}
        self.owner = {}
        self.poll_timer.cancel()
        self.acquisition = None
        if self.recovery is None:
            self.enable_acquisition()
        self.create_service(StreamLease, '~/renew', self.renew)
        self.create_service(StreamLease, '~/release', self.release)
        self.create_service(ConfirmUnloaded, '~/confirm_unloaded', self.confirm)
        if self.pump is not None:
            self.pump_sub = self.create_subscription(Bool, pump_topic, self.pump_feedback, 1)
        self.add_on_set_parameters_callback(self.change_rate)

    def enable_acquisition(self):
        from la77_wrench_interfaces.srv import AcquireStream
        self.acquisition = self.create_service(AcquireStream, '~/acquire', self.acquire)

    def pump_feedback(self, msg):
        self.pump.update(time.time_ns(), msg.data if self.count_publishers(self.pump_sub.topic_name) == 1 else None)

    def change_rate(self, params):
        for p in params:
            if p.name != 'publish_rate_hz':
                return SetParametersResult(successful=False, reason='Startup parameters only')
            try:
                PublishClock(p.value)
            except (ValueError, TypeError, OverflowError):
                return SetParametersResult(successful=False, reason='Use a finite nonnegative rate')
        if params:
            for pipe in self.pipelines.values():
                if pipe.clock.hz != params[-1].value:
                    pipe.clock = PublishClock(params[-1].value)
        return SetParametersResult(successful=True)

    def reconcile(self):
        wanted = {s for s in self.pipelines if self.leases.count(s)}
        changed = wanted != self.active
        for s, key in tuple(self.owner.items()):
            if key not in self.leases.entries:
                strategy = self.pipelines[s].strategy
                if isinstance(strategy, WristForceStaticTorque) and strategy.start is not None:
                    strategy.cancel('CONFIRMING_CLIENT_GONE')
                elif not strategy.ready:
                    strategy.reset('CONFIRMING_CLIENT_GONE')
                del self.owner[s]
        for s in wanted ^ self.active:
            self.started_ns[s] = time.time_ns()
            self.pipelines[s].reset()
            self.valid[s] = False
            self.latest_positions[s] = self.coverage_status[s] = None
        self.active = wanted
        if not wanted:
            self.poll_timer.cancel()
            self.previous_poll_ns = None
            if self.source is not None:
                self.source.close()
                self.source = None
        elif self.source is None:
            self.source = WristSource(self.compensator, **self.source_parameters)
            self.poll_timer.reset()
        if changed:
            self.publish_validity()

    def expire_leases(self):
        if self.leases.expire():
            self.reconcile()

    def acquire(self, request, response):
        self.expire_leases()
        if self.recovery and self.recovery.state != 'READY':
            response.reason = self.recovery.state
            return response
        if self.faulted:
            response.reason = self.last_error
            return response
        try:
            key = self.leases.acquire(request.client_id, request.side)
        except ValueError as exc:
            response.reason = str(exc)
            return response
        try:
            self.reconcile()
        except Exception as exc:
            self.leases.release(key)
            self.reconcile()
            response.reason = 'SOURCE_UNAVAILABLE: ' + str(exc)
            return response
        response.accepted, response.lease_id = True, key
        response.ttl_ms = self.leases.ttl_ms
        response.publish_rate_hz = self.get_parameter('publish_rate_hz').value
        response.strategy = next(iter(self.pipelines.values())).strategy.name
        response.reason = 'ACQUIRED'
        return response

    def renew(self, request, response):
        self.expire_leases()
        try:
            self.leases.renew(request.lease_id)
            response.accepted, response.reason = True, 'RENEWED'
            response.ttl_ms = self.leases.ttl_ms
        except ValueError as exc:
            response.reason = str(exc)
        return response

    def release(self, request, response):
        self.expire_leases()
        try:
            self.leases.release(request.lease_id)
            self.reconcile()
            response.accepted, response.reason = True, 'RELEASED'
        except ValueError as exc:
            response.reason = str(exc)
        return response

    def confirm(self, request, response):
        self.expire_leases()
        side = request.side
        lease = self.leases.entries.get(request.lease_id)
        if not lease or side not in lease.sides or not request.unloaded_and_static:
            response.reason = 'ACTIVE_SIDE_AND_UNLOADED_CONFIRMATION_REQUIRED'
            return response
        strategy = self.pipelines[side].strategy
        if not isinstance(strategy, (ShortWindow, WristForceStaticTorque)):
            response.reason = 'STRATEGY_HAS_NO_TARE'
        elif not strategy.begin(time.time_ns(), self.pump):
            response.reason = 'ALREADY_READY_OR_COLLECTING_OR_PUMP_UNKNOWN'
        else:
            self.owner[side] = request.lease_id
            response.accepted, response.reason = True, 'COLLECTING'
        return response
