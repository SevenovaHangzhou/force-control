#!/usr/bin/env python3
"""RPZ velocity-to-stream adapter; startup disabled, no Rolling publisher.

Join RPZ status, qualified net wrench and measured joints by the exact source
stamp. Reuse the existing identity, input-switch and downstream stop contracts.
"""
from collections import OrderedDict
import time
from pathlib import Path
import json,signal,threading
import numpy as np
import yaml
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from diagnostic_msgs.msg import DiagnosticArray
from control_msgs.msg import DynamicJointState
from rclpy.qos import QoSProfile,ReliabilityPolicy
from admittance_trial_interfaces.msg import CartesianSuggestion
from admittance_pipeline.net_input import check_profile
from admittance_pipeline.node import AdmittanceNode,bounded_put,ns
from rpz_stream_math import demand,project
from check_rpz_arm_policy import pressure_axis


class RPZBridge(AdmittanceNode):
    def __init__(self,**kwargs):
        self.commands=OrderedDict();self.bound_rpz=None;self.last_rpz=None;self.raw_subscription=None
        super().__init__(**kwargs)
        if len(self.cores) != 1 or next(iter(self.cores)) not in ('left', 'right'):
            raise ValueError('RPZ bridge requires exactly one arm')
        self.side = next(iter(self.cores))
        for sub in list(self._subs):
            if sub.topic_name==self.config['feedback_topic']:
                self.destroy_subscription(sub);self._subs.remove(sub)
                break
        self.rpz=yaml.safe_load(Path(self.declare_parameter('rpz_config','').value).read_text())['/**']['ros__parameters']
        check_profile(self.side, self.rpz)
        pressure_axis(self.rpz)
        if not 0 < self.cores[self.side].age*1000 <= self.rpz['command_ttl_ms']:
            raise ValueError('RPZ_TTL_MISMATCH')
        if not self.switch_managed or self.input_enabled:
            raise ValueError('Adapter must start disabled')
        self.rpz_node = self.declare_parameter('rpz_node', '/rpz/right/alignment').value.rstrip('/')
        self.dual_hold = self.declare_parameter('dual_hold', False).value
        self._subs.append(self.create_subscription(DiagnosticArray, self.rpz_node + '/status', self.on_rpz, 10))

    def close_input(self,reason):
        self.commands.clear();self.bound_rpz=None
        if self.raw_subscription is not None:
            sub=self.raw_subscription;self.raw_subscription=None
            self.destroy_subscription(sub)
        super().close_input(reason)

    def on_input_switch(self,request,response):
        if request.data:
            try:
                if self.last_rpz is None:raise ValueError('NO_RPZ_INPUT')
                demand(self.last_rpz,self.get_clock().now().nanoseconds,self.rpz,dual_hold=self.dual_hold)
            except (ValueError,KeyError) as exc:
                response.success=False;response.message=str(exc);return response
        response=super().on_input_switch(request,response)
        if response.success and self.input_enabled and self.raw_subscription is None:
            self.raw_subscription=self.create_subscription(DynamicJointState,self.config['feedback_topic'],
                self.on_raw,QoSProfile(depth=self.capacity,reliability=ReliabilityPolicy.BEST_EFFORT))
        return response

    def on_rpz(self,msg):
        now=self.get_clock().now().nanoseconds
        try:
            status,=msg.status
            if status.name != self.rpz_node + '/alignment':raise ValueError('UNEXPECTED_RPZ_NODE')
            if not 0<=now-ns(msg.header.stamp)<self.rpz['command_ttl_ms']*1e6:raise ValueError('RPZ_STATUS_EXPIRED')
            values={v.key:v.value for v in status.values};self.last_rpz=values
            if not self.input_enabled:return
            if values.get('bias_owner') != 'r6':
                raise ValueError('R6_BIAS_OWNER_REQUIRED')
            if (not self.dual_hold and values['phase'] == 'ALIGNED_CANDIDATE' and
                    values['reason'] == 'STABLE_FORCE_OUTPUT_STOPPED' and
                    int(values['session']) == self.bound_rpz):
                self.get_logger().info('Stable 15.3 N reached; closing RPZ input and requesting stream stop')
                self.close_input('INPUT_DISABLED')
                return
            # No new result in this timer cycle. Existing target retains its own expiry.
            if values['reason']=='WAIT_NEW_SAMPLE':return
            if self.dual_hold and values['phase'] == 'FAULT':
                raise ValueError(values['reason'] or 'RPZ_FAULT')
            stamp,session,_,_=demand(values,now,self.rpz,dual_hold=self.dual_hold)
            if self.bound_rpz is None:self.bound_rpz=session
            if self.bound_rpz!=session:raise ValueError('RPZ_SESSION_CHANGED')
            if stamp<=self.last_source.get(self.side,0):return
            bounded_put(self.commands,stamp,values,self.capacity)
            self.pair(self.side,stamp)
        except (ValueError,KeyError,TypeError) as exc:
            if self.input_enabled:self.invalidate(self.side,str(exc))

    def on_raw(self,msg):
        if not self.input_enabled:return
        # Keep bounded ROS messages; decode only the 50 Hz RPZ-selected samples.
        stamp=ns(msg.header.stamp)
        bounded_put(self.raw,stamp,msg,self.capacity)
        self.pair(self.side,stamp)

    def pair(self,side,stamp):
        if (not self.input_enabled or stamp not in self.commands or stamp not in self.raw
                or stamp not in self.pending[side]):return
        now=self.get_clock().now().nanoseconds;core=self.cores[side];quality=self.quality.get(side)
        try:
            if not (self.ready_r6(side, now) and self.model_ok and quality and quality[1] and 0<=now-quality[0]<=self.config['quality_timeout_s']*1e9):
                raise ValueError('INPUT_QUALIFICATION_MISSING')
            if stamp<=self.last_source.get(side,0):return
            msg=self.pending[side].pop(stamp);values=self.commands.pop(stamp);raw=self.raw[stamp]
            if len(raw.joint_names)!=len(raw.interface_values) or len(set(raw.joint_names))!=len(raw.joint_names):
                raise ValueError('MALFORMED_FEEDBACK')
            rows={}
            for name,row in zip(raw.joint_names,raw.interface_values):
                if len(row.interface_names)!=len(row.values) or len(set(row.interface_names))!=len(row.interface_names):
                    raise ValueError('MALFORMED_INTERFACES')
                rows[name]=dict(zip(row.interface_names,row.values))
            if msg.header.frame_id!=core.cfg['sensor_frame']:raise ValueError('NET_FRAME_MISMATCH')
            counter=rows[self.config['inputs'][side]['sensor_name']]['sample_counter_raw']
            if not np.isfinite(counter) or int(counter)!=counter:raise ValueError('BAD_SAMPLE_COUNTER')
            f,t=msg.wrench.force,msg.wrench.torque
            started = time.monotonic_ns()
            result=project(core,self.rpz,values,[rows[n]['position'] for n in core.chain.names],
                           [f.x,f.y,f.z,t.x,t.y,t.z],int(counter),now,dual_hold=self.dual_hold)
            # Result contains only scalar and flat array fields; no recursive copy needed.
            suggestion = CartesianSuggestion(**vars(result))
            age_now = self.get_clock().now().nanoseconds
            stats = self.publish_timing[side]
            stats['max_compute_ms'] = max(stats['max_compute_ms'], (time.monotonic_ns()-started)*1e-6)
            stats['max_age_ms'] = max(stats['max_age_ms'], (age_now-stamp)*1e-6)
            if not stamp <= age_now < result.valid_until_ns:
                stats['expired'] += 1
                raise ValueError('RPZ_EXPIRED_AT_BRIDGE')
            if not self.ready_r6(side, age_now):
                raise ValueError('RPZ_QUALITY_EXPIRED_AT_BRIDGE')
            self.outputs[side].publish(suggestion)
            self.computed[side]+=1;self.last_source[side]=stamp;self.last_reason[side]='VALID'
        except (ValueError,KeyError,RuntimeError) as exc:self.invalidate(side,str(exc))

    def expire(self):
        if self.input_enabled:
            try:
                if self.last_rpz is None:raise ValueError('NO_RPZ_INPUT')
                # Watch source freshness separately from the per-cycle output-valid bit.
                age=self.get_clock().now().nanoseconds-int(self.last_rpz['source_stamp_ns'])
                if not 0<=age<self.rpz['command_ttl_ms']*1e6:raise ValueError('RPZ_SOURCE_EXPIRED')
            except (ValueError,KeyError) as exc:self.invalidate(self.side,str(exc))
        super().expire()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stop.set())
    node=RPZBridge()
    try:
        while not stop.is_set():rclpy.spin_once(node,timeout_sec=.02)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.close_input('BRIDGE_SHUTDOWN')
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
