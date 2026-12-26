"""Switch two verified service-owned Rolling writers. Never sends a motion command."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
import importlib
import json
import math
import os
from pathlib import Path
import pwd
import signal
import socket
import subprocess
import sys
import time
import uuid

TOPIC = '/rt/arms/rolling/target_batch'
ACTIVE_GOALS = {1, 2, 3}
STATES = {'active', 'inactive', 'failed'}


class SwitchError(RuntimeError):
    pass


def load_site(path):
    cfg = json.loads(Path(path).read_text())
    if cfg['schema'] != 'rolling-service-switch-v1' or set(cfg['targets']) != {'motion', 'cartesian'}:
        raise SwitchError('Invalid switch configuration')
    if socket.gethostname() != cfg['hostname'] or pwd.getpwuid(os.getuid()).pw_name != cfg['user']:
        raise SwitchError('Run as the configured ordinary user on the configured IPC')
    if os.geteuid() == 0 or os.environ.get('ROS_DOMAIN_ID') != str(cfg['ros_domain']):
        raise SwitchError('Use the ordinary-user launcher and the configured ROS domain')
    for file, digest in cfg['files'].items():
        if hashlib.sha256(Path(file).read_bytes()).hexdigest() != digest:
            raise SwitchError('Deployment file changed: ' + file)
    return cfg


class Systemd:
    def __init__(self, cfg):
        self.cfg = cfg

    def states(self):
        result = {}
        for key, spec in self.cfg['targets'].items():
            out = subprocess.run(['/usr/bin/systemctl', 'show', spec['unit'],
                                  '-p', 'LoadState', '-p', 'ActiveState', '-p', 'SubState', '-p', 'MainPID'],
                                 capture_output=True, text=True, check=True, timeout=5)
            d = dict(line.split('=', 1) for line in out.stdout.splitlines() if '=' in line)
            if d.get('LoadState') != 'loaded' or d.get('ActiveState') not in STATES:
                raise SwitchError('Unit is missing or transitioning: ' + spec['unit'])
            result[key] = d
        return result

    def change(self, operation, key):
        subprocess.run(['/usr/bin/sudo', '-n', '/usr/bin/systemctl', operation,
                        self.cfg['targets'][key]['unit']], check=True, timeout=125)

    def authenticate(self):
        subprocess.run(['/usr/bin/sudo', '-v'], check=True, timeout=90)


class Probe:
    """Passive ROS subscriptions and graph reads, using Motion's deployed stop detector."""
    def __init__(self, cfg):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from action_msgs.msg import GoalStatusArray
        from control_msgs.msg import JointTrajectoryControllerState
        from robot_motion_interfaces.msg import ManipulationState
        from robot_rt_control_interfaces.msg import RollingJointControlState
        from robot_system_interfaces.msg import DomainReadiness
        self.ros = rclpy
        sys.path.insert(0, cfg['motion_root'])
        module = importlib.import_module('deployment.monitor')
        if Path(module.__file__).resolve() != Path(cfg['motion_root']) / 'deployment/monitor.py':
            raise SwitchError('Unexpected stationary detector module')
        self.monitor = module.Monitor(module.load_policy())
        self.cfg = cfg
        self.motion = self.rolling = self.jtc = self.readiness = None
        self.active_goals = {}
        self.invalid = ''
        rclpy.init(args=['--ros-args', '--disable-rosout-logs', '--disable-external-lib-logs'])
        self.node = Node('rolling_switch_probe_' + uuid.uuid4().hex[:8], enable_rosout=False,
                         start_parameter_services=False)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(JointState, cfg['joint_state_topic'], self.joints, qos_profile_sensor_data)
        self.node.create_subscription(ManipulationState, '/motion/state',
                                      lambda m: setattr(self, 'motion', (time.monotonic(), m)), qos_profile_sensor_data)
        self.node.create_subscription(RollingJointControlState, '/rt/arms/rolling/state',
                                      lambda m: setattr(self, 'rolling', (time.monotonic(), m)), qos_profile_sensor_data)
        self.node.create_subscription(JointTrajectoryControllerState, '/arms_jtc/controller_state',
                                      lambda m: setattr(self, 'jtc', (time.monotonic(), m)), qos_profile_sensor_data)
        self.node.create_subscription(DomainReadiness, '/rt/readiness',
                                      lambda m: setattr(self, 'readiness', (time.monotonic(), m)), latched)
        for topic in cfg['action_status_topics']:
            self.node.create_subscription(GoalStatusArray, topic,
                lambda m, topic=topic: self.active_goals.update({topic: [g.status for g in m.status_list
                                                                     if g.status in ACTIVE_GOALS]}), latched)

    def joints(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if not self.monitor.update_joints(msg.name, msg.position, stamp, self.node.get_clock().now().nanoseconds):
            self.invalid = 'Joint feedback is incomplete, stale or invalid'
        else:
            self.invalid = ''

    def spin(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            self.ros.spin_once(self.node, timeout_sec=min(.05, max(0., until - time.monotonic())))

    def writers(self):
        return [{'node': x.node_name, 'namespace': x.node_namespace, 'type': x.topic_type,
                 'gid': bytes(x.endpoint_gid).hex()}
                for x in self.node.get_publishers_info_by_topic(TOPIC)]

    def recent(self, pair, policy_key='joint_max_age_s'):
        return bool(pair and 0 <= time.monotonic() - pair[0] <= self.monitor.policy[policy_key])

    def idle(self, source):
        if self.invalid or not self.monitor.stationary(self.node.get_clock().now().nanoseconds):
            raise SwitchError(self.invalid or 'Stationary joint feedback is not confirmed')
        if not self.recent(self.readiness, 'readiness_max_age_s'):
            raise SwitchError('RT readiness feedback is stale')
        msg = self.readiness[1]
        if set(msg.blockers) - {'not_enabled'}:
            raise SwitchError('RT blockers: ' + ', '.join(msg.blockers))
        if any(self.active_goals.values()):
            raise SwitchError('An arm or Cartesian Action is still active')
        if self.recent(self.rolling):
            if self.rolling[1].state != self.rolling[1].HOLDING:
                raise SwitchError('Rolling controller has not confirmed HOLDING')
        elif self.recent(self.jtc):
            point = self.jtc[1].desired
            if not point.velocities or any(not math.isfinite(v) or v != 0 for v in point.velocities):
                raise SwitchError('JTC reference is moving or invalid')
        else:
            raise SwitchError('Neither Rolling HOLDING nor stationary JTC reference is fresh')
        if source == 'motion':
            if not self.recent(self.motion):
                raise SwitchError('Motion state feedback is stale')
            msg = self.motion[1]
            if (msg.simulated or msg.active_operation_known or not msg.hold_observation_valid
                    or not msg.configuration_held
                    or any(a.participating or a.phase != a.IDLE for a in (msg.left, msg.right))):
                raise SwitchError('Motion is not idle with confirmed stationary feedback')

    def report(self):
        return {'writers': self.writers(), 'stationary': bool(self.monitor.stationary(
                    self.node.get_clock().now().nanoseconds)),
                'rolling_state': self.rolling[1].state if self.recent(self.rolling) else None,
                'active_action_topics': [t for t, goals in self.active_goals.items() if goals],
                'motion_idle': bool(self.recent(self.motion) and not self.motion[1].active_operation_known
                                    and self.motion[1].configuration_held)}

    def close(self):
        self.node.destroy_node()
        self.ros.shutdown()


def identify(states, writers, cfg):
    active = [k for k, s in states.items() if s['ActiveState'] == 'active']
    if len(active) > 1:
        raise SwitchError('Both services are active. Resolve the existing conflict first')
    source = active[0] if active else None
    expected = cfg['targets'][source]['publisher'] if source else None
    if source and len(writers) == 1:
        if (writers[0]['node'], writers[0]['namespace'], writers[0]['type']) == (
                expected, '/', 'robot_motion_interfaces/msg/RollingJointTargetBatch'):
            return source
    elif not source and not writers:
        return None
    raise SwitchError('Publisher and service do not match, or a third writer is present')


class Audit:
    def __init__(self, folder):
        folder.mkdir(parents=True, exist_ok=True)
        name = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex[:8] + '.jsonl'
        self.file = (folder / name).open('x')
        self.path = self.file.name

    def write(self, event, **data):
        self.file.write(json.dumps({'event': event, 'utc': datetime.now(timezone.utc).isoformat(), **data}) + '\n')
        self.file.flush()
        os.fsync(self.file.fileno())

    def close(self):
        self.file.close()


def wait_for(probe, condition, description, seconds=30):
    deadline = time.monotonic() + seconds
    stable = None
    while time.monotonic() < deadline:
        probe.spin(.1)
        if condition():
            stable = stable or time.monotonic()
            if time.monotonic() - stable >= 2:
                return
        else:
            stable = None
    raise SwitchError(description)


def switch(cfg, target, systemd, probe, audit, wait=wait_for):
    before = systemd.states()
    writers = probe.writers()
    source = identify(before, writers, cfg)
    if source == target:
        audit.write('already_selected', target=target, states=before, writers=writers)
        return
    probe.idle(source)
    audit.write('before', source=source, target=target, states=before, feedback=probe.report())
    # Re-read after authentication and snapshot writing, before the first service change.
    if systemd.states() != before or probe.writers() != writers:
        raise SwitchError('Service or publisher changed during preflight')
    probe.idle(source)
    if source:
        audit.write('stop_requested', target=source, unit=cfg['targets'][source]['unit'])
        systemd.change('stop', source)
        wait(probe, lambda: systemd.states()[source]['ActiveState'] in ('inactive', 'failed')
             and not probe.writers(), 'Old writer did not disappear. Target was not started')
    probe.idle(None)
    audit.write('start_requested', target=target, unit=cfg['targets'][target]['unit'])
    systemd.change('start', target)
    def owner_ready():
        states = systemd.states()
        try:
            return identify(states, probe.writers(), cfg) == target
        except SwitchError:
            return False
    wait(probe, owner_ready, 'Target did not become the sole Rolling writer', seconds=120)
    states = systemd.states()
    if target == 'cartesian':
        expected = str(cfg['targets'][target]['cpu'])
        pid = states[target]['MainPID']
        status = Path('/proc') / pid / 'status'
        cpu = next((line.split(':', 1)[1].strip() for line in status.read_text().splitlines()
                    if line.startswith('Cpus_allowed_list:')), '')
        if cpu != expected:
            raise SwitchError('Cartesian service CPU affinity differs from the verified configuration')
    audit.write('complete', target=target, states=states, feedback=probe.report())


@contextmanager
def switch_lock(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a') as stream:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def interrupted(signum, frame):
    raise SwitchError('Interrupted. Inspect status before another switch')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target', choices=('status', 'motion', 'cartesian'))
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('site.json'))
    args = parser.parse_args()
    cfg = load_site(args.config)
    systemd, probe, audit = Systemd(cfg), None, None
    try:
        probe = Probe(cfg)
        probe.spin(3)
        states = systemd.states()
        report = dict(services=states, **probe.report())
        print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
        if args.target == 'status':
            return 0
        source = identify(states, report['writers'], cfg)
        if source == args.target:
            print('ALREADY_SELECTED ' + args.target)
            return 0
        probe.idle(source)
        if args.dry_run:
            plan = ([['stop', cfg['targets'][source]['unit']]] if source else [])
            plan.append(['start', cfg['targets'][args.target]['unit']])
            print(json.dumps({'dry_run': True, 'commands': plan}, ensure_ascii=False))
            return 0
        systemd.authenticate()
        probe.spin(1)
        with switch_lock(Path(cfg['state_dir']) / 'switch.lock'):
            audit = Audit(Path(cfg['state_dir']) / 'runs')
            print('AUDIT ' + audit.path, flush=True)
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, interrupted)
            switch(cfg, args.target, systemd, probe, audit)
            print('SWITCH_OK ' + args.target, flush=True)
        return 0
    except (SwitchError, OSError, subprocess.SubprocessError) as error:
        if audit:
            try:
                audit.write('failed', error=str(error), services=systemd.states())
            except Exception:
                audit.write('failed', error=str(error), services='unavailable')
        print('SWITCH_FAILED ' + str(error), file=sys.stderr)
        print('Inspect status. No automatic rollback or forced process kill.', file=sys.stderr)
        return 1
    finally:
        if audit:
            audit.close()
        if probe:
            probe.close()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (SwitchError, OSError, ValueError) as error:
        print('SWITCH_FAILED ' + str(error), file=sys.stderr)
        raise SystemExit(1)
