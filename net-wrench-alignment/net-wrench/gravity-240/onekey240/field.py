"""Run at the operator terminal on the pinned v1.0.4 workstation only."""
from contextlib import contextmanager
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation
import operator240 as op
import proof240 as proof
from gravity_toolkit import cli
from gravity_toolkit.common import read, write, digest, verify, environment
from gravity_toolkit.live import snapshot, snapshot_session
from gravity_toolkit.geometry import check_same_start
from fast_gravity.capture import Capture, source_ready
from sequence import require, route, run_chain
from cartesian_check import ensure, processes

ROOT, M = op.root, op.motion
OLD = ROOT.parent/'dual10-v1.0.3'
ROUTES = {
    'enter30': ('entry30-validation', 'f300859474a77fdba33ea5e0fdd51c0ba17eb43d5abd233da86db50110796335'),
    'align10': ('align-1804', '0b72f679bbb8f298f043d3028d7141690746301f5ba6b077f8d74c08dacd9ce2'),
}


def entry_module(key):
    name, expected = ROUTES[key]
    directory = OLD/name
    require(digest(directory/'SHA256SUMS')==expected, '移入版本不符')
    subprocess.run(['sha256sum','--quiet','-c','SHA256SUMS'], cwd=directory, check=True)
    require((directory/'operator.lock').samefile(op.here/'operator.lock'), '移入锁不一致')
    spec = importlib.util.spec_from_file_location(key, directory/'proof240.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    require(module.motion==M and module.spec==proof.spec, '移入和扫描模型不匹配')
    return module


def close_to(reference, state):
    if state['parameters']!=reference['parameters'] or state['joint_kinds']!=reference['joint_kinds']:
        return False
    for n, kind in reference['joint_kinds'].items():
        tol = M['held_tolerance_m'] if kind=='prismatic' else M['held_tolerance_rad']
        if abs(reference['positions'][n]-state['positions'][n])>tol:
            return False
    return True


def at_tcp(model, state):
    for s in proof.sides:
        t = proof.fk(model,state['positions'],s)
        target = proof.plans[s]['targets'][0]
        error = t[:3,:3] @ Rotation.from_quat(target['quaternion_xyzw']).as_matrix().T
        if not (np.linalg.norm(t[:3,3]-target['xyz'])<=M['position_tolerance_m'] and
                np.rad2deg(Rotation.from_matrix(error).magnitude())<=M['orientation_tolerance_deg']):
            return False
    return True


class Field:
    def __init__(self, folder, stop, mode):
        self.folder = folder
        self.stop = stop
        self.reader = None
        self.identity = None
        self.mode = mode

    def check_cancel(self):
        require(not self.stop.is_set(), '现场中止，不自动重试')

    def prepare(self):
        from integ_operator_web.cartesian import real_distance
        require(Path(real_distance.__file__).resolve()==Path(__file__).resolve().parent/
                'overlay/integ_operator_web/cartesian/real_distance.py','未加载单段规划器')
        if self.mode == 'all':
            processes(ROOT.parent/'current-runtime-preparation/cartesian-node.yaml')
        run = op.new_run('preflight')
        self.site = read(run/'session.json')
        output = run/'wrist-test'
        output.mkdir()
        probe = Capture(SimpleNamespace(output=output, motion=run/'motion.json',
            runtime_model=run/'inputs/runtime-model.urdf', solve=run/'inputs/baseline',
            limits=run/'force-limits.json', domain=self.site['domain'], plan=None,
            runtime_log=ROOT/'package/lib', minimum_raw_hz=500.))
        try:
            deadline = time.monotonic()+M['server_timeout_s']
            while time.monotonic()<deadline:
                self.check_cancel()
                probe.poll()
                if source_ready(probe.last_stamp,probe.last_valid,probe.sensor_updated_ns,
                                time.time_ns(),M['feedback_age_s']):
                    self.producer = probe.session
                    return run
                time.sleep(.01)
            raise RuntimeError('双腕原始数据无效或未更新')
        finally:
            probe.close()

    def plan(self, run):
        state, _, _, model, _ = proof.load(run)
        here = at_tcp(model,state)
        normal = close_to(proof.reference,state)
        near = False
        if not (here or normal):
            ref = OLD/'runs/align-20261218-1804/snapshot.json'
            require(digest(ref)=='e72d33f20b556ecb9c7e065397eaf858cdb16a08f52aa939dd609f5e19137e4a',
                    '微调参考已变化')
            near = close_to(read(ref),state)
        branch = route(here,normal,near)
        if here:
            end = state['hold_positions']
        else:
            self.entry = entry_module(branch)
            self.speed = self.entry.entry_motion if normal else M
            if normal:
                op.check_entry(state)
            self.guards = op.entry_guards(run)
            # One absolute dual-arm target. The same target goes to PathProof and the Action.
            self.target = {s:{k:proof.spec[s][k] for k in ('xyz','rpy')} for s in proof.sides}
            if normal:
                _, _, _, _, segment = self.entry.load(run,entry=True)
            else:
                _, _, _, _, segment = self.entry.load(run)
            end, detail = segment(state['hold_positions'],self.target,state['positions'])
            self.paths = [detail]
            require(detail['info']['speed_mm_s']==1000*self.speed['v_m_s'],
                    '验算速度与执行速度不匹配')
            write(run/'entry-paths.json',self.paths)
        # Diagnostic prediction only. A second proof always uses actual post-entry feedback.
        predicted = proof.generate(run,simulated=end)
        write(run/'predicted-scan.json', predicted)
        write(self.folder/'route.json',dict(route=branch, preflight=str(run)))
        print('预计路径',branch, '双臂各 240 个姿态，256 个采样窗口')
        return branch

    def confirm(self, branch):
        print({'at_tcp':'已到达 TCP，跳过移入','enter30':'双臂单段移入，30 mm/s',
               'align10':'小范围对齐 1 段，10 mm/s'}[branch])
        print('确认后自动启动或复用笛卡尔服务并完成整轮扫描。请确认隔离区、限速和现场停止方案。')
        saved = signal.signal(signal.SIGINT, signal.default_int_handler)
        try:
            op.confirm('RUN')
        finally:
            signal.signal(signal.SIGINT, saved)

    def ensure_server(self):
        if self.reader is None:
            with snapshot_session() as reader:
                self.identity = ensure(reader, ROOT, self.site, self.folder, M['server_timeout_s'],
                                       self.check_cancel, self.identity)
        else:
            ensure(self.reader, ROOT, self.site, self.folder, M['server_timeout_s'],
                   self.check_cancel, self.identity)

    def recheck(self, run):
        if self.reader is not None:
            self.ensure_server()
        check_same_start(read(run/'snapshot.json'),snapshot(read(run/'session.json')),M)

    def enter(self,run,branch):
        state = read(run/'snapshot.json')
        ros = op.rclpy
        node = None
        class Client(op.EntryClient):
            def make_goal(client,target):
                goal = super().make_goal(target)
                goal.v = self.speed['v_m_s']
                goal.angular_velocity = self.speed['angular_velocity_deg_s']
                return goal
        try:
            ros.init(args=[],signal_handler_options=op.SignalHandlerOptions.NO)
            node = Client(self.stop, action_name=self.site['action_name'],
                          joint_topic=self.site['joint_topic'],action_type=op.MoveDualCartesian)
            node.config = self.speed
            node.plan = self.guards['left']
            node.start_background()
            node.ready(M['server_timeout_s'],M['feedback_age_s'],require_action=True)
            guard = op.DualGuard(self.guards,node.monitor.xml,M,node.monitor,
                               ros_now=lambda:node.get_clock().now().nanoseconds)
            guard.check(initial=True)
            self.check_cancel()
            print('双臂单段移入')
            target = dict(self.target,id=0)
            reply = node.move(target,guard.check)
            write(run/'logs/entry-result-00.json',reply)
            require(reply['success'] and reply['stopped'],repr(reply))
            write(run/'logs/entry-sample-00.json',guard.capture(target,node))
            latest = guard.check()
            for n,q in self.paths[0]['expected_hold'].items():
                tol = M['held_tolerance_m'] if state['joint_kinds'][n]=='prismatic' else M['held_tolerance_rad']
                require(abs(latest.positions[n]-q)<=tol,'移入与预测保持位置不一致 '+n)
        finally:
            if node is not None:
                node.close()
            if ros.ok():
                ros.shutdown()

    @contextmanager
    def scan_session(self):
        with snapshot_session() as reader:
            self.reader = reader
            try:
                yield
            finally:
                self.reader = None

    def new_scan(self, initial, branch):
        run = op.new_run('scan')
        write(self.folder/'scan-run.json',dict(run=str(run)))
        write(run/'logs/onekey.json',dict(route=branch, preflight=str(initial),
              chain=str(self.folder), service=self.identity,
              code_sha256=digest(Path(__file__).with_name('SHA256SUMS'))))
        now = read(run/'snapshot.json')
        before = read(initial/'snapshot.json')
        if branch=='at_tcp':
            check_same_start(before,now,M)
        else:
            require(now['parameters']==before['parameters'], '移入后 Rolling 参数改变')
            for n, q in self.paths[-1]['expected_hold'].items():
                tol = M['held_tolerance_m'] if now['joint_kinds'][n]=='prismatic' else M['held_tolerance_rad']
                require(abs(now['positions'][n]-q)<=tol and abs(now['hold_positions'][n]-q)<=tol,
                        '移入后保持值偏离预测 '+n)
        return run

    def generate(self, run):
        proof.generate(run)
        verify(run)

    @contextmanager
    def record(self, run):
        self.check_cancel()
        with (run/'logs/recorder.log').open('xb') as log:
            self.rec = subprocess.Popen([sys.executable,str(ROOT/'package/scripts/03_record.py'),
                '--run',str(run)],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,
                stderr=subprocess.STDOUT,start_new_session=True)
            try:
                yield
            finally:
                if self.rec.poll() is None:
                    try:
                        os.killpg(self.rec.pid,signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    self.rec.wait(timeout=M['settle_timeout_s'])

    def wait_ready(self,run):
        deadline = time.monotonic()+M['server_timeout_s']
        path = run/'raw/health.json'
        while time.monotonic()<deadline:
            self.check_cancel()
            require(self.rec.poll() is None and not (run/'raw/failure.json').exists(),
                    '录制进程失败，请检查 logs/recorder.log')
            if path.is_file():
                status = read(path)
                if status.get('raw_ready'):
                    require(status.get('source_session')==self.producer and status['ring_gaps']==0,
                            'Runtime-LOG 生产者变化或丢帧')
                    return
            time.sleep(.05)
        raise RuntimeError('双腕录制未就绪')

    def execute(self,run):
        # Use the same live reader and validated pre-execution checks as v1.0.4.
        self.ensure_server()
        site, state = cli.prepare_execution(run)
        self.wait_ready(run)
        self.check_cancel()
        write(run/'pre-execute-snapshot.json',state)
        command = [sys.executable,'-u','-m','fast_gravity.scan','--plan',str(run/'plan'),
                   '--motion',str(run/'motion.json'),'--raw-health',str(run/'raw/health.json'),
                   '--output',str(run/'scan'),'--action-name',site['action_name'],
                   '--joint-topic',site['joint_topic']]
        write(run/'logs/04-execute-command.json',dict(command=command,started_ns=time.time_ns()))
        with (run/'logs/04-execute.log').open('xb') as log:
            self.check_cancel()
            scan = subprocess.Popen(command,cwd=ROOT/'package',env=environment(run),stdout=log,
                stdin=subprocess.DEVNULL,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                count = 0
                while scan.poll() is None:
                    self.check_cancel()
                    if self.rec.poll() is not None:
                        require(self.rec.returncode==0 and (run/'raw/completed.json').exists(),
                                '录制中断，取消当前扫描')
                    done = len(list((run/'raw').glob('pose-*.npz')))
                    if done!=count:
                        count=done
                        print('录制进度',count,'/ 256')
                    time.sleep(.2)
            finally:
                if scan.poll() is None:
                    print('请求取消当前 Action，等待原客户端确认停止。请现场核查。')
                    try:
                        os.killpg(scan.pid,signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    # No forced termination of a client waiting for stop confirmation.
                    scan.wait()
                write(run/'logs/04-execute-exit.json',dict(returncode=scan.returncode,finished_ns=time.time_ns()))
            require(scan.returncode==0, '扫描失败，核查停止状态及 logs/04-execute.log')

    def finish_recording(self):
        require(self.rec.wait(timeout=M['settle_timeout_s'])==0,'录制收尾失败')

    def analyze(self,run):
        from gravity_toolkit.analyze import analyze
        analyze(run,run/'analysis-01',['rigid','affine','harmonic','physical_rbf'])
        print('分析完成，未应用任何标定',run/'analysis-01/SUMMARY.md')


def main():
    require(len(sys.argv)==2 and sys.argv[1] in ('all','check') and sys.flags.optimize==0,'仅从 go 启动')
    require(sys.argv[1]=='check' or sys.stdin.isatty(),'需要现场交互终端')
    stop = threading.Event()
    with (op.here/'operator.lock').open('r+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        folder = ROOT/'runs'/('onekey-'+time.strftime('%Y%m%d-%H%M%S'))
        folder.mkdir(exist_ok=False)
        print('本轮记录',folder)
        def event(stage, detail):
            with (folder/'events.jsonl').open('a') as f:
                print(json.dumps(dict(time_ns=time.time_ns(),stage=stage,detail=detail),ensure_ascii=False),file=f)
            print(stage,detail,flush=True)
        def cancel(sig, frame):
            stop.set()
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
            signal.signal(sig,cancel)
        run_chain(Field(folder,stop,sys.argv[1]),sys.argv[1],event)


if __name__=='__main__':
    try:
        main()
    except (Exception,KeyboardInterrupt) as exc:
        print('本轮终止。请核对现场停止状态，不自动重试。',repr(exc),file=sys.stderr)
        raise SystemExit(2)
