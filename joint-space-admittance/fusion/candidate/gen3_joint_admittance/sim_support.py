"""离线测试的公共部分：按接口契约 M-09 / R-OUT-07 的文字描述写的假控制器。
它不是真实控制器的替代，真实控制器的准入规则以 RT-Control 为准。"""
import numpy as np
from .accepted_horizon import Horizon
from .admittance_engine import ControllerView


class FakeRolling:
    """按契约描述的行为：校验 epoch、sequence、提前量和拼接连续性；非 final 轨迹超时不续发则报停止。"""
    def __init__(self, q_ctrl, lead=0.004, timeout=0.2):
        self.hold = np.asarray(q_ctrl, float); self.trajs = []; self.epoch = 7
        self.last_sequence = 0; self.last_accepted = True; self.stop = 'NONE'
        self.lead, self.timeout = lead, timeout; self.last_rx = None; self.final = False; self.rejects = []

    def command(self, t):
        cur = None
        for h in self.trajs:
            if h.times[0] <= t: cur = h
        if cur is None: return self.hold, np.zeros(14)
        if t >= cur.times[-1]: return cur.positions[-1], np.zeros(14)
        return cur.sample(t)

    def receive(self, b, now):
        why = None
        if b['epoch'] != self.epoch: why = 'EPOCH'
        elif b['sequence'] <= self.last_sequence: why = 'SEQUENCE'
        elif b['replace_from'] < now + self.lead: why = 'LEAD'
        else:
            p, v = self.command(b['replace_from'])
            if not (np.allclose(p, b['positions'][0], atol=1e-6) and np.allclose(v, b['velocities'][0], atol=1e-6)):
                why = 'SPLICE'
            elif np.any(np.asarray(b['velocities'][-1]) != 0): why = 'END_NOT_AT_REST'
        self.last_sequence = b['sequence']; self.last_accepted = why is None
        if why: self.rejects.append(why); return
        t = b['replace_from'] + np.asarray(b['time_from_start'])
        self.trajs.append(Horizon(b['sequence'], t, b['positions'], b['velocities']))
        self.last_rx = now; self.final = b['final']; self.stop = 'NONE'

    def step(self, t):
        if self.trajs and self.stop == 'NONE':
            if self.final and t >= self.trajs[-1].times[-1]: self.stop = 'COMPLETED'
            elif not self.final and t - self.last_rx > self.timeout: self.stop = 'UPDATE_TIMEOUT'

    def view(self, age):
        return ControllerView(self.epoch, self.last_sequence, self.last_accepted,
                              not self.trajs or self.stop != 'NONE', self.stop == 'NONE', self.stop == 'COMPLETED', age)
