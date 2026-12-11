"""块平均力矩与块末关节状态的时间对齐：改前改后的数字（离线，不需要 ROS、MuJoCo 和真机，约一分半钟）。

    python3 sims/block_alignment_study.py [输出目录]

背景：Codex 做 T37 的 M0 第 4 项（无接触正弦运动）时，观测器残差在 J1、J2 上超过 0.05 N·m 的门槛，
并定位到“20 帧力矩均值配块末状态，相差约 9.5 ms”。这里用候选自己的逆动力学复现同一条轨迹，
不依赖 MuJoCo 和伺服（Codex 的结果里刚、软两档数字相同，说明与伺服无关）。

轨迹与 M0 第 4 项相同：回零姿态附近，幅值 8/6/10/12/15/10/20°，0.15 Hz，各关节相位依次差 1 rad。
块平均值用三点高斯求积算（以块中心为中点、半宽 10 ms），与逐点平均 20 个 1 kHz 样本在二阶以内一致；
逐点平均的结果我另外算过一遍，前三位有效数字相同。
"""
from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / 'sims'):
    if str(_p) not in sys.path: sys.path.insert(0, str(_p))

from gen3_joint_admittance.joint_contact_estimator import LinkTorqueObserver  # noqa: E402
from joint_chain_sim import World  # noqa: E402

T = 0.02; N = 20; TS = 1e-3; LAG = (N - 1) / 2 * TS
AMP = np.deg2rad([8, 6, 10, 12, 15, 10, 20]); OMEGA = 2 * np.pi * 0.15; PHASE = np.arange(7)
CODEX_MEASURED = [0.0607, 0.0562, 0.0487, 0.0246, 0.0058, 0.0033, 0.0002]       # T37_mujoco_SIM_20261130，刚档，七个关节
LINES = []


def note(key, value):
    line = f'{key} : {np.round(np.asarray(value, float), 4).tolist()}'; LINES.append(line); print(line)


def build(W: World, seconds=8.0, payloads=(0.0, 20.0)):
    arm = W.truth; nodes = np.array([-np.sqrt(0.6), 0.0, np.sqrt(0.6)]) * 0.010; weights = np.array([5, 8, 5]) / 18
    def instant(t):
        ph = OMEGA * t + PHASE; q = W.q_home + AMP * np.sin(ph); qd = AMP * OMEGA * np.cos(ph); qdd = -AMP * OMEGA ** 2 * np.sin(ph)
        fr = arm.frames(q); h = 1e-5; Md = (arm.mass_matrix(q + qd * h) - arm.mass_matrix(q - qd * h)) / (2 * h)
        base = arm.mass_matrix(q, fr) @ qdd + Md @ qd - arm.kinetic_gradient(q, qd) + arm.gravity(q, frames=fr)
        w = np.array([W.tool_wrench(q, fr, None, p) for p in payloads])
        return q, qd, np.array([base - arm.wrench_torque(q, wi, fr) for wi in w]), w
    out = []
    for k in range(1, int(round(seconds / T)) + 1):
        t_end = k * T; tau = 0; w = 0
        for x, a in zip(nodes, weights):
            _, _, ti, wi = instant(t_end - LAG + x); tau = tau + a * ti; w = w + a * wi
        q, qd, tau_end, w_end = instant(t_end)
        out.append(dict(t=t_end, q=q, qd=qd, tau=tau, w=w, tau_end=tau_end, w_end=w_end))
    return out


def peak(W, blocks, payload, lag, velocity='difference', torque='mean', wrench='mean'):
    obs = LinkTorqueObserver(W.truth, np.ones(7, bool), 15.0); best = np.zeros(7); q_prev = None
    for b in blocks:
        qd = b['qd'] if velocity == 'true' else (np.zeros(7) if q_prev is None else (b['q'] - q_prev) / T)
        q_prev = b['q']
        tau = b['tau'][payload] if torque == 'mean' else b['tau_end'][payload]
        w = b['w'][payload] if wrench == 'mean' else b['w_end'][payload]
        r = obs.update(b['q'], qd, tau, w, T, mean_lag_s=lag)
        if b['t'] > 1.0: best = np.maximum(best, np.abs(r))
    return best


def main(out_dir=None):
    W = World(seed=7); blocks = build(W)
    note('Codex 的 MuJoCo 台架实测（刚档，J1–J7）', CODEX_MEASURED)
    note('复现 Codex 的配对：力矩均值 + 块末位置 + 真实块末速度 + 块末腕力，不对齐', peak(W, blocks, 0, 0.0, 'true', 'mean', 'end'))
    note('全部取块末瞬时值（Codex 的单因素诊断，实测 J1 为 0.0061）', peak(W, blocks, 0, 0.0, 'true', 'end', 'end'))
    for p, name in ((0, '空载'), (1, '带 20 kg')):
        note(f'{name}：链的实际配对（块末位置、差分速度、力矩和腕力都是均值），改前', peak(W, blocks, p, 0.0))
        note(f'{name}：同上，改后（与姿态有关的项取在提前 9.5 ms 的姿态上）', peak(W, blocks, p, LAG))
        note(f'{name}：真实块末速度 + 两个均值，改后', peak(W, blocks, p, LAG, 'true'))
        note(f'{name}：改后但腕力仍取块末瞬时值（错误用法）', peak(W, blocks, p, LAG, 'true', 'mean', 'end'))
        note(f'{name}：改后但提前量写成 10 ms（差 0.5 ms）', peak(W, blocks, p, 0.010))
    if out_dir:
        Path(out_dir).mkdir(parents=True, exist_ok=True)
        (Path(out_dir) / '离线仿真输出_时间对齐.txt').write_text('\n'.join(LINES) + '\n', encoding='utf-8')
    return LINES


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else None)
