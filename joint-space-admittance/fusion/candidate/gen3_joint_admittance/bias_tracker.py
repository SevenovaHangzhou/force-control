"""LA77 零偏维护（无 I/O）：质量和质心只标定一次，零偏在无接触静止时自动更新，
并用正常作业中积累的多姿态样本持续检查质量/质心是否仍然有效。

约定（与接口规范一致，全部在 sensor 坐标系）：
    F_meas = b_F + m·g_s            M_meas = b_M + c × (m·g_s)
g_s 为当前姿态下重力加速度在 sensor 系的表达（静止时模长约 9.81）。
输入必须是未做软件清零、已按 10000 counts/N 换算的六维量。
ToolModel.mass_kg 对应接口规范里的“带符号重量 ÷ g”（W = s·m·g），当前双臂符号 s 为正。
"""
from collections import deque
from dataclasses import dataclass
import numpy as np


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


@dataclass
class ToolModel:
    mass_kg: float
    com_m: np.ndarray
    def gravity_wrench(self, g_s):
        f = self.mass_kg * np.asarray(g_s, float)
        return np.r_[f, np.cross(np.asarray(self.com_m, float), f)]


@dataclass
class StaticWindow:
    """一段静止无接触数据的摘要。"""
    stamp: float
    g_s: np.ndarray        # 重力在 sensor 系的表达
    mean: np.ndarray       # 六维均值
    std: np.ndarray        # 六维标准差
    count: int


class BiasTracker:
    def __init__(self, tool: ToolModel, bias=None, *, min_samples=150, max_force_std=0.25,
                 max_torque_std=0.02, max_step_force=8.0, max_step_torque=0.5,
                 history=24, max_age_s=1800.0):
        # 采样门槛默认值取自接口规范 6.3：独立样本 ≥150、力标准差 ≤0.25 N、力矩标准差 ≤0.02 N·m
        self.tool = tool
        self.payload = None            # 持箱时的负载模型，由吸取后称重给出
        self.valid = bias is not None  # 本运行会话内是否已有可用零偏
        self.bias = np.zeros(6) if bias is None else np.asarray(bias, float).copy()
        self.min_samples = min_samples
        self.max_force_std = max_force_std; self.max_torque_std = max_torque_std
        self.max_step_force = max_step_force; self.max_step_torque = max_step_torque
        self.windows = deque(maxlen=history); self.max_age_s = max_age_s
        self.log = []

    # ---- 运行时补偿 ----
    def external(self, wrench, g_s):
        """wrench 可以是 6 维或 N×6。持箱时同时扣除负载重力。"""
        model = self.tool.gravity_wrench(g_s)
        if self.payload is not None: model = model + self.payload.gravity_wrench(g_s)
        return np.asarray(wrench, float) - self.bias - model

    def set_payload(self, mass_kg, com_m):
        self.payload = ToolModel(float(mass_kg), np.asarray(com_m, float))

    def clear_payload(self):
        self.payload = None

    def invalidate(self):
        """运行域重启、样本计数器复位或装配变化后调用：旧零偏不得继续使用。"""
        self.valid = False; self.windows.clear()

    # ---- 单姿态零偏更新（5 秒窗口，或作业中任一已知无接触的静止时刻）----
    def check(self, w: StaticWindow):
        if w.count < self.min_samples: return 'TOO_FEW_SAMPLES'
        if not (np.isfinite(w.mean).all() and np.isfinite(w.std).all()): return 'NONFINITE'
        if np.max(w.std[:3]) > self.max_force_std or np.max(w.std[3:]) > self.max_torque_std: return 'NOT_STATIONARY'
        if not 9.6 < np.linalg.norm(w.g_s) < 10.0: return 'BAD_GRAVITY_VECTOR'
        return None

    def update(self, w: StaticWindow, no_contact_confirmed: bool, apply: bool = True):
        """no_contact_confirmed 必须来自任务状态（真空关闭、未持箱、处于空行程），
        不能由“读数稳定”推断。
        apply=False 时只给出提议，不改当前零偏：先用关节力矩通道核对
        （joint_contact_estimator.bias_update_consistent），通过后再调 commit()。"""
        reason = None if no_contact_confirmed else 'CONTACT_NOT_EXCLUDED'
        if self.payload is not None: reason = reason or 'PAYLOAD_ATTACHED'
        reason = reason or self.check(w)
        new = w.mean - self.tool.gravity_wrench(w.g_s)
        step = new - self.bias
        if reason is None and self.valid and (np.linalg.norm(step[:3]) > self.max_step_force or
                                              np.linalg.norm(step[3:]) > self.max_step_torque):
            reason = 'STEP_TOO_LARGE'      # 一次跳变过大：先查接触、管线、装配，不自动接受
        entry = dict(stamp=w.stamp, accepted=reason is None, reason=reason,
                     old=self.bias.tolist(), new=new.tolist(), applied=False)
        self.log.append(entry)
        if reason is None:
            self._pending = (entry, w)
            if apply: self.commit(entry)
        return entry

    def commit(self, entry, cross_check_passed: bool = True):
        """把一条已接受的提议写成当前零偏。cross_check_passed 为假时拒绝并记录原因。"""
        pending = getattr(self, '_pending', None)
        if pending is None or pending[0] is not entry or not entry['accepted']: raise ValueError('NO_MATCHING_PROPOSAL')
        self._pending = None
        if not cross_check_passed:
            entry.update(accepted=False, reason='CONTRADICTS_JOINT_TORQUE'); return entry
        self.bias = np.asarray(entry['new'], float); self.valid = True; entry['applied'] = True
        self.windows.append(pending[1])
        return entry

    # ---- 多姿态一致性检查：不需要专门的标定流程 ----
    def consistency(self, now):
        """用最近的静止无接触窗口同时估计 (b_F, m) 和 (b_M, c)，与冻结的质量质心比较。
        只有姿态足够分散时才给结论。"""
        ws = [w for w in self.windows if now - w.stamp <= self.max_age_s]
        if len(ws) < 4: return dict(valid=False, reason='TOO_FEW_POSES', poses=len(ws))
        G = np.array([w.g_s for w in ws]); F = np.array([w.mean[:3] for w in ws]); M = np.array([w.mean[3:] for w in ws])
        # 力：F = b_F + m·g  → 未知量 [b_F(3), m]
        A = np.zeros((3 * len(ws), 4)); y = F.reshape(-1)
        for i, g in enumerate(G):
            A[3*i:3*i+3, :3] = np.eye(3); A[3*i:3*i+3, 3] = g
        cond = np.linalg.cond(A / np.linalg.norm(A, axis=0))
        spread = np.linalg.svd(G - G.mean(axis=0), compute_uv=False)
        if spread[-1] < 1.5 or cond > 200:      # 重力方向在三个轴上都要有变化
            return dict(valid=False, reason='POSES_NOT_DIVERSE', poses=len(ws), spread=spread.tolist())
        x, *_ = np.linalg.lstsq(A, y, rcond=None); bF, m = x[:3], x[3]
        # 力矩：M = b_M + c × (m g) = b_M − [m g]× c  → 未知量 [b_M(3), c(3)]
        B = np.zeros((3 * len(ws), 6)); z = M.reshape(-1)
        for i, g in enumerate(G):
            B[3*i:3*i+3, :3] = np.eye(3); B[3*i:3*i+3, 3:] = -skew(m * g)
        u, *_ = np.linalg.lstsq(B, z, rcond=None); bM, c = u[:3], u[3:]
        # 冻结模型 + 单一零偏下的残差（判断“只更新零偏”是否足够）
        res = np.array([w.mean - self.tool.gravity_wrench(w.g_s) for w in ws])
        res = res - res.mean(axis=0)
        return dict(valid=True, poses=len(ws),
                    mass_kg=float(m), mass_error_kg=float(m - self.tool.mass_kg),
                    com_m=c.tolist(), com_error_m=float(np.linalg.norm(c - self.tool.com_m)),
                    bias_force=bF.tolist(), bias_torque=bM.tolist(),
                    frozen_model_force_rms=float(np.sqrt((res[:, :3] ** 2).sum(axis=1).mean())),
                    frozen_model_torque_rms=float(np.sqrt((res[:, 3:] ** 2).sum(axis=1).mean())))

    def verdict(self, now, *, force_rms_ok=2.0, torque_rms_ok=0.1, mass_tol=0.10, com_tol=0.01):
        c = self.consistency(now)
        if not c['valid']: return 'UNKNOWN', c
        if c['frozen_model_force_rms'] <= force_rms_ok and c['frozen_model_torque_rms'] <= torque_rms_ok:
            return 'BIAS_ONLY', c            # 只更新零偏即可
        if abs(c['mass_error_kg']) > mass_tol or c['com_error_m'] > com_tol:
            return 'REFIT_MODEL', c          # 质量或质心确实变了：采纳新估计或做一次正式拟合
        return 'CHECK_HARDWARE', c           # 模型没变但跨姿态残差大：查管线牵拉、安装、姿态同步
