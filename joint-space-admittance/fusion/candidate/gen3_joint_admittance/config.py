"""读取并校验关节链配置，生成 JointChain（只读文件，无 ROS）。

配置是一个 JSON 文件，字段说明见 docs/配置说明.md。路径都相对配置文件所在目录，与当前工作目录无关。
未知字段、缺字段、类型不对都直接报错；模型或契约的哈希与配置里冻结的不一致时不报错，
但生成的链会一直输出 UNKNOWN（原因里写明是哪个哈希不一致）。
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

from .arm_dynamics import ArmDynamics
from .channel_contract import load_contract
from .joint_admission import AdmissionTable, JointEvidence
from .joint_admittance import YieldParams
from .joint_chain import ChainConfig, JointChain
from .runtime_guard import ModelLock, Permit, sha256_json

_TOP = {'schema_version', 'side', 'model', 'channel_contract', 'timing', 'observer', 'regimes', 'detector',
        'validity', 'evidence', 'response', 'notes'}
_SECTIONS = {
    'model': {'urdf', 'urdf_sha256', 'wrench_frame', 'inertial_fallback', 'gravity_params', 'gravity_params_source'},
    'channel_contract': {'path', 'sha256'},
    'timing': {'nominal_period_s', 'max_age_s', 'future_tolerance_s', 'max_gap_s', 'wrench_sync_tolerance_s',
               'min_valid_samples', 'stuck_timeout_s', 'health_latch_cycles'},
    'observer': {'gain_rad_s'},
    'regimes': {'static_velocity_rad_s', 'low_speed_velocity_rad_s'},
    'detector': {'t2_ratio', 'off_ratio', 'debounce', 'load_coef', 'wrist_on_N', 'wrist_off_N'},
    'validity': {'q_min_rad', 'q_max_rad', 'temperature_range_c'},
    'response': {'null_yield_admitted', 'permit_cap', 'yield'},
}


def file_sha256(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _only(section: str, value: dict, allowed: set):
    if not isinstance(value, dict): raise ValueError(f'{section} must be an object')
    extra = set(value) - allowed
    if extra: raise ValueError(f'unknown fields in {section}: {sorted(extra)}')


@dataclass
class LoadedConfig:
    path: Path
    raw: dict
    side: str
    dyn: ArmDynamics
    gravity_params: np.ndarray | None
    admission: AdmissionTable
    lock: ModelLock
    loaded_urdf_sha256: str
    loaded_contract_sha256: str
    chain_config: ChainConfig
    permit_cap: Permit
    lock_reasons: tuple

    def build_chain(self) -> JointChain:
        return JointChain(self.dyn, self.gravity_params, self.admission, self.lock, self.loaded_urdf_sha256,
                          self.loaded_contract_sha256, self.chain_config)


def load_config(path) -> LoadedConfig:
    path = Path(path).resolve(); base = path.parent
    raw = json.loads(path.read_text(encoding='utf-8'))
    _only('config', raw, _TOP)
    if raw.get('schema_version') != 1: raise ValueError('unsupported joint chain config schema')
    side = raw.get('side')
    if side not in ('left', 'right'): raise ValueError('side must be left or right')
    for name, allowed in _SECTIONS.items():
        if name not in raw: raise ValueError(f'missing section {name}')
        _only(name, raw[name], allowed)

    # 模型
    m = raw['model']
    urdf_path = (base / m['urdf']).resolve(); loaded_urdf = file_sha256(urdf_path)
    dyn = ArmDynamics(urdf_path.read_text(encoding='utf-8'), side)
    fb = m.get('inertial_fallback')
    if fb is not None:
        _only('model.inertial_fallback', fb, {'urdf', 'urdf_sha256', 'links', 'source'})
        fb_path = (base / fb['urdf']).resolve()
        if file_sha256(fb_path) != fb['urdf_sha256']: raise ValueError('inertial fallback model hash mismatch')
        donor = {b.name: b for b in ArmDynamics(fb_path.read_text(encoding='utf-8'), side).bodies}
        for i, body in enumerate(dyn.bodies):
            if body.name in fb['links']:
                if body.name not in dyn.missing: raise ValueError(f'{body.name} already has inertial data')
                dyn.bodies[i] = donor[body.name]
        dyn.missing = [name for name in dyn.missing if name not in fb['links']]
    params = m.get('gravity_params')
    if params is not None:
        params = np.asarray(params, float)
        if params.shape != (4 * len(dyn.bodies),) or not np.isfinite(params).all(): raise ValueError('invalid gravity_params')
        if not m.get('gravity_params_source'): raise ValueError('gravity_params requires gravity_params_source')

    # 通道契约（Codex 的格式，原样读取）
    cc = raw['channel_contract']
    contract_path = (base / cc['path']).resolve(); loaded_contract = file_sha256(contract_path)
    contract = load_contract(contract_path)

    lock = ModelLock(m['urdf_sha256'], cc['sha256'], sha256_json(raw))
    lock_reasons = tuple(r for r in lock.verify(m['urdf_sha256'], loaded_urdf, loaded_contract))

    names = [f'{side}_joint{i}' for i in range(1, 8)]
    extra = set(raw['evidence']) - set(names)
    if extra: raise ValueError(f'evidence for joints outside this side: {sorted(extra)}')
    evidence = {name: JointEvidence.from_mapping(value) for name, value in raw['evidence'].items()}
    admission = AdmissionTable(side, contract, evidence, model_lock_ok=not lock_reasons)

    t, d, v, r = raw['timing'], raw['detector'], raw['validity'], raw['response']
    y = r.get('yield') or {}
    known = set(YieldParams.__dataclass_fields__)
    if set(y) - known: raise ValueError(f'unknown yield fields: {sorted(set(y) - known)}')
    yp = YieldParams(**{k: (np.asarray(val, float) if isinstance(val, list) else val) for k, val in y.items()})
    for key in ('joint_inertia', 'joint_damping', 'joint_speed', 'joint_accel'):
        if np.asarray(getattr(yp, key)).shape != (7,): raise ValueError(f'{key} must have 7 values')
    q_min = v.get('q_min_rad'); q_max = v.get('q_max_rad')
    if (q_min is None) != (q_max is None): raise ValueError('q_min_rad and q_max_rad must be given together')
    if q_min is not None:
        q_min, q_max = np.asarray(q_min, float), np.asarray(q_max, float)
        if q_min.shape != (7,) or q_max.shape != (7,) or np.any(q_min >= q_max): raise ValueError('invalid pose validity range')
    temp = v.get('temperature_range_c')
    if temp is not None and not (len(temp) == 2 and temp[0] < temp[1]): raise ValueError('invalid temperature range')
    permit = r.get('permit_cap', 'NONE')
    if permit not in Permit.__members__: raise ValueError(f'unknown permit_cap {permit}')
    if not isinstance(r.get('null_yield_admitted', False), bool): raise ValueError('null_yield_admitted must be boolean')
    reg = raw['regimes']
    if not 0 <= reg['static_velocity_rad_s'] <= reg['low_speed_velocity_rad_s']: raise ValueError('invalid velocity regimes')
    yp.period_s = float(t['nominal_period_s'])
    chain = ChainConfig(
        wrench_frame=m['wrench_frame'], nominal_period_s=float(t['nominal_period_s']), max_age_s=float(t['max_age_s']),
        future_tolerance_s=float(t['future_tolerance_s']), max_gap_s=float(t['max_gap_s']),
        wrench_sync_tolerance_s=float(t['wrench_sync_tolerance_s']), min_valid_samples=int(t['min_valid_samples']),
        stuck_timeout_s=float(t['stuck_timeout_s']), health_latch_cycles=int(t['health_latch_cycles']),
        observer_gain_rad_s=float(raw['observer']['gain_rad_s']),
        static_velocity_rad_s=float(reg['static_velocity_rad_s']), low_speed_velocity_rad_s=float(reg['low_speed_velocity_rad_s']),
        t2_ratio=float(d['t2_ratio']), off_ratio=float(d['off_ratio']), debounce=int(d['debounce']),
        load_coef=float(d['load_coef']), wrist_on_N=float(d['wrist_on_N']), wrist_off_N=float(d['wrist_off_N']),
        q_valid_min=q_min, q_valid_max=q_max, temperature_range_c=None if temp is None else (float(temp[0]), float(temp[1])),
        null_yield_admitted=r.get('null_yield_admitted', False), yield_params=yp)
    if chain.observer_gain_rad_s * chain.max_gap_s >= 1.0: raise ValueError('observer gain too high for the allowed gap')
    if not 0 < chain.wrist_off_N < chain.wrist_on_N: raise ValueError('invalid wrist thresholds')
    return LoadedConfig(path, raw, side, dyn, params, admission, lock, loaded_urdf, loaded_contract, chain,
                        Permit[permit], lock_reasons)
