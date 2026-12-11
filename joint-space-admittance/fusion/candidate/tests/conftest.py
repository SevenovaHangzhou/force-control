"""测试公共部分。所有路径都由本文件位置推出，从任何目录运行 pytest 都可以。"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / 'sims'):
    if str(p) not in sys.path: sys.path.insert(0, str(p))

FIX = ROOT / 'fixtures'


def pytest_addoption(parser):
    parser.addoption('--runslow', action='store_true', default=False, help='也运行耗时几分钟的闭环仿真')


def pytest_configure(config):
    config.addinivalue_line('markers', 'slow: 耗时几分钟的闭环仿真，加 --runslow 才运行')


def pytest_collection_modifyitems(config, items):
    if config.getoption('--runslow'): return
    skip = pytest.mark.skip(reason='闭环仿真较慢，加 --runslow 运行')
    for item in items:
        if 'slow' in item.keywords: item.add_marker(skip)


@pytest.fixture(scope='session')
def fixtures_dir():
    return FIX


@pytest.fixture(scope='session')
def urdf_text():
    return (FIX / 'alfav3_mobile_1124_compat.urdf').read_text(encoding='utf-8')


@pytest.fixture(scope='session')
def home_pose():
    import yaml
    from gen3_joint_admittance.arm_dynamics import ArmDynamics
    positions = yaml.safe_load((FIX / 'home.yaml').read_text(encoding='utf-8'))['positions']
    names = ArmDynamics((FIX / 'alfav3_mobile_1124_compat.urdf').read_text(encoding='utf-8'), 'left').names
    return np.array([positions[n] for n in names], float)


@pytest.fixture()
def calibrated(tmp_path):
    """一份“已标定、已逐级准入”的左臂配置（数值是编的，只为驱动逻辑），以及写配置的函数。"""
    from gen3_joint_admittance.config import file_sha256

    contract = json.loads((FIX / 'channel_contract_v3_pdo_verified.json').read_text(encoding='utf-8'))
    for i in (3, 4, 5, 6):
        contract['axes'][f'left_joint{i}'].update(scale_to_nm=0.001, physical_sign=1, zero_raw=0.0,
                                                    calibration_accepted=True, independent_validation_passed=True)
    contract_path = tmp_path / 'contract.json'
    contract_path.write_text(json.dumps(contract, ensure_ascii=False), encoding='utf-8')
    urdf = FIX / 'alfav3_mobile_1124_compat.urdf'; fallback = FIX / 'unified_20261112_r2_robot_alfav3_mobile.urdf'

    def write(name='cfg', level='YIELD', permit='NULL_YIELD', null=True, thresholds=True, contract_file=contract_path, **over):
        evidence = {}
        for i, t1 in zip((3, 4, 5, 6), (0.6, 1.0, 0.4, 0.2)):
            e = dict(in_scope=True, max_level=level)
            if thresholds:
                e.update(block_average_verified=True, sample_rate_hz=1000.0, samples_per_block=20, resolution_nm=1.0,
                         baseline_report='T-BASE', shadow_report='T-SHADOW', stop_test_report='T-STOP', yield_test_report='T-YIELD',
                         thresholds={'STATIC': [t1, 12.0 if i < 5 else 4.0], 'LOW_SPEED': [1.3 * t1, 12.0 if i < 5 else 4.0]})
            evidence[f'left_joint{i}'] = e
        cfg = {
            'schema_version': 1, 'side': 'left',
            'model': {'urdf': str(urdf), 'urdf_sha256': file_sha256(urdf), 'wrench_frame': 'left_ft_sensor_link',
                      'inertial_fallback': {'urdf': str(fallback), 'urdf_sha256': file_sha256(fallback),
                                            'links': ['left_link5', 'left_link6', 'left_link7'], 'source': 'unified-20261112-r2'},
                      'gravity_params': None, 'gravity_params_source': None},
            'channel_contract': {'path': str(contract_file), 'sha256': file_sha256(contract_file)},
            'timing': {'nominal_period_s': 0.02, 'max_age_s': 0.05, 'future_tolerance_s': 0.005, 'max_gap_s': 0.05,
                       'wrench_sync_tolerance_s': 0.002, 'min_valid_samples': 16, 'stuck_timeout_s': 2.0, 'health_latch_cycles': 25},
            'observer': {'gain_rad_s': 15.0},
            'regimes': {'static_velocity_rad_s': 0.01, 'low_speed_velocity_rad_s': 0.2},
            'detector': {'t2_ratio': 3.0, 'off_ratio': 0.6, 'debounce': 2, 'load_coef': 0.03, 'wrist_on_N': 6.0, 'wrist_off_N': 4.0},
            'validity': {'q_min_rad': None, 'q_max_rad': None, 'temperature_range_c': None},
            'evidence': evidence,
            'response': {'null_yield_admitted': null, 'permit_cap': permit, 'yield': {}},
        }
        for key, value in over.items():
            section, field = key.split('__'); cfg[section][field] = value
        path = tmp_path / f'{name}.json'
        path.write_text(json.dumps(cfg, ensure_ascii=False), encoding='utf-8')
        return path
    return write


class Feeder:
    """给 JointChain 造一帧帧自洽的静态输入：关节力矩 = 模型预测 − 外力矩。"""
    def __init__(self, loaded, q):
        self.loaded = loaded; self.dyn = loaded.dyn; self.q = np.asarray(q, float).copy(); self.t = 100.0; self.k = 0
        self.session = 'unit-session'; self.rng = np.random.default_rng(1)

    def frame(self, tau_ext=None, dt=0.02, wrench=None, **over):
        from gen3_joint_admittance.joint_chain import ChainInput
        self.t += dt; self.k += 1
        w = np.zeros(6) if wrench is None else np.asarray(wrench, float)
        tau = self.dyn.gravity(self.q) - self.dyn.wrench_torque(self.q, w) - (np.zeros(7) if tau_ext is None else np.asarray(tau_ext, float))
        raw = np.full(7, np.nan); raw[2:6] = tau[2:6] * 1000.0 + self.rng.normal(0, 1e-3, 4)      # 契约：0.001 N·m/原始单位
        fields = dict(stamp_s=self.t, producer_instance_id=self.session, q=self.q.copy(), raw_torque=raw,
                      valid_samples=np.array([0, 0, 20, 20, 20, 20, 0]), wrench=w, wrench_stamp_s=self.t,
                      wrench_frame='left_ft_sensor_link', wrench_bias=np.zeros(6), wrench_bias_valid=True,
                      wrist_force_ext_N=0.0, runtime_model_sha256=self.loaded.lock.urdf_sha256)
        fields.update(over)
        return ChainInput(**fields), self.t + 0.002


@pytest.fixture()
def feeder():
    return Feeder
