"""三代机关节空间导纳：融合候选（先做左臂）。

离线计算、回放和影子验证用。本包不连接 ROS、不访问主站、不切换控制模式；
唯一会产生关节目标的是 admittance_engine.AdmittanceEngine.tick()，它只返回一个待发布的批次对象，
发不发、发到哪里由封装层决定，并且必须经过 runtime_guard.Supervisor 的许可。
"""
__all__ = ['accepted_horizon', 'admittance_engine', 'arm_dynamics', 'bias_tracker', 'cartesian_admittance_core',
           'channel_contract', 'config', 'joint_admission', 'joint_admittance', 'joint_chain',
           'joint_contact_estimator', 'runtime_guard', 'shadow_record', 'sim_support']
__version__ = '0.3.1-candidate-20261130'
