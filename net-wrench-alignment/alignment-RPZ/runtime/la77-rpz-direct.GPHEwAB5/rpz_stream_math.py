"""Bind a single RPZ status sample to measured joints, then derive a valid stream target.

No ROS I/O. RPZ supplies local cup angular velocity and heading velocity. The
existing Cartesian stream keeps Jacobian, collision, joint-limit and stop checks.
"""
from dataclasses import asdict
import math
import numpy as np
from scipy.spatial.transform import Rotation
from admittance_pipeline.core import Result, array
from admittance_pipeline.contracts import validate
from check_rpz_arm_policy import check_report


def demand(values, now_ns, params, *, dual_hold=False):
    check_report(params, values)
    stamp = int(values['source_stamp_ns'])
    session = int(values['session'])
    if session <= 0 or stamp <= 0 or not 0 <= now_ns - stamp < round(params['command_ttl_ms']*1e6):
        raise ValueError('RPZ_SOURCE_EXPIRED')
    if values['pose_synchronized'] != 'true' or abs(stamp-int(values['pose_stamp_ns'])) > params['pose_sync_tolerance_ms']*1e6:
        raise ValueError('RPZ_POSE_UNSYNCHRONIZED')
    phase, reason = values['phase'], values['reason']
    if dual_hold and phase == 'ALIGNED_CANDIDATE' and reason == 'STABLE_FORCE_OUTPUT_STOPPED':
        return stamp, session, 0., np.zeros(3)
    if dual_hold and reason in ('SUCTION_HOLD', 'RETURN_MONITOR') and phase in ('ALIGNING', 'ALIGNED_CANDIDATE'):
        return stamp, session, 0., np.zeros(3)
    if (dual_hold and phase == 'SEARCHING' and reason == 'SEARCH_LIMIT_HOLD'
            and values.get('search_limit_held') == 'true'):
        return stamp, session, 0., np.zeros(3)
    if (reason == 'VALVE_HOLD'  and phase == 'ALIGNING'
            and values.get('valve_notified') == 'true' and values.get('valve_hold') == 'true'
            and values.get('output_valid') == 'true'
            and int(values['last_output_stamp_ns']) == stamp
            and int(values['expires_at_ns']) == stamp+round(params['command_ttl_ms']*1e6)):
        return stamp, session, 0., np.zeros(3)
    if phase == 'SEARCHING' and params['forward'].get('continuous_search', False):
        phase = 'ALIGNING'
    if phase == 'ALIGNED_CANDIDATE' and reason == 'ALIGNED_CANDIDATE':
        # Fresh, qualified candidate input means hold; never replay the last delta.
        return stamp, session, 0., np.zeros(3)
    if (phase == 'ALIGNING' and reason == 'ALIGNING' and values['output_valid'] == 'false'
            and float(values['forward_velocity_mps']) == 0.
            and all(float(values['angular_velocity_'+axis]) == 0. for axis in ('roll','pitch','yaw'))):
        # Inside the force/moment deadband, the core emits no delta while waiting
        # for its stable-duration timer. Keep a fresh zero target during that wait.
        return stamp, session, 0., np.zeros(3)
    if (phase != 'ALIGNING' or reason != 'ALIGNING' or values['output_valid'] != 'true'
            or int(values['last_output_stamp_ns']) != stamp
            or int(values['expires_at_ns']) != stamp+round(params['command_ttl_ms']*1e6)
            or now_ns >= int(values['expires_at_ns'])):
        raise ValueError('RPZ_NOT_CORRECTING')
    linear = float(values['forward_velocity_mps'])
    omega = array([float(values['angular_velocity_'+axis]) for axis in ('roll','pitch','yaw')],3,'rpz_omega')
    # Diagnostic decimal serialization rounds to 1e-6. Clamp only that rounding error.
    angular_cap = params['policy']['max_angular_speed']
    linear_cap = params['forward']['max_speed_mps']
    if (not math.isfinite(linear) or abs(linear)>linear_cap+5.1e-7
            or np.linalg.norm(omega)>angular_cap+9e-7 or omega[2]!=0.):
        raise ValueError('RPZ_VELOCITY_LIMIT')
    if np.linalg.norm(omega)>angular_cap:omega *= angular_cap/np.linalg.norm(omega)
    return stamp, session, float(np.clip(linear,-linear_cap,linear_cap)), omega


def project(core, params, values, q, wrench, counter, now_ns, *, dual_hold=False):
    stamp, _, linear, omega_cup = demand(values, now_ns, params, dual_hold=dual_hold)
    if core.cfg['base_frame'] != params['reference_frame'] or core.cfg['sensor_frame'] != params['input_frame']:
        raise ValueError('RPZ_FRAME_MISMATCH')
    if not isinstance(counter,int) or not 0<=counter<=0xffffffff:
        raise ValueError('BAD_SAMPLE_COUNTER')
    if core.previous_counter is not None and counter<=core.previous_counter:
        raise ValueError('SAMPLE_COUNTER_DISCONTINUITY')
    q0 = core.chain.validate(q)
    t0,jac = core.chain.fk_jacobian(q0)
    sensor,_ = core.sensor.fk_jacobian(q0)
    w = array(wrench,6,'net_wrench')
    r_sc = array(params['r_sc_m'],3,'r_sc')
    r_cs = Rotation.from_quat(params['q_c_s_xyzw']).as_matrix()
    cup_r = sensor[:3,:3] @ r_cs.T
    cup_p = sensor[:3,3] + sensor[:3,:3] @ r_sc
    cup_force = r_cs @ w[:3]
    cup_torque = r_cs @ (w[3:] - np.cross(r_sc,w[:3]))
    force_for_guard = cup_force.copy()
    compression = params['policy']['axial_force_sign']*cup_force[2]
    if values.get('valve_notified') == 'true' and compression < 0:
        tensile_limit = float(values['valve_tension_limit_n'])
        if not np.isfinite(tensile_limit) or not 0 < tensile_limit or -compression > tensile_limit:
            raise ValueError('VALVE_TENSION_LIMIT')
        force_for_guard[2] = 0.
    if (np.linalg.norm(force_for_guard)>params['forward']['force_limit_n'] or
            np.linalg.norm(cup_torque)>params['policy']['moment_norm_max']):
        raise ValueError('WRENCH_LIMIT')
    axis = array(params['forward']['axis_reference'],3,'heading')
    axis /= np.linalg.norm(axis)
    omega = cup_r @ omega_cup
    # v_cup = v_tcp + omega cross (p_cup-p_tcp); preserve the A10 cup origin.
    requested = np.r_[axis*linear - np.cross(omega,cup_p-t0[:3,3]),omega]
    if np.linalg.svd(jac,compute_uv=False)[-1] < core.minimum_sigma:
        raise ValueError('SINGULARITY')
    dq = jac.T @ np.linalg.solve(jac@jac.T+core.dls**2*np.eye(6),requested)
    dq /= max(1.,float(np.max(np.abs(dq)/core.speed)))
    travel = dq*core.horizon
    room = np.where(travel>=0,core.chain.upper-q0,q0-core.chain.lower)
    ratio = np.divide(room,np.abs(travel),out=np.ones_like(room),where=np.abs(travel)>0)
    dq *= max(0.,min(1.,float(np.min(ratio))))
    q1 = q0+dq*core.horizon
    t1,j1 = core.chain.fk_jacobian(q1)
    achieved = j1@dq
    force = sensor[:3,:3]@w[:3]
    torque = sensor[:3,:3]@w[3:]-np.cross(t0[:3,3]-sensor[:3,3],force)
    core.sequence += 1
    result = Result(core.arm,core.session,core.sequence,counter,stamp,
        stamp+round(core.horizon*1e9),stamp+round(core.age*1e9),
        core.cfg['base_frame'],core.cfg['tcp_frame'],core.model_id,core.config_id,
        core.cfg['calibration_id'],core.cfg['payload_id'],True,'VALID',list(core.chain.names),
        q0.tolist(),q1.tolist(),dq.tolist(),t0[:3,3].tolist(),Rotation.from_matrix(t0[:3,:3]).as_quat().tolist(),
        t1[:3,3].tolist(),Rotation.from_matrix(t1[:3,:3]).as_quat().tolist(),(t1[:3,3]-t0[:3,3]).tolist(),
        Rotation.from_matrix(t1[:3,:3]@t0[:3,:3].T).as_euler('xyz').tolist(),
        achieved[:3].tolist(),achieved[3:].tolist(),np.r_[force,torque].tolist(),requested.tolist(),
        not np.allclose(achieved,requested,rtol=0.,atol=1e-6))
    validated = validate(result,core,now_ns)
    core.previous_counter=counter
    return validated
