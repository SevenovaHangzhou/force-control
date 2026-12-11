"""时间戳与会话、版本锁、控制权租约、看门狗、监督器。"""
import math

import pytest

from gen3_joint_admittance.runtime_guard import (ControlLease, ModelLock, Permit, Supervisor, TimeGuard, Watchdog)


def test_time_guard_accepts_jitter_and_reports_real_dt():
    g = TimeGuard(0.02)
    assert g.check(10.00, 10.002, 's').reason == 'WARMUP'
    c = g.check(10.026, 10.028, 's'); assert c.ok and c.dt == pytest.approx(0.026) and not c.restarted
    c = g.check(10.040, 10.041, 's'); assert c.ok and c.dt == pytest.approx(0.014)
    c = g.check(10.080, 10.081, 's'); assert c.ok and c.dt == pytest.approx(0.040)      # 丢一帧：仍可用，按实际间隔
    c = g.check(10.200, 10.201, 's'); assert c.ok and c.reason == 'GAP' and c.dt is None and c.restarted


@pytest.mark.parametrize('stamp, now, session, reason', [
    (10.0, 10.2, 's', 'STALE_OR_FUTURE_DATA'),
    (10.5, 10.0, 's', 'STALE_OR_FUTURE_DATA'),
    (math.nan, 10.0, 's', 'NONFINITE_TIME'),
    (10.0, 10.0, '', 'MISSING_PRODUCER_INSTANCE'),
])
def test_time_guard_rejects(stamp, now, session, reason):
    g = TimeGuard(0.02); g.check(9.98, 9.981, 's')
    c = g.check(stamp, now, session); assert not c.ok and c.reason == reason


def test_time_guard_non_increasing_and_session_change():
    g = TimeGuard(0.02); g.check(10.0, 10.001, 'a'); g.check(10.02, 10.021, 'a')
    assert g.check(10.02, 10.03, 'a').reason == 'SOURCE_TIME_NOT_INCREASING'
    c = g.check(10.04, 10.041, 'b'); assert c.ok and c.session_changed and c.restarted and c.dt is None


def test_model_lock():
    lock = ModelLock('u', 'c', 'p')
    assert lock.verify('u', 'u', 'c') == ()
    assert lock.verify('x', 'u', 'c') == ('RUNTIME_MODEL_HASH_MISMATCH',)
    assert lock.verify('', 'u', 'c') == ('RUNTIME_MODEL_HASH_MISSING',)
    assert set(lock.verify('u', 'y', 'z')) == {'LOADED_MODEL_HASH_MISMATCH', 'CHANNEL_CONTRACT_HASH_MISMATCH'}
    assert lock.parameters_hash != ModelLock('u', 'c', 'p2').parameters_hash


def test_lease_needs_heartbeat_and_matching_epoch():
    lease = ControlLease()
    assert lease.check(0.0, 7, 'left') == (False, 'NO_LEASE')
    with pytest.raises(ValueError): lease.grant('op', 'left', Permit.JOINT_YIELD, 7, 0.0, 60.0)     # 不允许长租约
    lease.grant('op', 'left', Permit.JOINT_YIELD, 7, 0.0, 0.5)
    assert lease.check(0.4, 7, 'left') == (True, 'OK') and lease.permit == Permit.JOINT_YIELD and not lease.cartesian
    assert lease.check(0.4, 8, 'left')[1] == 'LEASE_EPOCH_MISMATCH'
    assert lease.check(0.4, 7, 'right')[1] == 'LEASE_SIDE_MISMATCH'
    assert not lease.renew('someone-else', 0.4)
    assert lease.renew('op', 0.4) and lease.check(0.8, 7, 'left')[1] == 'OK'
    assert lease.check(1.0, 7, 'left')[1] == 'LEASE_EXPIRED' and not lease.renew('op', 1.0)        # 到期后不能续
    lease.grant('op', 'left', Permit.JOINT_YIELD, 7, 2.0, 0.5); lease.revoke('operator')
    assert lease.check(2.1, 7, 'left')[1] == 'LEASE_REVOKED:operator'


def _supervisor(cap=Permit.NULL_YIELD):
    lease = ControlLease(); dog = Watchdog({'chain': 0.1, 'collision': 0.2, 'controller': 0.2})
    return Supervisor('left', lease, dog, cap), lease, dog


def test_supervisor_stays_shadow_without_lease_or_heartbeats():
    sup, lease, dog = _supervisor()
    d = sup.evaluate(1.0, 7); assert d.permit == Permit.NONE and d.state == 'SHADOW' and not d.finalize and not d.publish
    lease.grant('op', 'left', Permit.NULL_YIELD, 7, 1.0, 0.5)
    d = sup.evaluate(1.0, 7); assert d.state == 'SHADOW' and 'WATCHDOG:collision' in d.reasons and not d.publish   # 心跳从没来过


def test_lease_separates_publishing_cartesian_and_joint_permit():
    """租约有效就可以发批次；末端导纳和关节链的许可各自单列。关节链只做影子时，末端导纳照样可以开。"""
    sup, lease, dog = _supervisor()
    for name in ('chain', 'collision', 'controller'): dog.feed(name, 0.0)
    lease.grant('op', 'left', Permit.NONE, 7, 0.0, 0.5, cartesian=True)
    d = sup.evaluate(0.01, 7); assert d.state == 'ACTIVE' and d.publish and d.cartesian and d.permit == Permit.NONE
    lease.grant('op', 'left', Permit.JOINT_YIELD, 7, 0.02, 0.5)
    d = sup.evaluate(0.03, 7); assert d.publish and not d.cartesian and d.permit == Permit.JOINT_YIELD
    assert 'HOLD' not in Permit.__members__


def test_supervisor_fallback_is_latched():
    sup, lease, dog = _supervisor()
    lease.grant('op', 'left', Permit.NULL_YIELD, 7, 1.0, 0.5)
    for name in ('chain', 'collision', 'controller'): dog.feed(name, 1.0)
    d = sup.evaluate(1.01, 7); assert d.state == 'ACTIVE' and d.permit == Permit.NULL_YIELD and not d.degraded
    for name in ('chain', 'collision', 'controller'): dog.feed(name, 1.6)
    d = sup.evaluate(1.6, 7); assert d.state == 'FALLBACK' and d.finalize and d.publish and d.permit == Permit.NONE and d.reasons == ('LEASE_EXPIRED',)
    lease.grant('op', 'left', Permit.NULL_YIELD, 7, 1.7, 0.5)          # 重新发放租约也不够，必须先人工确认
    assert sup.evaluate(1.71, 7).state == 'FALLBACK'
    sup.acknowledge()
    for name in ('chain', 'collision', 'controller'): dog.feed(name, 1.72)
    assert sup.evaluate(1.72, 7).state == 'ACTIVE'


@pytest.mark.parametrize('stale, expected_state', [('collision', 'FALLBACK'), ('controller', 'FALLBACK')])
def test_supervisor_hard_watchdogs(stale, expected_state):
    sup, lease, dog = _supervisor()
    lease.grant('op', 'left', Permit.NULL_YIELD, 7, 0.0, 5.0)
    for name in ('chain', 'collision', 'controller'): dog.feed(name, 0.0)
    assert sup.evaluate(0.05, 7).state == 'ACTIVE'
    for name in ('chain', 'collision', 'controller'):
        if name != stale: dog.feed(name, 1.0)
    d = sup.evaluate(1.0, 7); assert d.state == expected_state and f'WATCHDOG:{stale}' in d.reasons


def test_supervisor_degrades_when_chain_is_silent_or_invalid():
    sup, lease, dog = _supervisor()
    lease.grant('op', 'left', Permit.NULL_YIELD, 7, 0.0, 5.0)
    for name in ('chain', 'collision', 'controller'): dog.feed(name, 0.0)
    d = sup.evaluate(0.05, 7, chain_valid=False); assert d.state == 'ACTIVE' and d.degraded and d.permit == Permit.PAUSE_STOP
    dog.feed('collision', 1.0); dog.feed('controller', 1.0)
    d = sup.evaluate(1.0, 7); assert d.state == 'ACTIVE' and d.degraded and 'WATCHDOG:chain' in d.reasons
    d = sup.evaluate(1.0, 7, lock_reasons=('RUNTIME_MODEL_HASH_MISMATCH',)); assert d.state == 'FALLBACK'


def test_supervisor_static_cap_and_epoch_change():
    sup, lease, dog = _supervisor(cap=Permit.PAUSE_STOP)
    lease.grant('op', 'left', Permit.NULL_YIELD, 7, 0.0, 5.0)
    for name in ('chain', 'collision', 'controller'): dog.feed(name, 0.0)
    assert sup.evaluate(0.01, 7).permit == Permit.PAUSE_STOP
    d = sup.evaluate(0.02, 8); assert d.state == 'FALLBACK' and d.reasons == ('LEASE_EPOCH_MISMATCH',)
