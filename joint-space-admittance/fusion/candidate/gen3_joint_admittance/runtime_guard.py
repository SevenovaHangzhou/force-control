"""运行时保护：时间戳与会话、模型版本锁、控制权租约、看门狗，以及由它们合成的“本周期最多允许做什么”。

本模块不申请控制权、不切换控制模式、不启停任何服务，也不产生运动指令。它只回答两个问题：
    1. 这一帧数据能不能用（TimeGuard、ModelLock）；
    2. 这一周期允许到哪一级动作，是否必须退回保持（Supervisor）。
时间戳和会话的检查规则沿用 Codex 的 shadow_estimator / stream_guard：过旧、来自未来、不递增、会话变化都按无效处理。
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import hashlib
import json
import math
from typing import Mapping, Sequence


class Permit(IntEnum):
    """关节链这一周期最多允许的动作。数值越大允许得越多。
    能不能发批次是另一回事：由租约是否有效决定（Decision.publish）。末端导纳能不能开也是另一回事（Decision.cartesian）。"""
    NONE = 0           # 关节链只出影子结论，不影响运动
    PAUSE_STOP = 2     # 连杆接触可以暂停任务、停止并锁存
    JOINT_YIELD = 3    # 允许已准入的关节退让
    NULL_YIELD = 4     # 允许让肘（会带动没有力矩通道的关节，需单独准入）


# ---------------------------------------------------------------- 时间戳与会话
@dataclass
class TimeCheck:
    ok: bool
    reason: str
    dt: float | None = None          # 距上一帧的实际间隔（源端单调时钟）；本会话第一帧或断流后为 None
    session_changed: bool = False
    restarted: bool = False          # 本帧之前发生过会话变化或断流：依赖历史的状态（观测器、去抖）要复位


class TimeGuard:
    """对一路带时间戳的输入做准入。stamp 是源端单调时钟，now 是本进程读同一个时钟得到的当前时刻。"""
    def __init__(self, nominal_dt_s: float, max_age_s: float = 0.05, future_tolerance_s: float = 0.005,
                 max_gap_s: float | None = None):
        if not (nominal_dt_s > 0 and max_age_s > 0 and future_tolerance_s >= 0): raise ValueError('invalid time limits')
        self.nominal = float(nominal_dt_s); self.max_age = float(max_age_s); self.future = float(future_tolerance_s)
        self.max_gap = 2.5 * self.nominal if max_gap_s is None else float(max_gap_s)
        self.session = ''; self.last = None; self.late = 0; self.early = 0

    def reset(self):
        self.last = None

    def check(self, stamp_s, now_s, session) -> TimeCheck:
        if not isinstance(session, str) or not session:
            self.last = None
            return TimeCheck(False, 'MISSING_PRODUCER_INSTANCE')
        changed = session != self.session
        if changed: self.session = session; self.last = None
        if not (isinstance(stamp_s, (int, float)) and isinstance(now_s, (int, float))
                and math.isfinite(stamp_s) and math.isfinite(now_s)):
            self.last = None
            return TimeCheck(False, 'NONFINITE_TIME', session_changed=changed)
        age = now_s - stamp_s
        if age > self.max_age or age < -self.future:
            self.last = None
            return TimeCheck(False, 'STALE_OR_FUTURE_DATA', session_changed=changed)
        if self.last is not None and stamp_s <= self.last:
            return TimeCheck(False, 'SOURCE_TIME_NOT_INCREASING', session_changed=changed)
        dt = None if self.last is None else stamp_s - self.last
        self.last = stamp_s
        if dt is None:
            return TimeCheck(True, 'WARMUP', None, changed, True)
        if dt > self.max_gap:                      # 丢帧：这一帧可用，但历史不连续
            return TimeCheck(True, 'GAP', None, changed, True)
        if dt > 1.5 * self.nominal: self.late += 1
        elif dt < 0.5 * self.nominal: self.early += 1
        return TimeCheck(True, 'OK', dt, changed, False)


# ---------------------------------------------------------------- 版本锁
def sha256_json(value) -> str:
    return hashlib.sha256(json.dumps(value, sort_keys=True, ensure_ascii=False, separators=(',', ':')).encode('utf8')).hexdigest()


@dataclass(frozen=True)
class ModelLock:
    """冻结的一组版本。任何一项与运行时不一致，估计和控制都不成立。"""
    urdf_sha256: str             # 估计器实际加载的模型文本
    contract_sha256: str         # 通道契约文件
    params_sha256: str           # 连杆重力参数、阈值等数值配置

    @property
    def parameters_hash(self) -> str:
        return sha256_json([self.urdf_sha256, self.contract_sha256, self.params_sha256])

    def verify(self, runtime_urdf_sha256, loaded_urdf_sha256, loaded_contract_sha256) -> tuple[str, ...]:
        reasons = []
        if loaded_urdf_sha256 != self.urdf_sha256: reasons.append('LOADED_MODEL_HASH_MISMATCH')
        if loaded_contract_sha256 != self.contract_sha256: reasons.append('CHANNEL_CONTRACT_HASH_MISMATCH')
        if not runtime_urdf_sha256: reasons.append('RUNTIME_MODEL_HASH_MISSING')
        elif runtime_urdf_sha256 != self.urdf_sha256: reasons.append('RUNTIME_MODEL_HASH_MISMATCH')
        return tuple(reasons)


# ---------------------------------------------------------------- 控制权租约
class ControlLease:
    """控制权租约：谁、在哪一侧、绑定哪个控制器纪元、到什么时候为止，以及这段时间里允许什么：
        cartesian   末端导纳可以打开
        permit      关节链最多到哪一级
    租约有效本身就意味着“可以向 Rolling 发批次”（至少是保持和制动）。

    由现场操作者或上层任务发放和续期。本模块只检查，从不自己申请或续期；不续期就到期，到期即退回。"""
    def __init__(self):
        self.holder = None; self.side = None; self.permit = Permit.NONE; self.cartesian = False
        self.epoch = None; self.expires = -math.inf; self.ttl = 0.0; self.revoked = None

    def grant(self, holder: str, side: str, permit: Permit, controller_epoch: int, now_s: float, ttl_s: float,
              cartesian: bool = False):
        if not holder or side not in ('left', 'right', 'dual'): raise ValueError('invalid lease holder or side')
        if not (0 < ttl_s <= 5.0): raise ValueError('lease ttl must be within (0, 5] s')    # 必须靠心跳维持
        self.holder, self.side, self.permit, self.cartesian = holder, side, Permit(permit), bool(cartesian)
        self.epoch = controller_epoch; self.ttl = float(ttl_s); self.expires = now_s + ttl_s; self.revoked = None

    def renew(self, holder: str, now_s: float) -> bool:
        """心跳。持有者不符、已撤销或已到期的租约不能续。"""
        if holder != self.holder or self.revoked or now_s > self.expires: return False
        self.expires = now_s + self.ttl
        return True

    def revoke(self, reason: str):
        self.revoked = reason or 'REVOKED'; self.expires = -math.inf

    def check(self, now_s: float, controller_epoch, side: str) -> tuple[bool, str]:
        if self.holder is None: return False, 'NO_LEASE'
        if self.revoked: return False, f'LEASE_REVOKED:{self.revoked}'
        if now_s > self.expires: return False, 'LEASE_EXPIRED'
        if controller_epoch != self.epoch: return False, 'LEASE_EPOCH_MISMATCH'
        if self.side not in (side, 'dual'): return False, 'LEASE_SIDE_MISMATCH'
        return True, 'OK'


# ---------------------------------------------------------------- 看门狗
class Watchdog:
    """各路心跳。没喂过的也算超时。"""
    def __init__(self, timeouts_s: Mapping[str, float]):
        if not timeouts_s or any(not (t > 0) for t in timeouts_s.values()): raise ValueError('invalid watchdog timeouts')
        self.timeouts = dict(timeouts_s); self.last = {name: None for name in timeouts_s}

    def feed(self, name: str, now_s: float):
        if name not in self.timeouts: raise KeyError(name)
        self.last[name] = now_s

    def stale(self, now_s: float) -> tuple[str, ...]:
        return tuple(name for name, t in self.timeouts.items()
                     if self.last[name] is None or now_s - self.last[name] > t or now_s < self.last[name])


# ---------------------------------------------------------------- 合成
@dataclass(frozen=True)
class Decision:
    permit: Permit              # 关节链的许可
    state: str                  # SHADOW / ACTIVE / FALLBACK
    finalize: bool              # 为真：引擎应发制动终批并交还（tick(finalize=True)）
    degraded: bool              # 为真：关节链本周期没有有效结论，任务速度要限制
    cartesian: bool             # 末端导纳是否允许打开
    reasons: tuple[str, ...]

    @property
    def publish(self) -> bool:
        """这一周期能不能向 Rolling 发批次。退回时只发制动终批。"""
        return self.state == 'ACTIVE' or self.finalize


class Supervisor:
    """把租约、看门狗、版本锁和静态准入合成一个结论。

    状态：
        SHADOW    不发任何批次，引擎不要 arm（默认）
        ACTIVE    租约有效，各路心跳正常，版本一致：可以发批次
        FALLBACK  ACTIVE 期间任一条件失效后进入：制动、保持、交还；锁存，人工确认并重新发放租约后才回到 SHADOW
    看门狗的名字：
        'chain'       关节链有输出（任何结论都算，包括 UNKNOWN）
        'collision'   碰撞检查服务心跳
        'controller'  Rolling 控制器状态
    'chain' 超时不进入 FALLBACK，而是 degraded：连杆保护没有了，但末端导纳的其他保护还在，由上层决定是否继续。
    关节链的许可取租约、配置上限、链自身能力三者中最小的；degraded 时不超过 PAUSE_STOP。
    """
    def __init__(self, side: str, lease: ControlLease, watchdog: Watchdog, static_cap: Permit):
        self.side = side; self.lease = lease; self.watchdog = watchdog; self.static_cap = Permit(static_cap)
        self.state = 'SHADOW'; self.fallback_reasons: tuple[str, ...] = ()

    def acknowledge(self):
        """人工确认现场后调用。之后仍需重新发放租约。"""
        if self.state == 'FALLBACK': self.state = 'SHADOW'; self.fallback_reasons = ()

    def evaluate(self, now_s: float, controller_epoch, lock_reasons: Sequence[str] = (), chain_valid: bool = True,
                 chain_permit: Permit = Permit.NULL_YIELD) -> Decision:
        if self.state == 'FALLBACK':
            return Decision(Permit.NONE, 'FALLBACK', True, True, False, self.fallback_reasons)
        ok, lease_reason = self.lease.check(now_s, controller_epoch, self.side)
        stale = self.watchdog.stale(now_s)
        hard = [f'WATCHDOG:{name}' for name in stale if name != 'chain'] + list(lock_reasons)
        if not ok: hard.append(lease_reason)
        if hard:
            if self.state == 'ACTIVE':
                self.state = 'FALLBACK'; self.fallback_reasons = tuple(hard)
                return Decision(Permit.NONE, 'FALLBACK', True, True, False, tuple(hard))
            return Decision(Permit.NONE, 'SHADOW', False, False, False, tuple(hard))
        self.state = 'ACTIVE'
        degraded = 'chain' in stale or not chain_valid
        permit = min(self.lease.permit, self.static_cap, chain_permit)
        if degraded: permit = min(permit, Permit.PAUSE_STOP)
        reasons = (('WATCHDOG:chain',) if 'chain' in stale else ()) + (('CHAIN_INVALID',) if not chain_valid else ())
        return Decision(Permit(permit), 'ACTIVE', False, degraded, self.lease.cartesian, reasons)
