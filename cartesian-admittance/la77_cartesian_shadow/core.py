"""SI units. A prediction has no command authority."""
import math
from dataclasses import dataclass

ZERO = (0.,)*6
ARMS = {'left': ('2640142', 3.0088495963570243),
        'right': ('2640145', 2.988207800976722)}


def tool_wrench(s):
    # p(sensor->tool0) in sensor axes. M_t = R_ts (M_s - p x F_s).
    x, y, z, a, b, c = s
    return -y, x, z, -b + .1172*x, a + .1172*y, c


def limit(v, cap):
    n = math.hypot(*v)
    return tuple(x*cap/n for x in v) if n > cap else v


@dataclass(frozen=True)
class Parameters:
    mass: float
    damping: float
    stiffness: float
    deadband: float
    speed: float
    accel: float
    travel: float


# Shadow tuning only. Translation and rotation use independent radial bounds.
LINEAR = Parameters(6., 140., 350., 7., .03, .12, .03)
ANGULAR = Parameters(.18, 4., 18., 1.2, .10, .5, math.radians(3))


def step(pos, velocity, load, p, dt):
    magnitude = math.hypot(*load)
    gain = max(0., 1.-p.deadband/magnitude) if magnitude else 0.
    # Fixed 3-vectors: avoid six generator/zip pairs per two-axis-group update.
    mass, damping, stiffness = p.mass, p.damping, p.stiffness
    px, py, pz = pos
    vx, vy, vz = velocity
    ax, ay, az = limit(((load[0]*gain-damping*vx-stiffness*px)/mass,
                        (load[1]*gain-damping*vy-stiffness*py)/mass,
                        (load[2]*gain-damping*vz-stiffness*pz)/mass), p.accel)
    v = limit((vx+ax*dt, vy+ay*dt, vz+az*dt), p.speed)
    x = px+v[0]*dt, py+v[1]*dt, pz+v[2]*dt
    if math.hypot(*x) > p.travel:
        x = limit(x, p.travel)
        outward = max(0., sum(i*j for i,j in zip(x,v))/(p.travel**2))
        v = tuple(u-outward*r for u,r in zip(v,x))
    return x, v


class Channel:
    def __init__(self, side):
        self.side = side
        self.frame = side+'_ft_sensor_link'
        self.state = 'STANDBY'
        self.reason = ''
        self.x = self.v = self.filtered = ZERO
        self.status = {}
        self.last_stamp = self.receipt = None
        self.ready_since = None
        self.session = None
        self.zero_until = None
        self.last = ZERO

    def invalidate(self, why):
        self.ready_since = None
        if self.state in ('ACTIVE','FROZEN'):
            self.state, self.reason = 'FAULT', why
            self.v = ZERO
        elif self.state == 'STANDBY':
            self.reason = why

    def mark(self, key, ok, now):
        self.status[key] = (ok, now)
        if not ok:
            self.invalidate(key)

    def diagnostics(self, serial, fields, now, wall):
        try:
            expected, kg = ARMS[self.side]
            zero = int(fields['session_zero'])
            identity = (zero, fields['writer_pid'], fields['calibration_id'])
            ok = (serial == expected and fields['model_kind']=='physical'
                  and fields['tool_version']=='A10' and fields['source_valid']=='True'
                  and bool(fields['calibration_id']) and int(fields['writer_pid'])>0
                  and abs(float(fields['mass_kg'])-kg)<1.e-5
                  and 0 <= wall-zero < 5400_000_000_000)
            self.zero_until = now+(zero+5400_000_000_000-wall)*1e-9
            if self.session != identity:
                self.invalidate('session_changed')
                self.session = identity
        except (ValueError, KeyError, TypeError):
            ok = False
        self.mark('r6', ok, now)

    def healthy(self, now):
        if self.zero_until is not None and now>=self.zero_until:
            self.invalidate('expired_zero')
            return False
        for key, ttl in [('source_valid', .35), ('coverage_supported', .35), ('r6', 2.5)]:
            ok, t = self.status.get(key, (False, now))
            if not ok or not 0 <= now-t <= ttl:
                self.invalidate(key)
                return False
        if self.receipt is None or not 0 <= now-self.receipt <= .03:
            self.invalidate('sample_timeout')
            return False
        return True

    def command(self, action, now):
        if action == 'exit':
            if self.state == 'FAULT':
                return False
            self.state, self.v = 'EXIT', ZERO
        elif action == 'reset' and self.state in ('FAULT', 'EXIT'):
            self.__init__(self.side)
        elif action == 'freeze' and self.state == 'ACTIVE' and self.healthy(now):
            self.state, self.v = 'FROZEN', ZERO
        elif action == 'activate' and self.state == 'STANDBY' and self.healthy(now):
            if self.ready_since is None or now-self.ready_since < 1.:
                return False
            self.state, self.reason = 'ACTIVE', ''
            self.filtered = ZERO
        else:
            return False
        return True

    def sample(self, stamp, wall, now, frame, s):
        if frame != self.frame or len(s)!=6 or not all(map(math.isfinite,s)):
            self.invalidate('frame_or_value')
            return
        if not -2_000_000 <= wall-stamp <= 30_000_000:
            self.invalidate('source_age')
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.invalidate('nonmonotonic')
            return
        dt = (stamp-self.last_stamp)*1e-9 if self.last_stamp is not None else 0.
        if self.receipt is not None and (dt>.02 or now-self.receipt>.03):
            self.invalidate('gap')
        self.last_stamp, self.receipt = stamp, now
        self.last = s
        force = math.hypot(s[0], s[1], s[2])
        moment = math.hypot(s[3], s[4], s[5])
        if force >= 30 or moment >= 12:
            self.invalidate('overload')
            return
        if not self.healthy(now):
            return
        if self.state == 'STANDBY':
            if force<=5 and moment<=1:
                if self.ready_since is None:
                    self.ready_since = now
                self.reason = ''
            else:
                self.invalidate('baseline')
            return
        if self.state == 'FROZEN':
            return self.x
        if self.state != 'ACTIVE':
            return
        alpha = -math.expm1(-2*math.pi*20*dt)
        self.filtered = tuple(y+alpha*(u-y) for u,y in zip(tool_wrench(s),self.filtered))
        xyz, v = step(self.x[:3], self.v[:3], self.filtered[:3], LINEAR, dt)
        rpy, w = step(self.x[3:], self.v[3:], self.filtered[3:], ANGULAR, dt)
        self.x, self.v = xyz+rpy, v+w
        return self.x
