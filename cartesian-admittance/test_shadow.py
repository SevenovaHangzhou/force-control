import math
import unittest
import tempfile
from pathlib import Path
from la77_cartesian_shadow.core import Channel, ARMS, ZERO, tool_wrench
from la77_cartesian_shadow.model import quaternion, check_model

BASE = 1797163446479950698


class Rig:
    def __init__(self, side='left'):
        self.c = Channel(side)
        self.i = 0
        self.serial, mass = ARMS[side]
        self.fields = dict(writer_pid='110',session_zero=str(BASE),calibration_id='A10',
                           model_kind='physical',tool_version='A10',source_valid='True',
                           mass_kg=str(mass))

    def tick(self, load=ZERO, covered=True):
        self.i += 1
        self.ns = BASE+self.i*2000000
        self.t = self.i/500
        self.c.mark('source_valid',True,self.t)
        self.c.mark('coverage_supported',covered,self.t)
        self.c.diagnostics(self.serial,self.fields,self.t,self.ns)
        return self.c.sample(self.ns,self.ns,self.t,self.c.frame,load)

    def start(self):
        for _ in range(511):
            self.tick()
        if not self.c.command('activate',self.t):
            raise AssertionError(self.c.reason)
        return self


def sensor(axis, amp):
    a = [0.]*6
    a[axis] = amp
    x,y,z,r,p,w = a
    return y,-x,z,p+.1172*x,-r+.1172*y,w


class Tests(unittest.TestCase):
    def test_return_profile(self):
        from la77_cartesian_shadow.core import RETURN_LINEAR
        r = Rig()
        r.c = Channel('left',linear=RETURN_LINEAR)
        r.start()
        for _ in range(500):
            x = r.tick(sensor(0,20))
        self.assertGreater(x[0], .035)
        for _ in range(500):
            x = r.tick()
        self.assertLess(math.hypot(*x[:3]),.001)
        self.assertTrue(r.c.command('exit',r.t))
        self.assertTrue(r.c.command('reset',r.t))
        self.assertEqual(r.c.linear.damping,100)
        self.assertEqual(Rig().c.linear.damping,140)

    def test_lever(self):
        self.assertEqual(tool_wrench((10,0,0,0,1.172,0)),(0,10,0,0,0,0))
        self.assertEqual(tool_wrench((0,10,0,-1.172,0,0)),(-10,0,0,0,0,0))

    def test_rotation(self):
        x,y,z,w = quaternion(0,0,math.pi/2)
        self.assertAlmostEqual(z,math.sqrt(.5))
        self.assertAlmostEqual(w,z)

    def test_bad_model(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'bad.xml'
            path.write_text('<robot/>')
            with self.assertRaises(ValueError):
                check_model(path)

    def test_deadband(self):
        r = Rig().start()
        for _ in range(600):
            self.assertEqual(r.tick((0,0,7,0,0,1.2)), ZERO)

    def test_reject_bad_coverage(self):
        r = Rig()
        for _ in range(600):
            self.assertIsNone(r.tick(covered=False))
        self.assertFalse(r.c.command('activate',r.t))

    def test_wrong_identity(self):
        r = Rig().start()
        r.serial = '2640145'
        self.assertIsNone(r.tick())
        self.assertEqual(r.c.state,'FAULT')

    def test_expiry(self):
        r = Rig().start()
        r.fields['session_zero']=str(BASE-5400*10**9)
        self.assertIsNone(r.tick())
        self.assertEqual(r.c.state,'FAULT')

    def test_writer(self):
        r = Rig().start()
        r.fields['writer_pid']='999'
        self.assertIsNone(r.tick())
        self.assertEqual(r.c.reason,'session_changed')

    def test_fault_latches(self):
        r = Rig().start()
        r.c.healthy(r.t+.04)
        self.assertIsNone(r.tick())
        self.assertEqual(r.c.state,'FAULT')
        self.assertTrue(r.c.command('reset',r.t))
        self.assertFalse(r.c.command('activate',r.t))

    def test_freeze_exit(self):
        r=Rig().start()
        for _ in range(100):
            x=r.tick(sensor(2,15))
        self.assertTrue(r.c.command('freeze',r.t))
        self.assertEqual(x,r.tick(sensor(2,-15)))
        self.assertTrue(r.c.command('exit',r.t))
        self.assertIsNone(r.tick())

    def test_isolated(self):
        a,b=Rig().start(),Rig('right').start()
        self.assertIsNone(a.tick(covered=False))
        self.assertEqual(b.tick(),ZERO)
        self.assertEqual(a.c.state,'FAULT')

    def test_diagonal_return_equilibrium(self):
        r=Rig().start()
        load=(14,14,14,3,3,3)
        for _ in range(2000):
            x=r.tick(load)
        w=tool_wrench(load)
        self.assertGreater(math.hypot(*x[:3]),.03)
        self.assertGreater(math.hypot(*x[3:]),math.radians(3))
        self.assertAlmostEqual(math.hypot(*x[:3]),(math.hypot(*w[:3])-7)/350,5)
        self.assertAlmostEqual(math.hypot(*x[3:]),(math.hypot(*w[3:])-1.2)/18,5)
        for _ in range(2000):
            x=r.tick()
        self.assertLess(math.hypot(*x),1e-5)

    def test_unclipped_step(self):
        from la77_cartesian_shadow.core import step, LINEAR, ANGULAR
        for p,force in [(LINEAR,20.),(ANGULAR,3.)]:
            pos,vel=(.04,0,0),(.15,0,0)
            x,v=step(pos,vel,(force,0,0),p,.002)
            a=(force-p.deadband-p.damping*.15-p.stiffness*.04)/p.mass
            self.assertAlmostEqual(v[0],.15+.002*a)
            self.assertAlmostEqual(x[0],.04+.002*v[0])

    def test_hold_for_one_second(self):
        r = Rig()
        for _ in range(510):
            r.tick((0,0,5.1,0,0,0))
        r.tick()
        self.assertFalse(r.c.command('activate',r.t))


def directional(axis, sign, side):
    def check(self):
        r=Rig(side).start()
        for _ in range(500):
            x=r.tick(sensor(axis,sign*(12 if axis<3 else 2)))
        self.assertGreater(sign*x[axis],.01)
        self.assertLess(sum(abs(v) for i,v in enumerate(x) if i!=axis),1.e-10)
        for _ in range(1500):
            x=r.tick()
        self.assertLess(math.hypot(*x),1.e-5)
    return check


def bad(kind):
    def check(self):
        r=Rig().start()
        stamp=r.ns+2000000
        params=[stamp,stamp,r.t+.002,r.c.frame,ZERO]
        index,val={'duplicate':(0,r.ns),'wrong_side':(3,'right_ft_sensor_link'),
                   'nan':(4,(math.nan,)*6),'old':(1,stamp+31_000_000),
                   'overforce':(4,(30,0,0,0,0,0)),'overtorque':(4,(0,0,0,12,0,0))}[kind]
        params[index]=val
        self.assertIsNone(r.c.sample(*params))
        self.assertEqual(r.c.state,'FAULT')
    return check


for side in ARMS:
    for axis in range(6):
        for sign in (-1,1):
            setattr(Tests,f'test_{side}_{axis}_{sign}',directional(axis,sign,side))
for key in ['duplicate','wrong_side','nan','old','overforce','overtorque']:
    setattr(Tests,'test_'+key,bad(key))

if __name__ == '__main__':
    unittest.main()
