"""Synthetic numbers only, not field settings."""
import json
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from la77_net_wrench.leases import Leases
from la77_net_wrench.processing import configure
from la77_net_wrench.stream import PumpState, PublishClock, NotchBank


SHORT = dict(strategy='short_window', strategy_options=dict(
    frames=4, counter_step=1, max_gap_s=.05, max_speed_rad_s=.01,
    max_joint_delta_rad=.02, max_force_std_n=.2, max_torque_std_nm=.02))
BANK = dict(sample_hz=500, frequencies_hz=[45, 90], quality=8,
            counter_step=1, max_jitter_s=.0015)


def rows(n, start=1, value=3.):
    return dict(stamp_ns=np.arange(start, start+n)*2000000, counters=np.arange(start, start+n),
                raw_counts=np.full((n, 6), value*10000), joints=np.ones((n, 7)),
                velocities=np.zeros((n, 7)))


def short(config=SHORT):
    model = SimpleNamespace(bundle={'sides':{'right':{'raw_units_per_N_Nm':[10000]*6}}})
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/'stream.json'
        path.write_text(json.dumps(config))
        streams, pump, _ = configure(model, path, 0.)
    return streams['right'], pump


class StreamTest(unittest.TestCase):
    def test_lease_life(self):
        now = 0
        table = Leases(100, lambda: now)
        one = table.acquire('a','both')
        self.assertEqual(one, table.acquire('a','both'))
        with self.assertRaises(ValueError):
            table.acquire('a','right')
        two = table.acquire('b','right')
        self.assertEqual(table.count('right'),2)
        now = 90000000
        table.renew(two)
        now = 100000000
        self.assertTrue(table.expire())
        self.assertEqual(table.count('left'),0)
        with self.assertRaises(ValueError):
            table.renew(one)
        table.release(two)
        self.assertFalse(table.entries)

    def test_rate_and_gap(self):
        for hz, expected in [(0,500), (100,100), (123,123), (900,500)]:
            clock = PublishClock(hz)
            self.assertEqual(sum(clock.take(t*2000000) for t in range(500)),expected)
            self.assertTrue(clock.take(999999999999))
        for hz in (-1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                PublishClock(hz)

    def test_notch_cascade_and_bypass(self):
        bank = NotchBank(**BANK)
        pump = PumpState(6)
        pump.update(0,True)
        t = np.arange(2500)/500
        x = 20 + np.sin(2*np.pi*45*t)+.5*np.cos(2*np.pi*90*t)
        out = np.asarray([bank.apply(i*2000000,i,np.full(6,f),pump) for i,f in enumerate(x)])
        np.testing.assert_allclose(out[1000:],20,atol=1e-7)
        original = np.arange(6.)
        self.assertIs(bank.apply(5000000000,2501,original,pump),original)
        self.assertEqual(bank.status,'SAMPLE_GAP')
        pump.update(5000000000,False)
        self.assertIs(bank.apply(5002000000,2502,original,pump),original)
        self.assertEqual(bank.status,'PUMP_OFF')
        bank.apply(12000000000,2503,original,pump)
        self.assertEqual(bank.status,'PUMP_UNKNOWN')
        pump.update(13000000000,True)
        np.testing.assert_equal(bank.apply(13000000000,2504,original,pump),original)

    def test_short_uses_raw_mean_no_gravity(self):
        p,_ = short()
        self.assertEqual(list(p.process(rows(4),None)),[])
        self.assertTrue(p.strategy.begin(0,None))
        data=rows(5)
        data['raw_counts'][:,0] += np.arange(5)*100
        out=list(p.process(data,None))
        self.assertEqual(len(out),1)
        np.testing.assert_allclose(out[0][1],[.025,0,0,0,0,0])
        self.assertFalse(p.strategy.begin(10000000,None))
        data=rows(1,6)
        data['joints'][0,3]+=.03
        self.assertFalse(list(p.process(data,None)))
        self.assertEqual(p.strategy.status,'OUTSIDE_ZERO_POSE')
        self.assertFalse(list(p.process(rows(1,7),None)))
        self.assertTrue(p.strategy.begin(14000000,None))
        self.assertEqual(len(list(p.process(rows(5,8),None))),1)
        p.reset()
        self.assertFalse(p.strategy.ready)

    def test_bad_tare(self):
        for field,value,reason in [('raw_counts',100000,'TARE_NOISY'),('counters',30,'SAMPLE_GAP'),
                                   ('velocities',.1,'TARE_MOVING')]:
            p,_=short()
            p.strategy.begin(0,None)
            data=rows(5)
            data[field][2]=value
            self.assertFalse(list(p.process(data,None)))
            self.assertEqual(p.strategy.status,reason)

    def test_configuration(self):
        with self.assertRaises(ValueError):
            short({'strategy':'unknown'})
        for fs in ([],[250],[50,50]):
            with self.assertRaises(ValueError):
                NotchBank(**dict(BANK,frequencies_hz=fs))
        p,pump=short(dict(SHORT,notch=dict(BANK,frequencies_hz={'right':[45,90]},
                            pump_timeout_s=.05,pump_topic='/test_pump')))
        self.assertFalse(p.strategy.begin(0,pump))
        pump.update(0,True)
        p.strategy.begin(0,pump)
        list(p.process(rows(2),pump))
        pump.update(5000000,False)
        list(p.process(rows(2,3),pump))
        self.assertEqual(p.strategy.status,'TARE_PUMP_CHANGED')


if __name__ == '__main__':
    unittest.main()
