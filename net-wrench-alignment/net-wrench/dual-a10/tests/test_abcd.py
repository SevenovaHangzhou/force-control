"""Use only synthetic rows here. replay_abcd.py checks the original, local coefficients."""
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from la77_net_wrench.abcd import METHODS, load_archive, VERSION
from la77_net_wrench.processing import configure
from test_stream import rows


def batch(first=1, n=5, value=3.):
    r=rows(n,first,value)
    r['positions']={'updown':np.zeros(n)}
    return r


def model():
    s={'raw_units_per_N_Nm':[10000.]*6}
    g=SimpleNamespace(gravity=lambda pos: np.tile([0.,0.,-9.80665],(len(pos['updown']),1)))
    return SimpleNamespace(bundle={'sides':{'right':s}},gravity={'right':g})


def frozen():
    static = dict(kind='harmonic',mean=np.zeros(18),scale=np.ones(18),
                  coefficient=np.vstack((np.arange(6.),np.zeros((17,6)))))
    return {'static':{'right':{'model':static}},'protocol':{'raw_units_per_N_Nm':[10000.]*6},
            'wrist':{'right':{'gravity_scale':9.80665,'coefficient':np.ones((9,6))}}}


class ABCDTest(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path=Path(tmp.name)/'config.json'

    def start(self, name):
        limits=dict(duration_s=.004,counter_step=1,max_gap_s=.01,max_speed_rad_s=.02,
                    max_joint_span_rad=.002,max_lift_span_m=.001)
        self.path.write_text(json.dumps(dict(strategy=name,abcd=dict(archive='test.zip',reference=limits))))
        with patch('la77_net_wrench.processing.load_archive',return_value=frozen()):
            return configure(model(),self.path,0.)[0]['right']

    def test_cold_selection_and_batch_boundary(self):
        for name in METHODS:
            with self.subTest(method=name):
                p=self.start(name)
                self.path.write_text('{"strategy":"profile"}')
                self.assertEqual(p.strategy.name,name)
                if name=='A':
                    self.assertFalse(p.strategy.begin(0,None))
                    items=list(p.process(batch(),None))
                    self.assertEqual(len(items),5)
                    np.testing.assert_allclose(items[0][1],3-np.arange(6))
                    continue
                self.assertEqual(list(p.process(batch(),None)),[])
                self.assertTrue(p.strategy.begin(10000000,None))
                self.assertEqual(list(p.process(batch(6,2),None)),[])
                out=list(p.process(batch(8,3),None))
                self.assertEqual(len(out),2)
                self.assertEqual(out[0][0],18000000)
                want=np.array([0,0,0,0,-1,-2]) if name=='D' else np.zeros(6)
                np.testing.assert_allclose(out[0][1],want,atol=1e-12)
                self.assertTrue(p.strategy.begin(20000000,None))
                out=list(p.process(batch(11,value=4.),None))
                np.testing.assert_allclose(out[2][1][:3],1.,atol=1e-12)
                np.testing.assert_allclose(out[3][1][:3],0.,atol=1e-12)
                p.reset()
                self.assertFalse(p.strategy.ready)
                self.assertIsNone(p.strategy.anchor)

    def test_bad_refresh_retains_old_anchor(self):
        for key in ['joints','velocities','positions','counters']:
            p=self.start('D')
            p.strategy.begin(0,None)
            list(p.process(batch(),None))
            anchor=p.strategy.anchor.copy()
            p.strategy.begin(10000000,None)
            r=batch(6,value=4.)
            if key=='positions':
                r[key]['updown'][1]=.1
            else:
                r[key][1]=.1
            out=list(p.process(r,None))
            self.assertEqual(len(out),5)
            self.assertTrue(p.strategy.ready)
            self.assertIsNone(p.strategy.start)
            np.testing.assert_array_equal(p.strategy.anchor,anchor)
            self.assertIn(p.strategy.status,['REFERENCE_MOVING','REFERENCE_GAP'])

    def test_does_not_use_profile_if_zip_missing(self):
        self.start('D')
        with self.assertRaises(FileNotFoundError):
            configure(model(),self.path,0.)

    def test_hash_mismatch(self):
        from zipfile import ZipFile
        with ZipFile(self.path,'w') as archive:
            archive.writestr(VERSION+'/frozen/protocol.json','{}')
        with self.assertRaisesRegex(ValueError,'ABCD_HASH_MISMATCH'):
            load_archive(self.path, model())


if __name__=='__main__':
    unittest.main()
