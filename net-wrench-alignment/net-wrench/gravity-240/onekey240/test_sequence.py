"""No ROS, hardware or motion. Check delegation order with staged failure injection."""
from contextlib import contextmanager
from pathlib import Path
import hashlib
import unittest
import json
import tempfile
import sys
from unittest.mock import Mock
from sequence import route, service_decision, verify_output, run_chain

ROOT = Path(__file__).resolve().parent


class Chain(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        d = self.run_dir = Path(directory.name)
        for f in ('raw','plan','scan'):
            (d/f).mkdir()
        for f in ('raw','scan'):
            (d/f/'completed.json').write_text(json.dumps(dict(completed=True,diagnostic_only=False)))
        (d/'raw/source.json').write_text(json.dumps(dict(source_session='one')))
        windows=[]
        plan = [dict(id=i,source_pose_id=i%240) for i in range(256)]
        for arm in ('left','right'):
            (d/'plan'/(arm+'-plan.json')).write_text(json.dumps(dict(targets=plan)))
            for item in plan:
                windows.append(dict(side=arm,pose_id=item['id'],data_valid=True,data_file='sample'))
        (d/'raw/sample').touch()
        (d/'raw/live-report.json').write_text(json.dumps(dict(windows=windows,producer_sessions=['one'],
                                                              ring_gaps=0,invalid_cycles=0)))
        self.hw=Mock()
        self.hw.plan.return_value='enter30'
        self.hw.new_scan.return_value=d
        self.hw.scan_session.side_effect=self.record
        self.hw.record.side_effect=self.record
        self.closed=0

    @contextmanager
    def record(self,*args):
        try:
            yield
        finally:
            self.closed+=1

    def execute(self,mode='all'):
        return run_chain(self.hw,mode,lambda *args:None)

    def test_success(self):
        self.assertEqual(self.execute(),self.run_dir)
        calls=[c[0] for c in self.hw.method_calls if c[0]!='check_cancel']
        self.assertEqual(calls,['prepare','plan','confirm','ensure_server','recheck','enter',
                         'scan_session','new_scan','generate','recheck','record','wait_ready',
                         'execute','finish_recording','analyze'])
        self.assertEqual(self.closed,2)

    def test_skip(self):
        self.hw.plan.return_value='at_tcp'
        self.execute()
        self.hw.enter.assert_not_called()
        self.hw.execute.assert_called_once()

    def test_check(self):
        self.execute('check')
        for c in ('confirm','ensure_server','enter','record','execute'):
            getattr(self.hw,c).assert_not_called()

    def test_abort_before_scan(self):
        for method in ['prepare','plan','confirm','ensure_server','recheck','enter','new_scan','generate','wait_ready']:
            with self.subTest(method=method):
                self.hw.reset_mock()
                getattr(self.hw,method).side_effect=RuntimeError('fault')
                with self.assertRaisesRegex(RuntimeError,'fault'):
                    self.execute()
                getattr(self.hw,method).side_effect=None
                self.hw.execute.assert_not_called()
                self.hw.analyze.assert_not_called()

    def test_cancel_motion(self):
        self.hw.execute.side_effect=KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.execute()
        self.assertEqual(self.closed,2)
        self.hw.execute.assert_called_once()
        self.hw.analyze.assert_not_called()

    def test_missing_window(self):
        (self.run_dir/'raw/sample').unlink()
        with self.assertRaises(RuntimeError):
            self.execute()
        self.hw.analyze.assert_not_called()

    def test_start_state(self):
        self.assertEqual(route(True,False,False),'at_tcp')
        self.assertEqual(route(False,True,False),'enter30')
        self.assertEqual(route(False,False,True),'align10')
        with self.assertRaises(RuntimeError):route(False,False,False)
        with self.assertRaises(RuntimeError):route(False,True,True)

    def test_server_identity(self):
        self.assertEqual(service_decision(0,0,0,False),'absent')
        self.assertEqual(service_decision(1,1,1,True),'reuse')
        self.assertEqual(service_decision(1,0,0,False),'partial')
        with self.assertRaises(RuntimeError):service_decision(2,1,1,True)

    def test_offline_proof(self):
        proof=json.loads((ROOT/'offline-proof.json').read_text())
        path=ROOT/'overlay/integ_operator_web/cartesian/real_distance.py'
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),proof['real_distance_sha256'])
        self.assertGreater(proof['entry']['info']['distance_mm'],900)
        self.assertEqual(proof['subsequent_scan']['total_windows_per_arm'],256)


if __name__=='__main__':
    unittest.main()
