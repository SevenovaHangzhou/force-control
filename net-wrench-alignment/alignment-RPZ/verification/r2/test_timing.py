"""Deterministic deadline injection, no DDS or physical command output."""
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from admittance_pipeline.timing import CycleClock
from observe_timing import Summary

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'runtime'/'la77-rpz-direct.GPHEwAB5'))
import rpz_stream_bridge as bridge


class Deadlines(unittest.TestCase):
    def test_work_does_not_accumulate_drift(self):
        t = [0]
        clock = CycleClock(.03, lambda: t[0])
        def wait(seconds):
            t[0] += round(seconds * 1e9)
        event = NS(wait=wait)
        for i in range(1, 101):
            t[0] += 7_000_000
            clock.wait(event)
            self.assertEqual(t[0], i*30_000_000)
        t[0] += 65_000_000
        clock.wait(event)
        self.assertEqual(t[0], 3_090_000_000)
        self.assertEqual((clock.overruns, clock.skipped), (1, 2))

    def test_braking_wakes_immediately(self):
        t = [0]
        clock = CycleClock(.03, lambda: t[0])
        t[0] += 3_000_000
        clock.wait(NS(wait=lambda _: True))
        self.assertEqual(clock.release, 3_000_000)

    def test_either_expired_arm_or_too_little_lead_blocks_send(self):
        clock = CycleClock(.03)
        window = dict(replace_from=dict(sec=0, nanosec=130_000_000))
        fresh = NS(source_ns=1, valid_until_ns=80_000_000)
        expired = NS(source_ns=1, valid_until_ns=29_000_000)
        clock.check_send(window, 29_000_000, 100, [fresh])
        self.assertEqual(clock.stats()['min_send_margin_ms'], 1.)
        for pair in ([expired, fresh], [fresh, expired]):
            with self.assertRaisesRegex(ValueError, 'EXPIRED'):
                clock.check_send(window, 29_000_000, 100, pair)
        with self.assertRaisesRegex(ValueError, 'PLANNING_TOO_LATE'):
            clock.check_send(window, 30_000_000, 100)

    def test_compute_delay_not_hidden_by_old_validation_time(self):
        side = 'right'
        sample = NS(x=1., y=0., z=0.)
        wrench = NS(header=NS(frame_id='ft'), wrench=NS(force=sample, torque=sample))
        raw = NS(joint_names=['j','sensor'], interface_values=[
            NS(interface_names=['position'], values=[0.]),
            NS(interface_names=['sample_counter_raw'], values=[1.])])
        for after, passed in ((99,True), (100,False), (0,False)):
            stats = dict(max_age_ms=0., max_compute_ms=0., expired=0)
            node = NS(input_enabled=True, commands={1:{}}, raw={1:raw}, last_source={},
                      pending={side:{1:wrench}}, model_ok=True, quality={side:(1,True)},
                      ready_r6=lambda *_:True, cores={side:NS(cfg={'sensor_frame':'ft'}, chain=NS(names=['j']))},
                      config={'quality_timeout_s':1., 'inputs':{side:{'sensor_name':'sensor'}}},
                      rpz={}, dual_hold=False, publish_timing={side:stats}, outputs={side:Mock()},
                      computed={side:0}, last_reason={}, invalidate=Mock())
            now = Mock(side_effect=[NS(nanoseconds=2), NS(nanoseconds=after)])
            node.get_clock = lambda: NS(now=now)
            result = NS(arm=side, source_ns=1, valid_until_ns=100)
            with patch.object(bridge, 'project', return_value=result):
                bridge.RPZBridge.pair(node, side, 1)
            self.assertEqual(node.outputs[side].publish.called, passed)
            self.assertEqual(stats['expired'], int(not passed))
            if not passed:
                node.invalidate.assert_called_once_with(side,'RPZ_EXPIRED_AT_BRIDGE')

    def test_idle_does_not_claim_previous_return(self):
        summary = Summary()
        msg = NS(data=json.dumps(dict(task_id=None, state='IDLE', timing={'return':{'cycles':99}})))
        summary.state('dual', msg)
        self.assertIn('return', summary.result()['unobserved'])
        summary.counter('net.left.published', 36)
        summary.counter('net.left.published', 2)
        self.assertIsNone(summary.result()['counter_deltas']['net.left.published'])


if __name__ == '__main__':
    unittest.main()
