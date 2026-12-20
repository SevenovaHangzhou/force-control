import time
import unittest
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import rpz_preseat as gate


class Timing(unittest.TestCase):
    def setUp(self):
        self.start = 1000000000
        self.calls = []
        self.plc = NS(header=NS(stamp=NS(sec=1, nanosec=0)), connected=True, data_fresh=True,
                      io_alarm=False, pump_output_valid=True, vacuum_pump_on=True,
                      left_valve_output_valid=True, right_valve_output_valid=True,
                      left_solenoid_on=False, right_solenoid_on=False)
        self.state = NS(state=1, HOLDING=1, stop_reason=2, STOP_COMPLETED=2, last_sequence=7)
        self.joint = NS(name=[f"{s}_joint{i}" for s in ("left","right") for i in range(1,8)]+["updown"],
                        velocity=[0.]*15, header=NS(stamp=NS(sec=1, nanosec=20)))
        ex = NS(sender=NS(sequence=7,state=lambda:self.state),rpz_pair=(3,time.monotonic()),rpz_joint=self.joint,rpz_plc=self.plc,
                policy={"stationary_wait_s":.01})
        times = iter([self.start,self.start+30])
        host = NS(executor=ex, check=Mock(), now_ns=lambda:next(times,self.start+200),
                  request={"vacuum_policy":"strict"},pressure_timeout_s=.01)
        sides = ("left","right")
        self.s = NS(host=host, fault="", vacuum_only=False, lock=threading.RLock(), sides=sides,
                    config={"policy":dict(axial_force_sign=-1,seat_hold_min_n=11,seat_hold_max_n=19),
                            "sides":{s:{"cup":"rpz_"+s+"_a10_cup"} for s in sides},"input_timeout_s":.1},
                    outcome={s:dict(end_reason="SEATED",seated=True,contact=True) for s in sides},
                    tares={s:NS(mean=[0]*6) for s in sides},
                    last_sample={s:(self.start+20,[0,0,-15],time.monotonic()) for s in sides},
                    _open_valve=self.open)

    def open(self,s):
        self.calls.append(s)
        self.s.outcome[s].update(valve_opened=True,valve_opened_ns=self.start+60)
        setattr(self.plc,s+"_solenoid_on",True)
        self.plc.header.stamp.nanosec=100

    def test_closed_default(self):
        rt=Mock()
        with self.assertRaisesRegex(RuntimeError,"PUMP_CONTROL_FORBIDDEN"):
            gate.prespin(rt)
        rt.set_pump.assert_not_called()

    @patch.object(gate,"approved")
    def test_owner(self,_):
        rt=Mock(vacuum_enabled=True,pressure_check=True)
        with self.assertRaisesRegex(RuntimeError,"PUMP_CONTROL_FORBIDDEN"):
            gate.prespin(rt)
        rt.set_pump.assert_not_called()

    @patch.object(gate,"approved")
    def test_early_valve(self,_):
        self.plc.right_solenoid_on=True
        with self.assertRaisesRegex(RuntimeError,"MISMATCH"):
            gate.ready(self.s.host,self.s)

    def test_pair(self):
        with self.assertRaisesRegex(RuntimeError,"PUMP_VALVE_CONTROL_FORBIDDEN"):
            gate.after_final(self.s)
        self.assertFalse(self.calls)

    def test_single(self):
        self.s.sides=("right",)
        with self.assertRaisesRegex(RuntimeError,"PUMP_VALVE_CONTROL_FORBIDDEN"):
            gate.after_final(self.s)
        self.assertFalse(self.calls)

    def test_no_partial(self):
        self.s.outcome["right"]["seated"]=False
        self.reject()

    def test_stroke(self):
        self.s.outcome["right"]["end_reason"]="STROKE_LIMIT"
        self.reject()

    def test_fault(self):
        self.s.fault="FORCE_INPUT_STALE"
        self.reject()

    def test_hold_lost(self):
        self.s.last_sample["left"][1][2]=-7
        self.reject()

    def test_dup(self):
        self.s.rpz_requested=True
        self.reject()

    def test_moving(self):
        self.joint.velocity[-1]=.01
        self.reject()

    def test_stale(self):
        self.plc.data_fresh=False
        self.reject()

    def test_partial_pump(self):
        self.s.host.executor.rpz_pair=(1,time.monotonic())
        self.reject()

    def test_pump_off(self):
        self.plc.vacuum_pump_on=False
        self.reject()

    def test_bad_sequence(self):
        self.state.last_sequence=6
        self.reject()

    def reject(self):
        with self.assertRaises(RuntimeError):
            gate.after_final(self.s)
        self.assertFalse(self.calls)


if __name__=="__main__":
    unittest.main()
