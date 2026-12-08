from dual_rpz_state import ArmFeedback as F, DualSeat

def pair(left=F(True),right=F(True)):
    return dict(left=left,right=right)

s=DualSeat()
assert s.update(pair()) == dict(left="APPROACH",right="APPROACH")
assert s.update(pair(F(True,first_touch=True))) == dict(left="STOP",right="APPROACH")
assert s.update(pair(F(True,stopped=True),F(True,first_touch=True))) == dict(left="SEAT",right="STOP")
assert s.update(pair(F(True,stable_force=True),F(True,stopped=True))) == dict(left="SEAT",right="SEAT")
assert s.update(pair(F(True,stable_force=True,rpz_output_stopped=True))) == dict(left="HOLD",right="SEAT")
both=pair(F(True,stable_force=True,rpz_output_stopped=True),F(True,stable_force=True,rpz_output_stopped=True))
assert s.update(both) == dict(left="HOLD",right="HOLD") and not s.complete
assert s.update(both,rolling_holding=True) == dict(left="HOLD",right="HOLD") and s.complete
s=DualSeat()
assert s.update(pair(F(False))) == dict(left="STOP",right="STOP")
assert s.update(pair()) == dict(left="STOP",right="STOP")
print("PASS bilateral approach, staggered touch, stop, force completion, holding and failure")

s = DualSeat(require_tare=True)
assert s.update(pair(F(True, tare_ready=False)))["left"] == "TARE"
assert s.update(pair())["left"] == "APPROACH"
touch = F(True, first_touch=True)
stopped = F(True, stopped=True)
seated = F(True, stable_force=True, rpz_output_stopped=True, in_window=True)
s.update(pair(touch, touch))
s.update(pair(stopped, stopped))
assert s.update(pair(seated, stopped)) == dict(left="HOLD", right="SEAT")
assert not s.both_in_window
s.update(pair(seated, seated), rolling_holding=True)
assert s.complete and s.both_in_window
s.update(pair(F(True), seated), rolling_holding=True)
assert s.complete and not s.both_in_window
s.request_end()
assert s.update(pair()) == dict.fromkeys(("left", "right"), "STOP")
assert s.update(pair(seated, seated), rolling_holding=True) == dict.fromkeys(("left", "right"), "HOLD")
assert s.ended
s = DualSeat(require_tare=True)
s.request_end()
assert s.update(pair(seated, seated), rolling_holding=True)["left"] == "HOLD"
assert s.ended
print("PASS tare gating, staggered hold, window loss, early end and acknowledged end")
