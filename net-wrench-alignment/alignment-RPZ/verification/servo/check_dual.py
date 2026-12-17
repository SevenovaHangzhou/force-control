"""Inject paired faults during motion on the isolated Mock bench."""

import sys

from dual_loop import AXES, SIDES, setup_dual
from m2_loop import NAMES, MS, require

# MotionController::Result and servo::Reason from the offline handoff.
STALE, INVALID = 7, 5
REVOKED, TARGET_EXPIRED = 2, 3


def check(exe, fault, side=None):
    with setup_dual(exe, "side", "right", 0, True, True) as c:
        # Use the handoff's synthetic first-joint rates, with no box contact.
        rates = {"right_joint1": 0.04, "left_joint1": -0.035}
        target = [x for n in NAMES[:14] for x in (n, rates.get(n, 0.0))]

        def send(seq, bad_side=None):
            sources = []
            for s in SIDES:
                replay = s == bad_side and fault == "replay"
                skew = s == bad_side and fault == "skew"
                sources.extend((seq - int(replay), c.now - (3 * MS if skew else 0)))
            c.request("pair", seq, c.now + 80 * MS, *sources, *target)
            return c.read()

        for seq in (1, 2):
            require(send(seq) == 0, "PAIR_REJECTED")
            c.tick(20)
            require(c.adopted == seq and c.reason == 0, "PAIR_NOT_ADOPTED")
        _, v = c.feedback()
        for s, idx in AXES.items():
            require(v[idx.start] * rates[s + "_joint1"] > 0, ("NOT_MOVING", s))

        if fault == "revoke":
            c.request("revoke")
            require(c.read() == 0, "REVOKE_FAILED")
        elif fault != "gap":
            code = send(3, side)
            expected = STALE if fault == "replay" else INVALID
            require(
                code == expected and c.received == 2, (fault, side, code, c.received)
            )

        # The last valid pair expires 60 ms after this injection. A rejected
        # frame would buy another 20 ms if it incorrectly renewed the target.
        if fault != "revoke":
            c.tick(59)
            require(c.reason == 0 and c.adopted == 2, "EARLY_STOP_OR_PARTIAL_ADOPTION")
            c.tick(2)
            require(c.reason == TARGET_EXPIRED, "TARGET_RENEWED")
        c.tick(300)
        expected = REVOKED if fault == "revoke" else TARGET_EXPIRED
        require(c.held and c.settled and c.reason == expected, (fault, side, c.reason))
        c.request("can_handoff")
        require(c.proc.stdout.readline().strip() == "0", "FAULT_ALLOWED_HANDOFF")
        print(fault, side or "both", "OK")


if __name__ == "__main__":
    for fault in ("replay", "skew"):
        for side in SIDES:
            check(sys.argv[1], fault, side)
    for fault in ("gap", "revoke"):
        check(sys.argv[1], fault)
