"""Change the synchronous RPZ sample/command interval only. No field timing model."""

import json
import sys

from check_response import trial

if __name__ == "__main__":
    for axis, tilt in (("roll", 3), ("pitch", -3), ("roll", 0)):
        for mode in ("side", "top"):
            for period in (20, 10, 5):
                row, _ = trial(
                    sys.argv[1], mode, "right", axis, tilt, True, period_ms=period
                )
                print(json.dumps(dict(row, hz=1000 // period)), flush=True)
