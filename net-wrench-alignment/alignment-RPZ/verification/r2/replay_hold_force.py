"""Compute axial force metrics from a 12-06 right-arm SQLite bag."""
from bisect import bisect_right
from contextlib import closing
from pathlib import Path
import json
import re
import sqlite3
import struct
import sys


def status_value(blob, key):
    match = re.search(key.encode() + rb"\x00.{0,7}?([-0-9.]+)\x00", blob, re.S)
    if not match:
        raise ValueError(f"Missing status field {key}")
    return match.group(1).decode()


def force_sample(data, tare):
    sec, ns, length = struct.unpack_from("<iII", data, 4)
    offset = 4 + ((12 + length + 7) // 8) * 8
    fz = struct.unpack_from("<3d", data, offset)[2]
    return sec * 10**9 + ns, -fz + tare


def moving_mean(samples, window_s):
    timestamps = [(t - samples[0][0]) / 1e9 for t, _ in samples]
    values = [v for _, v in samples]
    cumulative = [0.]
    for i in range(1, len(samples)):
        cumulative.append(cumulative[-1] + (values[i] + values[i - 1]) *
                          (timestamps[i] - timestamps[i - 1]) * .5)
    for i, now in enumerate(timestamps):
        cutoff = now - window_s
        if cutoff < 0:
            continue
        j = bisect_right(timestamps, cutoff) - 1
        frac = (cutoff - timestamps[j]) / (timestamps[j + 1] - timestamps[j])
        value = values[j] + frac * (values[j + 1] - values[j])
        integral = cumulative[j] + (value + values[j]) * (cutoff - timestamps[j]) * .5
        yield samples[i][0], (cumulative[i] - integral) / window_s


def inspect_bag(path):
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        def rows(topic):
            return list(db.execute("SELECT timestamp,data FROM messages JOIN topics ON topics.id=topic_id "
                                   "WHERE name=? ORDER BY timestamp", (topic,)))
        status = rows("/rpz_direct/right/alignment/status")
        contact_index = next(i for i, (_, blob) in enumerate(status) if b"APPROACH_STOP_REQUIRED" in blob)
        touch = int(status_value(status[contact_index][1], "source_stamp_ns"))
        seat_blob = next(blob for _, blob in status[contact_index:] if b"STABLE_FORCE_OUTPUT_STOPPED" in blob)
        seat = int(status_value(seat_blob, "source_stamp_ns"))
        tare = float(status_value(seat_blob, "tare_mean_2"))
        searching = [blob for _, blob in status[:contact_index] if b"WAIT_CONTACT" in blob]
        search_start = next(t for blob in searching if (t := int(status_value(blob, "source_stamp_ns"))) > 0)
        samples = sorted(dict(force_sample(data, tare) for _, data in rows(
            "/la77_rpz_direct/right/channels/right/external_wrench")).items())
    search = [v for t, v in samples if search_start <= t < touch]
    baseline = [v for t, v in samples if search_start <= t < touch - 200_000_000]
    hold = [v for t, v in moving_mean(samples, .2) if seat <= t <= seat + 5_000_000_000]
    search_avg = [v for t, v in moving_mean(samples, .1) if search_start + 100_000_000 <= t < touch]
    return {"record": path.parent.parent.name, "coverage_s": min(5., (samples[-1][0]-seat)/1e9),
            "hold_min_n": min(hold), "hold_max_n": max(hold),
            "search_raw_peak_n": max(search), "search_100ms_peak_n": max(search_avg),
            "search_baseline_peak_n": max(baseline) if baseline else None}


if __name__ == "__main__":
    for argument in sys.argv[1:]:
        print(json.dumps(inspect_bag(Path(argument)), ensure_ascii=False))
