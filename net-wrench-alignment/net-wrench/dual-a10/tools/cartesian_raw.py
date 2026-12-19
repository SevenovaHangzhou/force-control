"""Read-only LA77 dual A10 recorder. No ROS graph, calibration or motion commands here."""
import csv
from collections import deque
from contextlib import ExitStack
import json
import math
from pathlib import Path
import tempfile
import time

import numpy as np

from la77_net_wrench.shm_reader import ShmReader, segments


# Same sensor bindings as tools/prepare_a10.py. Axes stay in each wrist's frame.
SIDES = ('left', 'right')
AXES = ('Fx', 'Fy', 'Fz', 'Tx', 'Ty', 'Tz')
UNITS = ('N', 'N', 'N', 'Nm', 'Nm', 'Nm')
SCALE = 10000.
FIELDS = [f'{s}_wrist_force_sensor/{k}' for s in SIDES for k in (
    'sample_counter_raw', 'status_code_raw', *(f'channel_{i}_raw' for i in range(1, 7)))]
HEADER = ['rt_seq', 'source_time_ns', 'sample_counter_raw', 'status_code_raw',
          *(f'channel_{i}_raw' for i in range(1, 7)),
          *(f'{axis}_{unit}' for axis, unit in zip(AXES, UNITS))]


def open_source(directory, domain):
    """Refuse to mix writers or ROS domains."""
    with ExitStack() as opened:
        found = []
        for path in segments(Path(directory)):
            try:
                reader = ShmReader(path)
            except (OSError, ValueError):
                continue
            opened.callback(reader.close)
            if (reader.writer_state == 'active' and reader.writer_pid > 0 and reader.writer_alive()
                    and f'ROS_DOMAIN_ID={domain}' in reader.info.split()
                    and all(reader.fields.count(k) == 1 for k in FIELDS)):
                found.append(path)
        if len(found) != 1:
            raise RuntimeError(f'Expected one active dual-wrist Runtime-LOG in domain {domain}, found {len(found)}')
    reader = ShmReader(found[0])
    if not (reader.writer_state == 'active' and reader.writer_pid > 0 and reader.writer_alive()
            and f'ROS_DOMAIN_ID={domain}' in reader.info.split()
            and all(reader.fields.count(k) == 1 for k in FIELDS)):
        reader.close()
        raise RuntimeError('Runtime-LOG changed during discovery')
    return reader


class Recording:
    """One [start, end) interval. Keep a short tail for delayed falling edges."""
    def __init__(self, output, reader, start_ns, origin, motion_node, domain, delay_s):
        self.reader = reader
        self.start_ns = start_ns
        self.delay_ns = int(delay_s * 1e9)
        self.pending = deque()
        self.columns = np.array([reader.fields.index(k) for k in FIELDS], dtype=np.intp)
        self.previous = dict.fromkeys(SIDES)
        self.latest = None
        self.last_progress = time.monotonic()
        self.files = ExitStack()
        self.writers = {}
        self.path = Path(tempfile.mkdtemp(dir=output, prefix=f'cartesian-{start_ns}-'))
        self.stats = {s: dict(samples=0, first_ns=None, last_ns=None, max_gap_ns=0,
                              counter_regressions=0, status_errors=0, nonfinite=0) for s in SIDES}
        self.meta = dict(start_ns=start_ns, start_origin=origin, motion_node=motion_node,
                         domain=domain, source=reader.path.name, counts_per_unit=SCALE,
                         sides=self.stats, ring_gaps=0, history_covers_start=False)
        try:
            for side in SIDES:
                self.stats[side]['frame_id'] = side+'_ft_sensor_link'
                f = self.files.enter_context((self.path/(side+'.csv')).open('x', newline=''))
                self.writers[side] = csv.writer(f)
                self.writers[side].writerow(HEADER)
        except BaseException:
            self.files.close()
            raise

    def read(self):
        r = self.reader
        if r.writer_state != 'active' or not r.writer_alive():
            raise RuntimeError('Runtime-LOG writer unavailable')
        # The first read includes ring history. Keep one counter per wrist from
        # before the edge so a sample repeated across the edge is not duplicated.
        batch = r.read(max_cycles=r.slot_count, columns=self.columns)
        self.meta['ring_gaps'] += batch.gaps
        if batch.seqs:
            self.last_progress = time.monotonic()
        elif time.monotonic()-self.last_progress > self.delay_ns/1e9:
            raise RuntimeError('Runtime-LOG stopped advancing')
        for seq, stamp, values in zip(batch.seqs, batch.times_ns, batch.values):
            if self.latest is not None and stamp <= self.latest:
                raise RuntimeError('Source time regressed')
            self.latest = stamp
            if stamp < self.start_ns:
                self.meta['history_covers_start'] = True
                self.previous.update(left=values[0], right=values[8])
                continue
            if len(self.pending) >= 4096:
                raise RuntimeError('Delayed sample queue full')
            self.pending.append((seq, stamp, values.copy()))
        self.flush(time.time_ns()-self.delay_ns)

    def flush(self, until_ns):
        while self.pending and self.pending[0][1] < until_ns:
            seq, stamp, values = self.pending.popleft()
            for side, offset in zip(SIDES, (0, 8)):
                count, status, *raw = values[offset:offset+8]
                prev = self.previous[side]
                stats = self.stats[side]
                if status != 0:
                    stats['status_errors'] += 1
                if not math.isfinite(count) or not count.is_integer() or not 0 <= count < 2**32:
                    raise RuntimeError('Invalid sample counter: '+side)
                if count == prev:
                    continue
                if prev is not None and count < prev:
                    stats['counter_regressions'] += 1
                self.previous[side] = count
                if not all(map(math.isfinite, raw)):
                    stats['nonfinite'] += 1
                self.writers[side].writerow([seq, stamp, int(count), status, *raw,
                                             *(float(v)/SCALE for v in raw)])
                if stats['samples']:
                    stats['max_gap_ns'] = max(stats['max_gap_ns'], stamp-stats['last_ns'])
                else:
                    stats['first_ns'] = stamp
                stats['samples'] += 1
                stats['last_ns'] = stamp

    def finish(self, end_ns, reason):
        try:
            self.flush(end_ns)
            late = False
            for stats in self.stats.values():
                n = stats['samples']
                if n > 1:
                    stats['rate_hz'] = (n-1)*1e9/(stats['last_ns']-stats['first_ns'])
                late |= bool(n and stats['last_ns'] >= end_ns)
            self.meta.update(end_ns=end_ns, end_reason=reason, late_stop=late)
        finally:
            self.files.close()
            self.reader.close()
        (self.path/'summary.json').write_text(json.dumps(self.meta, indent=2)+'\n')
        return self.meta
