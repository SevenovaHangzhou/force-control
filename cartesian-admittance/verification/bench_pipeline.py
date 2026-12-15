"""Offline 1 kHz ring -> two 500 Hz wrists -> native r6 -> active shadow.

Uses a temporary file, synthetic model and virtual source clock. No ROS graph,
production segments, profile files or motion interfaces are used.
"""
import argparse
import hashlib
import json
import mmap
import os
from pathlib import Path
import struct
import tempfile
import time

import numpy as np

from la77_cartesian_shadow.core import ARMS, Channel
from la77_net_wrench.compensation import Compensator
from la77_net_wrench.shm_reader import HEADER, MAGIC, SLOT_HEAD, U64, VERSION
from la77_net_wrench.source import WristSource


def fixture_model(folder):
    joints = []
    sides = {}
    for side, ring in zip(('left', 'right'), (18, 26)):
        names = [f'{side}_joint{i}' for i in range(1, 8)]
        parent = 'base_footprint'
        for name in names:
            child = name + '_link' if name != names[-1] else side + '_ft_sensor_link'
            joints.append(f'<joint name="{name}" type="revolute"><parent link="{parent}"/>'
                          f'<child link="{child}"/><axis xyz="0 0 1"/></joint>')
            parent = child
        serial, mass = ARMS[side]
        sides[side] = dict(joint_names=names, sensor_frame=parent, sensor_name=side + '_wrist',
                           sensor_serial=serial, ring_position=ring, raw_units_per_N_Nm=[10000.] * 6,
                           tool_version='A10', suction_cups=10, model=dict(kind='physical',
                           physical=dict(mass=mass, first_moment=[0.] * 3, bias=[0.] * 6)))
    model = folder / 'synthetic.urdf'
    model.write_text('<robot name="synthetic">' + ''.join(joints) + '</robot>')
    bundle = folder / 'synthetic.json'
    bundle.write_text(json.dumps(dict(schema='la77-static-six-axis-compensation-v1',
        base_frame='base_footprint', model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        sides=sides)))
    return Compensator(bundle, model, model, backend='native')


class Fixture:
    slots = 64

    def __init__(self, folder, model=None, domain=77):
        self.model = fixture_model(folder) if model is None else model
        fields = {'ethercat_master/link_up': 1., 'ethercat_master/slaves_responding': 27.,
                  'ethercat_domain/process_data_age_ms': 0.}
        for side, binding in self.model.bundle['sides'].items():
            for j, name in enumerate(binding['joint_names']):
                fields[name + '/position'] = j * .01
                fields[name + '/velocity'] = 0.
            fields[f'ethercat_slave_{binding["ring_position"]}/al_state'] = 8.
            for i in range(1, 7):
                fields[f'{side}_wrist/channel_{i}_raw'] = 0.
            fields[side + '_wrist/status_code_raw'] = 0.
            fields[side + '_wrist/sample_counter_raw'] = 0.
        # Wire layout deliberately differs from the reader's requested columns.
        self.fields = fields
        self.header = 320 + len(fields) * 64
        self.data = struct.Struct(f'<{len(fields)}d')
        self.stride = SLOT_HEAD.size + self.data.size
        path = folder / 'synthetic.ring'
        with path.open('w+b') as stream:
            stream.truncate(self.header + self.slots * self.stride)
            self.buffer = mmap.mmap(stream.fileno(), 0)
        HEADER.pack_into(self.buffer, 0, MAGIC, VERSION, self.header, self.slots, self.stride,
                         len(fields), 1, os.getpid(), 0, 0)
        struct.pack_into('<128s', self.buffer, 192, f'ROS_DOMAIN_ID={domain}'.encode())
        for i, name in enumerate(fields):
            struct.pack_into('<56sIB', self.buffer, 320 + 64*i, name.encode(), 24 + 8*i, 1)
        self.source = WristSource(self.model, domain=domain, directory=folder, segment=path)
        self.seq = 0
        self.stamp = 1_000_000_000

    def write(self, **changes):
        self.seq += 1
        self.stamp += 1_000_000
        offset = self.header + (self.seq % self.slots) * self.stride
        SLOT_HEAD.pack_into(self.buffer, offset, self.seq, self.stamp, 1_000_000)
        self.fields.update(changes)
        self.data.pack_into(self.buffer, offset + SLOT_HEAD.size, *self.fields.values())
        U64.pack_into(self.buffer, 64, self.seq)

    def close(self):
        self.source.close()
        self.buffer.close()


def benchmark(ring, cycles):
    channels = {s: Channel(s) for s in ARMS}
    digest = hashlib.sha256()
    costs = np.empty((cycles, 5), dtype=np.int64)
    compensate = getattr(ring.model, 'compensate_rows', None)
    for i in range(cycles + 1000):
        for side, sign in (('left', 1), ('right', -1)):
            prefix = side + '_wrist/'
            pulse = sign if i >= 1000 and i % 500 < 250 else 0
            ring.fields[prefix + 'sample_counter_raw'] = i
            ring.fields[prefix + 'channel_3_raw'] = round((-ARMS[side][1]*9.80665 + 12.*pulse)*10000)
            ring.fields[prefix + 'channel_4_raw'] = 18000.*pulse
        ring.write()
        ring.write()
        now = ring.stamp * 1.e-9
        if i % 50 == 0:
            for side, ch in channels.items():
                serial, kg = ARMS[side]
                ch.diagnostics(serial, dict(session_zero='1000000000', writer_pid='1',
                    calibration_id='synthetic', model_kind='physical', tool_version='A10',
                    source_valid='True', mass_kg=kg), now, ring.stamp)
                ch.mark('source_valid', True, now)
                ch.mark('coverage_supported', True, now)
        cpu = time.process_time_ns()
        start = time.perf_counter_ns()
        _, rows = ring.source.read(ring.stamp)
        read = time.perf_counter_ns()
        net = {}
        for side, sample in rows.items():
            if compensate is None:
                net[side] = ring.model.compensate(side, sample['raw_counts'], sample['positions'])[0]
            else:
                net[side] = compensate(side, sample)[0]
        compensated = time.perf_counter_ns()
        for side, ch in channels.items():
            stamp = int(rows[side]['stamp_ns'][0])
            ch.sample(stamp, ring.stamp, now, ch.frame, tuple(map(float, net[side][0])))
        done = time.perf_counter_ns()
        used = time.process_time_ns() - cpu
        if i == 750:
            for ch in channels.values():
                if not ch.command('activate', now):
                    raise RuntimeError(ch.reason)
        if i >= 1000:
            costs[i-1000] = (read-start, compensated-read, done-compensated, done-start, used)
            for side, ch in channels.items():
                if ch.state != 'ACTIVE' or net[side].shape != (1, 6) or ch.last_stamp != ring.stamp-1_000_000:
                    raise RuntimeError((side, ch.state, ch.reason, ch.last_stamp))
                digest.update(struct.pack('<q18d', ch.last_stamp, *net[side][0], *ch.x, *ch.v))
    stats = {}
    for name, col in zip(('source', 'net', 'shadow', 'total', 'process_cpu'), costs.T):
        stats[name] = dict(zip(('p50', 'p99', 'max'), np.round(np.percentile(col, [50, 99, 100])/1000, 3)))
    return dict(pairs=cycles, ring_gaps=ring.source.gaps, output_sha256=digest.hexdigest(),
                over_2ms=int(sum(costs[:, 3] > 2_000_000)), microseconds=stats)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pairs', type=int, default=20000)
    args = parser.parse_args()
    if not 1 <= args.pairs <= 1_000_000:
        parser.error('pairs must be between 1 and 1000000')
    with tempfile.TemporaryDirectory() as name:
        fixture = Fixture(Path(name))
        try:
            print(json.dumps(benchmark(fixture, args.pairs), indent=2))
        finally:
            fixture.close()
