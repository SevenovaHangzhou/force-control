"""Read the existing Runtime-LOG ring without touching the control producer."""
from pathlib import Path
import time
import numpy as np
from .shm_reader import ShmReader, segments


class SourceFault(RuntimeError):
    pass


class WristSource:
    def __init__(self, compensator, *, domain, directory, segment='', age_s=.2, expected_slaves=27,
                 writer_pid=None, inode=None, created_ns=None):
        self.compensator, self.age_s = compensator, age_s
        self.expected_slaves = expected_slaves
        self.required = ['ethercat_master/link_up', 'ethercat_master/slaves_responding',
                         'ethercat_domain/process_data_age_ms']
        for side, binding in compensator.bundle['sides'].items():
            self.required += [name + '/position' for name in compensator.gravity[side].names]
            self.required += [name + '/velocity' for name in binding['joint_names']]
            self.required += [f'ethercat_slave_{binding["ring_position"]}/al_state']
            self.required += [binding['sensor_name'] + '/' + key for key in
                              [*(f'channel_{i}_raw' for i in range(1, 7)), 'status_code_raw', 'sample_counter_raw']]
        self.required = list(dict.fromkeys(self.required))
        matches = []
        for path in ([Path(segment)] if segment else segments(Path(directory))):
            try:
                reader = ShmReader(path)
            except (OSError, ValueError):
                if segment:
                    raise
                continue
            if (reader.writer_alive() and reader.writer_state == 'active'
                    and f'ROS_DOMAIN_ID={domain}' in reader.info.split()
                    and all(reader.fields.count(name) == 1 for name in self.required)):
                matches.append(reader)
            else:
                reader.close()
        if len(matches) != 1:
            for reader in matches:
                reader.close()
            raise SourceFault(f'Expected one active Runtime-LOG source for domain {domain}, found {len(matches)}')
        self.reader = matches[0]
        if writer_pid is not None and (self.reader.writer_pid, self.reader.inode,
                                        self.reader.created_monotonic_ns) != (writer_pid, inode, created_ns):
            self.reader.close()
            raise SourceFault('Runtime-LOG writer changed since startup zero')
        self.reader.next = self.reader.head() + 1
        self.columns = np.array([self.reader.fields.index(name) for name in self.required], dtype=np.intp)
        self.index = {name: i for i, name in enumerate(self.required)}
        self.bus_columns = (self.index['ethercat_master/link_up'],
                            self.index['ethercat_master/slaves_responding'],
                            self.index['ethercat_domain/process_data_age_ms'])
        self.raw_columns = {side: [self.index[binding['sensor_name'] + f'/channel_{i}_raw']
                                  for i in range(1, 7)]
                            for side, binding in compensator.bundle['sides'].items()}
        self.position_columns = {side: {name: self.index[name + '/position']
                                       for name in compensator.gravity[side].names}
                                 for side in compensator.bundle['sides']}
        self.joint_columns = {}
        self.velocity_columns = {}
        self.wrist_columns = {}
        for side, binding in compensator.bundle['sides'].items():
            prefix = binding['sensor_name'] + '/'
            self.wrist_columns[side] = (
                self.index[prefix + 'sample_counter_raw'], self.index[prefix + 'status_code_raw'],
                self.index[f'ethercat_slave_{binding["ring_position"]}/al_state'])
            self.joint_columns[side] = np.array(
                [self.position_columns[side][name] for name in binding['joint_names']], dtype=np.intp)
            self.velocity_columns[side] = np.array(
                [self.index[name + '/velocity'] for name in binding['joint_names']], dtype=np.intp)
            self.raw_columns[side] = np.array(self.raw_columns[side], dtype=np.intp)
        self.last_seq, self.last_stamp = None, None
        self.counter = {side: None for side in compensator.bundle['sides']}
        self.last_sensor_stamp = dict(self.counter)
        self.gaps = 0
        self.total_cycles = 0
        self.last_batch = None

    def read(self, now_ns=None):
        if not self.reader.writer_alive() or self.reader.writer_state != 'active':
            raise SourceFault('Runtime-LOG producer stopped; restart consumer for the new session')
        batch = self.reader.read(max_cycles=min(256, self.reader.slot_count), columns=self.columns)
        # A producer can commit a newer sample while the batch is being copied.
        now_ns = time.time_ns() if now_ns is None else now_ns
        self.last_batch = batch
        self.gaps += batch.gaps
        if batch.gaps:
            raise SourceFault(f'Runtime-LOG ring lost {batch.gaps} cycles')
        values = batch.values
        stamps = batch.times_ns
        # Usually only 1-2 ring rows: avoid constructing a NumPy vector for
        # each scalar check. Check even rows whose wrist count is unchanged.
        if stamps:
            seq, stamp = self.last_seq, self.last_stamp
            finite = np.isfinite(values).all(axis=1)
            link_col, slaves_col, age_col = self.bus_columns
            for i, (next_seq, next_stamp) in enumerate(zip(batch.seqs, stamps)):
                if seq is not None and next_seq != seq + 1:
                    raise SourceFault('Source sequence discontinuity')
                if stamp is not None and next_stamp <= stamp:
                    raise SourceFault('Source time regressed')
                seq, stamp = next_seq, next_stamp
                if (not finite[i] or not 0 <= (now_ns - stamp) / 1e9 <= self.age_s
                        or values[i, link_col] != 1 or values[i, slaves_col] != self.expected_slaves
                        or not 0 <= values[i, age_col] <= self.age_s * 1000):
                    self._invalid(batch, i, now_ns)
            self.last_seq, self.last_stamp = seq, stamp
            self.total_cycles += len(stamps)
        output = {}
        for side, (counter_col, status_col, al_col) in self.wrist_columns.items():
            indices = []
            count = self.counter[side]
            for i in range(len(stamps)):
                value = float(values[i, counter_col])
                if (values[i, status_col] != 0 or values[i, al_col] != 8
                        or not value.is_integer() or not 0 <= value < 2 ** 32):
                    self._invalid(batch, i, now_ns, side)
                if count is not None and value < count:
                    raise SourceFault('Wrist counter regressed: ' + side)
                if value != count:
                    count = int(value)
                    indices.append(i)
            if indices:
                self.counter[side] = count
                self.last_sensor_stamp[side] = stamps[indices[-1]]
                selected = (values[indices[0]:indices[0]+1] if len(indices) == 1
                            else values.take(indices, axis=0))
            last = self.last_sensor_stamp[side]
            healthy = last is not None and 0 <= (now_ns - last) / 1e9 <= self.age_s
            output[side] = dict(valid=healthy, reason='' if healthy else 'No fresh independent wrist sample',
                                stamp_ns=np.asarray([stamps[i] for i in indices], dtype=np.int64),
                                counters=selected[:, counter_col] if indices else np.empty(0),
                                velocities=selected.take(self.velocity_columns[side], axis=1) if indices else np.empty((0, 7)),
                                raw_counts=selected.take(self.raw_columns[side], axis=1) if indices else np.empty((0, 6)),
                                joints=selected.take(self.joint_columns[side], axis=1) if indices else np.empty((0, 7)),
                                positions={name: selected[:, col] for name, col in self.position_columns[side].items()} if indices else {})
        if self.last_stamp is not None and (now_ns - self.last_stamp) / 1e9 > self.age_s:
            raise SourceFault('Runtime-LOG source stopped advancing')
        return batch, output

    def _invalid(self, batch, i, now_ns, side=None):
        row = batch.values[i]
        details = []
        for arm, (counter, status, al) in self.wrist_columns.items():
            if side is None or arm == side:
                details.append(f'{arm}: al={row[al]}, status={row[status]}, counter={row[counter]}')
        raise SourceFault('Invalid process data or wrist status: ' + (side or 'bus') +
            f'; seq={batch.seqs[i]}, age_s={(now_ns-batch.times_ns[i])/1e9:.9f}, age_limit_s={self.age_s}, '
            f'finite={bool(np.isfinite(row).all())}, link={row[self.index["ethercat_master/link_up"]]}, '
            f'slaves={row[self.index["ethercat_master/slaves_responding"]]}, '
            f'domain_age_ms={row[self.index["ethercat_domain/process_data_age_ms"]]}, ' + '; '.join(details))

    def close(self):
        self.reader.close()
