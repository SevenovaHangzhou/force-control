"""Read the existing Runtime-LOG ring without touching the control producer."""
from pathlib import Path
import time
import numpy as np
from .shm_reader import ShmReader, segments


class SourceFault(RuntimeError):
    pass


class WristSource:
    def __init__(self, compensator, *, domain, directory, segment='', age_s=.2, expected_slaves=27):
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
        self.reader.next = self.reader.head() + 1
        self.columns = np.array([self.reader.fields.index(name) for name in self.required], dtype=np.intp)
        self.index = {name: i for i, name in enumerate(self.required)}
        self.raw_columns = {side: [self.index[binding['sensor_name'] + f'/channel_{i}_raw']
                                  for i in range(1, 7)]
                            for side, binding in compensator.bundle['sides'].items()}
        self.position_columns = {side: {name: self.index[name + '/position']
                                       for name in compensator.gravity[side].names}
                                 for side in compensator.bundle['sides']}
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
        valid = np.ones(len(batch.seqs), dtype=bool)
        stamps = np.array(batch.times_ns, dtype=np.int64)
        if len(stamps):
            seq = np.array(batch.seqs)
            if (self.last_seq is not None and seq[0] != self.last_seq + 1) or np.any(np.diff(seq) != 1):
                raise SourceFault('Source sequence discontinuity')
            if (self.last_stamp is not None and stamps[0] <= self.last_stamp) or np.any(np.diff(stamps) <= 0):
                raise SourceFault('Source time regressed')
            age = (now_ns - stamps) / 1e9
            valid &= np.isfinite(values).all(axis=1)
            valid &= (age >= 0) & (age <= self.age_s)
            valid &= values[:, self.index['ethercat_master/link_up']] == 1
            valid &= values[:, self.index['ethercat_master/slaves_responding']] == self.expected_slaves
            domain_age = values[:, self.index['ethercat_domain/process_data_age_ms']]
            valid &= (domain_age >= 0) & (domain_age <= self.age_s * 1000)
            self.last_seq, self.last_stamp = int(seq[-1]), int(stamps[-1])
            self.total_cycles += len(stamps)
        output = {}
        for side, binding in self.compensator.bundle['sides'].items():
            previous = self.last_sensor_stamp[side]
            healthy = previous is not None and 0 <= (now_ns - previous) / 1e9 <= self.age_s
            indices = []
            reason = ''
            if len(stamps):
                prefix = binding['sensor_name'] + '/'
                counter = values[:, self.index[prefix + 'sample_counter_raw']]
                status = values[:, self.index[prefix + 'status_code_raw']]
                al = values[:, self.index[f'ethercat_slave_{binding["ring_position"]}/al_state']]
                for i, count in enumerate(counter):
                    if not valid[i] or status[i] != 0 or al[i] != 8 or not np.isfinite(count) or count != int(count) or not 0 <= count < 2 ** 32:
                        raise SourceFault('Invalid process data or wrist status: ' + side +
                            f'; seq={int(batch.seqs[i])}, age_s={age[i]:.9f}, age_limit_s={self.age_s}, '
                            f'finite={bool(np.isfinite(values[i]).all())}, '
                            f'link={values[i,self.index["ethercat_master/link_up"]]}, '
                            f'slaves={values[i,self.index["ethercat_master/slaves_responding"]]}, '
                            f'domain_age_ms={domain_age[i]}, al={al[i]}, status={status[i]}, counter={count}')
                    if self.counter[side] is not None and count < self.counter[side]:
                        raise SourceFault('Wrist counter regressed: ' + side)
                    if count != self.counter[side]:
                        self.counter[side] = int(count)
                        self.last_sensor_stamp[side] = int(stamps[i])
                        indices.append(i)
                healthy = self.last_sensor_stamp[side] is not None and 0 <= (now_ns - self.last_sensor_stamp[side]) / 1e9 <= self.age_s
            if not healthy:
                reason = 'No fresh independent wrist sample'
            selected = values[indices] if indices else None
            output[side] = dict(valid=healthy, reason=reason, stamp_ns=stamps[indices],
                                raw_counts=selected[:, self.raw_columns[side]] if indices else np.empty((0, 6)),
                                positions={name: selected[:, col] for name, col in self.position_columns[side].items()} if indices else {})
        if self.last_stamp is not None and (now_ns - self.last_stamp) / 1e9 > self.age_s:
            raise SourceFault('Runtime-LOG source stopped advancing')
        return batch, output

    def close(self):
        self.reader.close()
