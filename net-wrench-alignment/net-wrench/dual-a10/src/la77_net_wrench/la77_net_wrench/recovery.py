"""NumPy source supervision. Only the executor commits a new session."""
from concurrent.futures import ThreadPoolExecutor
from threading import Event
import time

from .prepare_cpp import prepare
from .source import WristSource


class Recovery:
    def __init__(self, node, get, cancelled):
        self.node, self.cancelled = node, cancelled
        if node.compensator.backend != 'numpy':
            raise ValueError('Use the NumPy reference node or C++ executable for startup zero')
        self.source = dict(node.source_parameters, segment='')
        self.args = (get('bundle_path'), get('model_path'), get('runtime_urdf_path'),
                     get('coverage_path'), get('stream_config'), get('shm_directory'),
                     get('source_domain'), get('expected_slaves'), round(get('source_max_age_s')*1e9))
        self.template = prepare(*self.args, phase='validate')['template_id']
        node.compensator.bundle.pop('session_zero', None)
        self.state, self.detail = 'WAIT_RUNTIME_LOG', ''
        self.retry = self.attempts = self.sessions = 0
        self.identity = self.measuring = self.job = None
        self.stop = Event()
        self.pool = ThreadPoolExecutor(max_workers=1)

    def close(self):
        self.stop.set()
        self.pool.shutdown(wait=True)

    def pause(self, state, detail):
        n = self.node
        if n.acquisition:
            n.destroy_service(n.acquisition)
            n.acquisition = None
            n.leases.clear()
            n.reconcile()
            n.publish_validity()
        if (state, detail) != (self.state, self.detail):
            n.get_logger().warning(f'{state}: {detail}')
        self.state, self.detail = state, detail

    def probe(self):
        s = WristSource(self.node.compensator, **self.source)
        try:
            r = s.reader
            head = r.latest()
            if not head or not 0 <= time.time_ns()-head[1] <= s.age_s*1e9:
                raise ValueError('Runtime-LOG head is stale')
            return dict(segment=str(r.path), writer_pid=r.writer_pid, inode=r.inode,
                        created_ns=r.created_monotonic_ns)
        finally:
            s.close()

    def check(self):
        if self.cancelled():
            return
        try:
            current = self.probe()
        except (RuntimeError, ValueError, OSError) as exc:
            self.stop.set()
            self.pause('WAIT_RUNTIME_LOG', str(exc))
            return
        n = self.node
        if self.job:
            if current != self.measuring:
                self.stop.set()
            if not self.job.done():
                return
            job, self.job = self.job, None
            try:
                result = job.result()
                if self.stop.is_set() or current != result['startup_source']:
                    raise ValueError('Writer changed while zeroing')
                if result['template_id'] != self.template:
                    raise ValueError('Configuration changed, restart required')
                model = n.compensator
                for arm, data in zip(('left', 'right'), result['sides']):
                    b = data['static']['bias']
                    model.models[arm]['bias'] = b
                    model.bundle['sides'][arm]['model']['physical']['bias'] = b.tolist()
                model.bundle['session_zero'] = dict(window_last_ns=int(result['session']))
                n.source_parameters.update(current)
                self.identity = current
                self.sessions += 1
            except Exception as exc:
                self.retry = time.monotonic()+2.
                self.pause('ZERO_RETRY', str(exc))
                return
        if self.identity == current:
            if not n.acquisition:
                n.enable_acquisition()
                self.state, self.detail = 'READY', ''
                n.get_logger().info('Dual A10 zero verified, waiting for leases')
            return
        if time.monotonic() >= self.retry:
            self.pause('ZEROING', 'collecting and checking both wrists')
            self.identity, self.measuring = None, current
            self.stop.clear()
            self.attempts += 1
            self.job = self.pool.submit(prepare, *self.args, cancelled=self.stop.is_set)
