"""Per-side processing before ROS decimation. Only selected strategies run."""
import json
from pathlib import Path

import numpy as np

from .abcd import WristForceStaticTorque, load_archive
from .strategies import STRATEGIES
from .stream import NotchBank, PumpState, PublishClock


def configure(model, path, rate):
    config = json.loads(Path(path).read_text()) if path else {}
    name = config.pop('strategy', 'profile')
    abcd = config.pop('abcd', {})
    if name == WristForceStaticTorque.name:
        if 'strategy_options' in config or set(abcd) != {'archive', 'reference'}:
            raise ValueError('D requires abcd.archive and abcd.reference only')
        archive = Path(path).resolve().parent / abcd['archive']
        data = load_archive(archive, model)
    elif name not in STRATEGIES:
        raise ValueError('Unknown net-wrench strategy')
    options = config.pop('strategy_options', {})
    notch = config.pop('notch', None)
    if config:
        raise ValueError('Unexpected stream options: ' + str(list(config)))
    sides = model.bundle['sides']
    pump = topic = None
    if notch is not None:
        topic = notch.pop('pump_topic')
        if not isinstance(topic, str) or not topic.startswith('/'):
            raise ValueError('Provide absolute pump feedback topic')
        pump = PumpState(notch.pop('pump_timeout_s'))
        bands = notch.pop('frequencies_hz')
        if set(bands) != set(sides):
            raise ValueError('Provide frequencies for both wrists')
    pipelines = {}
    for side in sides:
        if name == WristForceStaticTorque.name:
            strategy = WristForceStaticTorque(model, side, data, abcd['reference'])
        else:
            strategy = STRATEGIES[name](model, side, **options)
        bank = NotchBank(frequencies_hz=bands[side], **notch) if notch is not None else None
        if bank and hasattr(strategy, 'step') and strategy.step != bank.step:
            raise ValueError('Inconsistent counter_step')
        pipelines[side] = Pipeline(strategy, bank, rate)
    return pipelines, pump, topic


class Pipeline:
    def __init__(self, strategy, bank, rate):
        self.strategy = strategy
        self.bank = bank
        self.units = np.array(strategy.model.bundle['sides'][strategy.side]['raw_units_per_N_Nm'])
        self.clock = PublishClock(rate)
        self.processed = 0

    def reset(self):
        self.clock = PublishClock(self.clock.hz)
        self.strategy.reset()
        if self.bank:
            self.bank.reset('IDLE')

    def process(self, rows, pump):
        stamps = rows['stamp_ns']
        original = rows['raw_counts']
        rows = dict(rows, original_counts=original)
        if self.bank:
            filtered = np.empty_like(original, dtype=float)
            for i, stamp in enumerate(stamps):
                filtered[i] = self.bank.apply(int(stamp), int(rows['counters'][i]), original[i], pump)
            rows = dict(rows, raw_counts=filtered)
        net, load, start = self.strategy.compute(rows, pump)
        self.processed += len(stamps)
        for i in range(start, len(stamps)):
            stamp = int(stamps[i])
            if self.clock.take(stamp):
                yield stamp, net[i], original[i], load[i]
