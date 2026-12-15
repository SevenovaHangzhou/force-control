"""Explicit deployment facts. Loading does not connect to the robot."""
import json
from pathlib import Path

from .core import Admittance, positive


def load(path):
    path = Path(path).resolve()
    data = json.loads(path.read_text())
    if data['schema'] != 'admittance-integration-v1':
        raise ValueError('UNSUPPORTED_CONFIG')
    for section in ('execution', 'finite'):
        if type(data[section]['enabled']) is not bool:
            raise ValueError(section + '.enabled must be boolean')
    if data['execution']['enabled'] and data['finite']['enabled']:
        raise ValueError('ONLY_ONE_EXECUTION_FRONTEND_MAY_BE_ENABLED')
    for key in ('status_period_s', 'quality_timeout_s'):
        positive(data[key], key)
    model = Path(data['model_path'])
    if not model.is_absolute():
        model = path.parent / model
    xml = model.read_text()
    cores = {side: Admittance(xml, cfg) for side, cfg in data['arms'].items()}
    if not cores or any(k != c.arm for k, c in cores.items()):
        raise ValueError('INVALID_ARM_CONFIG')
    return data, cores
