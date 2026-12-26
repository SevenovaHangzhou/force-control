"""Explicit deployment frames, bound to the live controller joint order."""
import xml.etree.ElementTree as ET

from .errors import JogError
from .model import Chain


def model_chains(xml, settings):
    chains = {side: Chain(xml, settings['base_frame'], tip, margin=0)
              for side, tip in settings['arms'].items()}
    if not chains or any(len(chain.names) != 7 for chain in chains.values()):
        raise JogError('real_axes', '末端配置需要完整的 7 轴机械臂链')
    return chains


class ArmLayout:
    def __init__(self, xml, names, settings, *, observation_only=False):
        self.model_chains = model_chains(xml, settings)
        self.names = tuple(names)
        if ((not observation_only and len(self.names) not in (7, 14, 15))
                or len(set(self.names)) != len(self.names)):
            raise JogError('real_axes', '受控轴必须为完整单臂或双臂，且不能重复')
        selected = set(self.names)
        self.chains = {side: chain for side, chain in self.model_chains.items()
                       if set(chain.names) <= selected}
        covered = {n for chain in self.chains.values() for n in chain.names}
        self.auxiliary_names = tuple(n for n in self.names if n not in covered)
        if not self.chains:
            raise JogError('real_axes', '末端链与运行控制器关节不一致')
        if not observation_only and self.auxiliary_names:
            parents = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
            mount_axes, seen, link = set(), set(), settings['base_frame']
            while link in parents and link not in seen:
                seen.add(link)
                joint = parents[link]
                if joint.get('type') == 'prismatic':
                    mount_axes.add(joint.get('name'))
                link = joint.find('parent').get('link')
            if (len(self.names) != 15 or len(self.chains) != 2 or len(self.auxiliary_names) != 1
                    or not set(self.auxiliary_names) <= mount_axes):
                raise JogError('real_axes', '附加 Rolling 轴必须是双臂规划基座上游的辅助移动轴')
        if observation_only:
            model_names = {j.get('name') for j in ET.fromstring(xml).findall('joint')
                           if j.get('type') in ('revolute', 'prismatic')}
            if not selected <= model_names:
                raise JogError('real_axes', '观测轴不在运行模型中')
        self.kind = 'dual' if len(self.chains) == 2 else next(iter(self.chains))
