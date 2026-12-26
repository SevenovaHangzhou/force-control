"""Bind Mink to live arm facts, without starting a node or a motion publisher."""
import json
from pathlib import Path

from .errors import JogError


def load_settings(path):
    import yaml
    settings = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    required = {'base_frame', 'direction_frame', 'arms', 'collision'}
    if not isinstance(settings, dict) or set(settings) != required:
        raise ValueError('jog config requires base_frame, direction_frame, arms and collision')
    if any(not isinstance(settings[k], str) or not settings[k].strip()
           for k in ('base_frame', 'direction_frame')):
        raise ValueError('jog frames must be non-empty names')
    arms = settings['arms']
    if (not isinstance(arms, dict) or not arms or not set(arms) <= {'left', 'right'}
            or any(not isinstance(tip, str) or not tip.strip() for tip in arms.values())
            or len(set(arms.values())) != len(arms)):
        raise ValueError('jog arms must map left/right to distinct explicit TCP links')
    if settings['collision'] is not None:
        from .real_collision import CollisionPolicy
        try:
            CollisionPolicy(**settings['collision'])
        except (TypeError, JogError) as exc:
            raise ValueError('invalid jog collision policy: ' + str(exc)) from exc
    return settings


class Runtime:
    def __init__(self, xml, names, parameters, settings, mesh_lookup, exit_log=None):
        from .observer import ReadOnlyJog
        self.observer = ReadOnlyJog(xml, None, joint_names=names, settings=settings)
        from .reach_preview import position_tolerances
        self.reach_tolerances = position_tolerances(xml)
        self.keyboard = None
        self.reach_spec = None
        if parameters is not None:
            from ..arm.rolling_axes import held_scope_axes
            try:
                held = held_scope_axes(xml, names, parameters['joints'])
                arm_names = {n for chain in self.observer.layout.model_chains.values() for n in chain.names}
                if set(held) & arm_names:
                    raise ValueError('Rolling 不得遗漏配置中的机械臂关节，命令未发送')
            except ValueError as exc:
                raise JogError('real_axes', str(exc)) from exc
            if settings['collision'] is None:
                raise JogError('collision_policy', '未配置碰撞策略，末端命令未发送')
            from .real_collision import CollisionPolicy
            from .real_keyboard import RealKeyboard
            from .real_model import ArtifactMink

            model = ArtifactMink(xml, parameters, settings=settings, mesh_lookup=mesh_lookup,
                                 collision_policy=CollisionPolicy(**settings['collision']),
                                 held_joint_names=held)
            self.keyboard = RealKeyboard(model, self.observer, exit_log=exit_log)
            self.reach_spec = {'xml': xml, 'parameters': parameters, 'settings': settings,
                'held': held, 'sources': model.collision.sources,
                'meshes': {item['uri'][len('package://'):]:
                           str(mesh_lookup(item['uri'][len('package://'):]))
                           for item in model.collision.sources}}

    def ingest(self, status):
        age = status.get('feedback_age_s')
        if age is not None:
            self.observer.ingest({'readonly': True, 'domain_id': None, 'source_valid': True,
                'model_sha256': status['runtime_identity']['model_sha256'],
                'observed': {'positions': status['positions'],
                             'rolling': (status.get('rolling') or {}).get('controller')},
                'receive_age_s': {'positions': age}})

    def close(self):
        if self.keyboard:
            self.keyboard.monitor.close()


def identity(control):
    output = control.jog_output
    parameters = output.bridge.rolling_parameters if output else None
    return json.dumps([control.model.source_sha256 if control.model else None,
                       list(control.joint_names), parameters], sort_keys=True)
