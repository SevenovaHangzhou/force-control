"""Read-only, local fixed-orientation reach estimates. No ROS or motion gateway.

Each ray starts at the measured pose and accepts only a contiguous prefix. An
IK failure is a local search boundary, never proof of the global workspace.
"""
import time

import mink
import numpy as np
from scipy.interpolate import PPoly

from .errors import JogError
from .real_source import RealRollingSource


def estimate(model, positions, side, *, cap_m=.5, step_m=.005, ray_budget_s=1.):
    rays = []
    chain = model.chains[side]
    for axis in ('x+', 'x-', 'y+', 'y-', 'z+', 'z-'):
        source = RealRollingSource(model, positions, side)
        config = source.config
        origin = source.position.copy()
        mapped = model.direction_maps[side][axis]
        direction = source.world_rotation[:, 'xyz'.index(mapped[0])] * (1 if mapped[1] == '+' else -1)
        length, step = 0., step_m
        reason, detail = 'search_cap', '达到预览上限，仍可能继续移动'
        deadline = time.monotonic() + ray_budget_s
        while length < cap_m - 1e-9:
            if time.monotonic() >= deadline:
                reason, detail = 'budget', '搜索预算耗尽，已显示连续验证段'
                break
            q0 = config.q.copy()
            distance = min(step, cap_m-length)
            desired = origin + direction * (length+distance)
            source.task.set_target(mink.SE3.from_rotation_and_translation(source.rotation, desired))
            failure = None
            try:
                converged = False
                for _ in range(24):
                    if time.monotonic() >= deadline:
                        raise JogError('budget', '搜索预算耗尽，已显示连续验证段')
                    velocity = mink.solve_ik(config, [source.task, source.posture], .1, solver='daqp',
                        limits=source.limits, constraints=[source.freeze])
                    config.integrate_inplace(velocity, .1)
                    actual = config.get_transform_frame_to_world(chain.tip, 'body')
                    if (np.linalg.norm(actual.translation()-desired) <= 1e-5 and
                            np.linalg.norm((source.rotation.inverse() @ actual.rotation()).log()) <= 1e-4):
                        converged = True
                        break
                if not converged:
                    raise JogError('ik_boundary', '局部 IK 未收敛；未证明全局工作空间边界')
                q1 = config.q.copy()
                # Freeze all nonselected scalar joints exactly, including the lift.
                frozen = [i for n, i in model.qpos.items() if n not in chain.names]
                q1[frozen] = q0[frozen]
                config.update(q1)
                controlled = q1[source.qadr]
                if np.any(controlled < model.bounds[0]) or np.any(controlled > model.bounds[1]):
                    raise JogError('joint_margin', '达到关节位置余量')
                delta = q1[source.qadr]-q0[source.qadr]
                curve = PPoly(np.array([[np.zeros_like(delta)], [np.zeros_like(delta)],
                                       [delta], [q0[source.qadr]]]), [0., 1.])
                model.collision.check_configuration(config)
                model.collision.check_curve(curve, config)
                # Bound the displayed straight-ray approximation at 1/8 steps.
                for fraction in np.linspace(0, 1, 9):
                    config.update(q0 + (q1-q0)*fraction)
                    pose = config.get_transform_frame_to_world(chain.tip, 'body')
                    target = origin + direction * (length + distance*fraction)
                    if (np.linalg.norm(pose.translation()-target) > 5e-5 or
                            np.linalg.norm((source.rotation.inverse() @ pose.rotation()).log()) > 3.5e-4):
                        raise JogError('path_resolution', '直线路径近似精度不足')
                config.update(q1)
            except mink.NoSolutionFound:
                failure = ('ik_boundary', '局部 IK 无可行解；未证明全局工作空间边界')
            except JogError as exc:
                failure = (exc.code, str(exc))
            if failure:
                config.update(q0)
                if distance > .0005 and failure[0] != 'budget':
                    step = distance/2
                    continue
                reason, detail = failure
                if reason == 'ik_boundary':
                    margins = np.minimum(q0[source.qadr]-model.bounds[0], model.bounds[1]-q0[source.qadr])
                    nearest = min(source.indices, key=lambda i: margins[i])
                    gap = model.collision.check_configuration(config)
                    if margins[nearest] < 2e-4:
                        reason, detail = 'joint_margin', '接近关节位置余量：' + model.names[nearest]
                    elif gap <= model.collision.policy.minimum_distance_m+.0005:
                        reason, detail = 'collision_margin', '接近模型碰撞间距'
                break
            length += distance
        local_direction = source.world_rotation.T @ direction
        rays.append({'axis': axis, 'length_mm': length*1000, 'direction': local_direction.tolist(),
                     'reason': reason, 'detail': detail, 'capped': reason in ('search_cap', 'budget')})
    start = model.configuration(positions)
    base = start.data.body(chain.base)
    origin = base.xmat.reshape(3, 3).T @ (start.data.body(chain.tip).xpos-base.xpos)
    return {'frame': chain.base, 'origin_mm': (origin*1000).tolist(), 'rays': rays,
            'cap_mm': cap_m*1000, 'resolution_mm': .5, 'fixed_orientation': True,
            'collision': model.collision.info(), 'approximation_mm': .05,
            'note': '当前姿态的局部连续估计；其他轴保持。实际执行仍独立进行运动预检。'}


def worker(send, spec, positions, side):
    """Spawn target. The child owns its model/configuration and one CPU thread."""
    try:
        import os
        os.nice(10)
        from pathlib import Path
        from threadpoolctl import threadpool_limits
        from .real_collision import CollisionPolicy
        from .real_model import ArtifactMink
        with threadpool_limits(limits=1):
            model = ArtifactMink(spec['xml'], spec['parameters'], settings=spec['settings'],
                mesh_lookup=lambda path: Path(spec['meshes'][path]),
                collision_policy=CollisionPolicy(**spec['settings']['collision']),
                held_joint_names=spec['held'])
            if model.collision.sources != spec['sources']:
                raise JogError('model_changed', '碰撞模型文件已变化，请重新加载配置')
            send.send({'ok': True, 'direction_frame': spec['settings']['direction_frame'],
                       **estimate(model, positions, side)})
    except Exception as exc:
        send.send({'ok': False, 'error': getattr(exc, 'code', 'preview_failed'), 'message': str(exc)})
    finally:
        send.close()
