"""Finite TCP pose requests. Millimetres/degrees at the API, explicit frames."""
import math

from .cartesian_input import ANGULAR_SPEED_OPTIONS_DEG_S
from .commands import SPEED_OPTIONS_MM_S
from .errors import JogError


def vector(value, name, limit=None):
    if (not isinstance(value, list) or len(value) != 3 or
            any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise JogError('bad_pose', f'{name} 必须包含三个有限数值；空白不能代替 0')
    if limit is not None and any(abs(v) > limit for v in value):
        raise JogError('bad_pose', f'{name} 各项必须在 ±{limit:g}° 内')
    return list(map(float, value))


def pose_command(action, body, frame):
    if any(k in body for k in ('robot_direction', 'robot_rotation', 'distance_mm', 'direction', 'rotation_frame')):
        raise JogError('bad_pose', '位姿目标不能混入方向点动命令')
    command = {'continuous': False, 'kind': action}
    if action == 'move_rpy':
        if body.get('frame') != 'j7' or any(k in body for k in ('target_xyz_mm', 'target_rpy_deg')):
            raise JogError('bad_pose', '相对 RPY 必须使用 J7 局部坐标系')
        delta = vector(body.get('relative_rpy_deg'), '相对 RPY', 180)
        if not any(delta):
            raise JogError('bad_pose', '相对 RPY 不能全部为 0')
        command.update(frame='j7', relative_rpy_deg=delta)
    elif action == 'move_pose':
        if body.get('frame') != frame or 'relative_rpy_deg' in body:
            raise JogError('bad_pose', f'绝对 TCP 位姿必须使用 {frame} 坐标系')
        if not any(k in body for k in ('target_xyz_mm', 'target_rpy_deg')):
            raise JogError('bad_pose', '请提供绝对 XYZ 或 RPY 目标')
        command['frame'] = frame
        for key in ('target_xyz_mm', 'target_rpy_deg'):
            if key in body:
                command[key] = vector(body[key], key, 180 if key == 'target_rpy_deg' else None)
    else:
        raise JogError('bad_request', '未知位姿移动请求')
    for key, options, needed in (
        ('speed_mm_s', SPEED_OPTIONS_MM_S, 'target_xyz_mm' in command),
        ('speed_deg_s', ANGULAR_SPEED_OPTIONS_DEG_S, action == 'move_rpy' or 'target_rpy_deg' in command)):
        speed = body.get(key, options[0] if not needed else None)
        if type(speed) not in (int, float) or speed not in options:
            raise JogError('bad_speed', '请选择有效的平移或旋转速度档位')
        command[key] = float(speed)
    return command
