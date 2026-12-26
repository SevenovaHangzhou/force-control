"""Bind an arm-only producer to its shared scope without commanding auxiliary axes."""
import xml.etree.ElementTree as ET


def held_scope_axes(xml, scope_names, rolling_names):
    scope, rolling = tuple(scope_names), tuple(rolling_names)
    if (not scope or not rolling or len(set(scope)) != len(scope)
            or len(set(rolling)) != len(rolling) or not set(rolling) <= set(scope)
            or tuple(n for n in scope if n in rolling) != rolling):
        raise ValueError('Rolling 轴必须按操作台轴序组成非重复子集，命令未发送')
    joints = {j.get('name'): j for j in ET.fromstring(xml).findall('joint')}
    held = tuple(n for n in scope if n not in rolling)
    if any(n not in joints for n in scope) or any(joints[n].get('type') != 'prismatic' for n in held):
        raise ValueError('Rolling 只能排除模型中明确的辅助移动轴，命令未发送')
    return held
