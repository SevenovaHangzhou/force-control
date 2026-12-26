"""Import the artifact's arm collision geometry; never derive it from visuals."""
from hashlib import sha256
import xml.etree.ElementTree as ET

import mujoco

from .errors import JogError
from .arm_layout import model_chains


def arm_collision_links(root, settings):
    joints = {j.get('name'): j for j in root.findall('joint')}
    children = {}
    for joint in joints.values():
        children.setdefault(joint.find('parent').get('link'), []).append(joint.find('child').get('link'))
    result = {}
    for side, chain in model_chains(ET.tostring(root, encoding='unicode'), settings).items():
        arm = [joints[n] for n in chain.names]
        if len(arm) != 7:
            raise JogError('collision_model', '碰撞模型需要每臂完整的 7 个受控关节')
        descendants = {j.find('child').get('link') for j in arm}
        pending = list(descendants)
        while pending:
            for link in children.get(pending.pop(), []):
                if link not in descendants:
                    descendants.add(link)
                    pending.append(link)
        result[side] = descendants
    if result.get('left', set()) & result.get('right', set()):
        raise JogError('collision_model', '双臂碰撞链不能共享下游连杆')
    return result


def _body_stl(raw):
    # MuJoCo uses convex hulls for mesh collisions but rejects STL files above
    # 200k faces before computing them. Keep all extreme vertices, never sample.
    count = int.from_bytes(raw[80:84], 'little')
    if count <= 200_000:
        return raw
    if len(raw) != 84 + 50 * count:
        raise JogError('collision_asset', '机身碰撞 STL 长度错误')
    import numpy as np
    from scipy.spatial import ConvexHull, QhullError

    triangle = np.dtype([('normal', '<f4', 3), ('points', '<f4', (3, 3)), ('attr', '<u2')])
    points = np.frombuffer(raw, triangle, offset=84)['points'].reshape(-1, 3)
    try:
        hull = ConvexHull(points)
    except QhullError as exc:
        raise JogError('collision_asset', '无法计算机身碰撞凸包') from exc
    faces = np.zeros(len(hull.simplices), dtype=triangle)
    faces['normal'] = hull.equations[:, :3]
    vertices = points[hull.simplices]
    a, b, c = vertices.transpose(1, 0, 2)
    flip = (np.cross(b - a, c - a) * faces['normal']).sum(axis=1) < 0
    vertices[flip] = vertices[flip, ::-1]
    faces['points'] = vertices
    return bytes(80) + len(faces).to_bytes(4, 'little') + faces.tobytes()


def _body_links(root, base, names, arm_links):
    """Only include structures whose transform to the mount is known at the target."""
    graph = {}
    for joint in root.findall('joint'):
        if joint.get('type') != 'fixed' and joint.get('name') not in names:
            continue
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        if parent in arm_links or child in arm_links:
            continue
        graph.setdefault(parent, set()).add(child)
        graph.setdefault(child, set()).add(parent)
    found, pending = {base}, [base]
    while pending:
        for link in graph.get(pending.pop(), ()):
            if link not in found:
                found.add(link)
                pending.append(link)
    return found


def artifact_model(xml, names, *, settings, mesh_lookup, collisions, include_body=False):
    root = ET.fromstring(xml)
    groups = arm_collision_links(root, settings) if collisions else {}
    arm_links = set().union(*groups.values()) if groups else set()
    keep = arm_links
    if collisions and include_body:
        keep = arm_links | _body_links(root, settings['base_frame'], names, arm_links)
    assets, sources = {}, []
    for tag in ('ros2_control', 'mujoco', 'gazebo', 'transmission'):
        for element in root.findall(tag):
            root.remove(element)
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
        for i, collision in enumerate(link.findall('collision')):
            if link.get('name') not in keep:
                link.remove(collision)
                continue
            collision.set('name', f'jog_collision_{link.get("name")}_{i}')
            geometry = collision.find('geometry')
            if geometry is None or len(geometry) != 1:
                raise JogError('collision_model', 'URDF 碰撞体必须包含一个明确的几何形状')
            mesh = geometry.find('mesh')
            if mesh is not None:
                uri = mesh.get('filename', '')
                source = mesh_lookup(uri[len('package://'):]) if uri.startswith('package://') else None
                if source is None or source.suffix.lower() != '.stl':
                    raise JogError('collision_asset', '碰撞 STL 缺失、不受支持或路径越界')
                raw = source.read_bytes()
                key = f'jog_collision_mesh_{len(assets)}.stl'
                assets[key] = raw if link.get('name') in arm_links else _body_stl(raw)
                mesh.set('filename', key)
                sources.append({'link': link.get('name'), 'uri': uri, 'sha256': sha256(raw).hexdigest()})
            elif geometry[0].tag not in ('box', 'sphere', 'cylinder'):
                raise JogError('collision_model', '不支持的 URDF 碰撞几何')
    if collisions:
        controlled = {j.find('child').get('link') for j in root.findall('joint') if j.get('name') in names}
        for link in root.findall('link'):
            name = link.get('name')
            physical = name in controlled or link.find('inertial') is not None
            if name in arm_links and physical and not link.findall('collision'):
                raise JogError('collision_model', f'受控连杆或末端工具 {name} 缺少碰撞几何')
    extension = ET.SubElement(root, 'mujoco')
    ET.SubElement(extension, 'compiler', fusestatic='false', discardvisual='true', inertiafromgeom='false')
    try:
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'), assets)
    except ValueError as exc:
        raise JogError('collision_model', f'运行 URDF 碰撞模型加载失败：{exc}') from exc
    return model, groups, sources
