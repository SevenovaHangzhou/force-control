"""Constrained 14-axis approach, unilateral braking and fixed hold on a synthetic model."""
import numpy as np
from time import perf_counter_ns
import xml.etree.ElementTree as ET
from types import SimpleNamespace
from scipy.spatial.transform import Rotation
from admittance_pipeline.dual_tracking import DualTrackingSource

from integ_operator_web.cartesian.real_model import ArtifactMink
from integ_operator_web.cartesian.real_collision import CollisionPolicy


def model():
    root = ET.Element('robot', name='offline')
    ET.SubElement(root, 'link', name='mount')
    for side, y in (('left', -.07), ('right', .07)):
        parent = 'mount'
        for i, axis in enumerate(('1 0 0', '0 1 0', '0 0 1', '1 0 0', '0 1 0', '0 0 1', '0 0 1'), 1):
            name = f'{side}_link{i}'
            link = ET.SubElement(root, 'link', name=name)
            inertia = ET.SubElement(link, 'inertial')
            ET.SubElement(inertia, 'mass', value='1')
            ET.SubElement(inertia, 'inertia', ixx='1', iyy='1', izz='1', ixy='0', ixz='0', iyz='0')
            shape = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
            ET.SubElement(shape, 'sphere', radius='.04')
            joint = ET.SubElement(root, 'joint', name=f'{side}_joint{i}', type='prismatic' if i < 4 else 'revolute')
            ET.SubElement(joint, 'parent', link=parent)
            ET.SubElement(joint, 'child', link=name)
            ET.SubElement(joint, 'axis', xyz=axis)
            ET.SubElement(joint, 'origin', xyz=f'.12 {y if i == 1 else 0} 0')
            ET.SubElement(joint, 'limit', lower='-2', upper='2', velocity='1')
            parent = name
    names = [f'{side}_joint{i}' for side in ('right', 'left') for i in range(1, 8)]
    parameters = {'joints': names, 'joint_position_lower': [-2.] * 14,
        'joint_position_upper': [2.] * 14, 'joint_velocity_limits': [1.] * 14,
        'joint_acceleration_limits': [2.] * 14, 'position_margin': .05,
        'replace_lead_ms': 4, 'max_horizon_ms': 600, 'buffer_capacity': 64}
    settings = {'base_frame': 'mount', 'direction_frame': 'mount',
        'arms': {'left': 'left_link7', 'right': 'right_link7'},
        'collision': {'minimum_distance_m': .03, 'detection_distance_m': .12, 'gain': .05}}
    return ArtifactMink(ET.tostring(root, encoding='unicode'), parameters, settings=settings,
        mesh_lookup=lambda _: None, collision_policy=CollisionPolicy(**settings['collision']))



model = model()
positions = dict.fromkeys(model.names, 0.)
source = DualTrackingSource(model, positions, dict(response_s=.02, pose_gain=[1.]*6, max_twist=[.05]*6))
targets = {}
for side, chain in model.chains.items():
    frame = source.config.get_transform_frame_to_world(chain.tip, "body")
    targets[side] = SimpleNamespace(arm=side, frame_id=chain.base, tcp_frame=chain.tip,
        target_xyz=frame.translation().copy(), target_quaternion=Rotation.from_matrix(frame.rotation().as_matrix()).as_quat(),
        linear_velocity=[.01, 0., 0.], angular_velocity=[0., 0., 0.])
step = 20_000_000
source.set_targets(targets)
approach = source.rollout(source.anchor, [step, 2*step, 3*step], np.zeros(6))
source.validate([source.anchor, *approach])
for side in source.sides:
    assert np.max(np.abs(approach[-1].q[source.axis_indices[side]])) > 1e-6, side
source.set_targets(targets, {"left"})
anchor = approach[-1]
held = source.rollout(anchor, [anchor.time_ns+step*i for i in range(1, 17)], np.zeros(6))
source.validate([anchor, *held])
left, right = [source.axis_indices[arm] for arm in source.sides]
for knot in held[-4:]:
    assert np.max(np.abs(knot.v[left])) < 1e-8, knot.v[left]
    assert np.max(np.abs(knot.q[left] - held[-1].q[left])) < 1e-8
assert np.max(np.abs(held[-1].q[right] - anchor.q[right])) > 1e-6
print("PASS real Mink 14-axis path, left braking and fixed hold while right keeps tracking")

durations = []
times = [held[-1].time_ns + step*i for i in range(1, 9)]
for _ in range(100):
    start = perf_counter_ns()
    trajectory = source.rollout(held[-1], times, np.zeros(6))
    source.validate([held[-1], *trajectory])
    durations.append((perf_counter_ns() - start) / 1e6)
print("8-knot windows with collision checks, n=100, milliseconds")
print(dict(zip(("min", "p50", "p95", "p99", "max"), np.percentile(durations, [0, 50, 95, 99, 100]).tolist())))
