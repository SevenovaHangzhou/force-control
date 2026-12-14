"""Empirical training support; never a guarantee of compensated wrench error."""
import hashlib
import json
from pathlib import Path
import numpy as np


class TrainingSupport:
    def __init__(self, path, compensator, bundle_path):
        config=json.loads(Path(path).read_text())
        if config.get('schema')!='la77-empirical-coverage-v1' or config.get('force_error_guaranteed') is not False:
            raise ValueError('Unsupported training support schema')
        if config['bundle_sha256']!=hashlib.sha256(Path(bundle_path).read_bytes()).hexdigest():
            raise ValueError('Training support does not match the compensation bundle')
        if config['model_sha256']!=compensator.bundle['model_sha256']:
            raise ValueError('Training support does not match the frozen URDF')
        if set(config['sides'])!=set(compensator.models):
            raise ValueError('Training support side bindings differ')
        self.sides={}
        for side,spec in config['sides'].items():
            anchors=np.asarray(spec['anchors_17d'],float)
            joints=np.asarray(spec['joint_anchors_rad'],float)
            if anchors.ndim!=2 or anchors.shape[1]!=17 or joints.shape!=(len(anchors),7) or len(anchors)<2:
                raise ValueError('Invalid training support anchor dimensions')
            if not np.isfinite(anchors).all() or not np.isfinite(joints).all():
                raise ValueError('Nonfinite training support anchors')
            frozen=compensator.models[side]['anchors']
            model = compensator.bundle['sides'][side]['model']
            expected = frozen if model['kind'] == 'physical_rbf' else np.asarray(model['training_anchors'])
            if anchors.shape!=expected.shape or not np.allclose(anchors,expected,rtol=0,atol=1e-10):
                raise ValueError('Support anchors differ from calibrated training anchors')
            distance=np.linalg.norm(anchors[:,None]-anchors[None,:],axis=2)
            joint_distance=np.abs(joints[:,None]-joints[None,:]).max(axis=2)
            np.fill_diagonal(distance,np.inf)
            np.fill_diagonal(joint_distance,np.inf)
            feature_radius=float(distance.min(axis=1).max())
            joint_radius=float(joint_distance.min(axis=1).max())
            if not np.isclose(feature_radius,spec['feature_distance_limit'],rtol=1e-12,atol=1e-12) or not np.isclose(joint_radius,spec['joint_max_distance_limit_rad'],rtol=1e-12,atol=1e-12):
                raise ValueError('Support radii differ from training-only derivation')
            self.sides[side]=(anchors,joints,feature_radius,joint_radius)

    def assess(self, side, gravity, joints):
        gravity,joints=np.asarray(gravity,float),np.asarray(joints,float)
        if gravity.shape!=(3,) or joints.shape!=(7,) or not np.isfinite(gravity).all() or not np.isfinite(joints).all():
            raise ValueError('Support assessment needs finite 3D gravity and seven joints')
        anchors,q,feature_radius,joint_radius=self.sides[side]
        x=np.r_[gravity/9.80665,np.sin(joints),np.cos(joints)]
        fd=float(np.linalg.norm(anchors-x,axis=1).min())
        # Keep raw joint winding: equal sine/cosine need not mean equal hose geometry.
        jd=float(np.abs(q-joints).max(axis=1).min())
        return {'coverage_supported':bool(fd<=feature_radius and jd<=joint_radius),
                'feature_distance':fd,'joint_max_distance_rad':jd,
                'feature_radius':feature_radius,'joint_radius_rad':joint_radius,
                'force_error_guaranteed':False}
