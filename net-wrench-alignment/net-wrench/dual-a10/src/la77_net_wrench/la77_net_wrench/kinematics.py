"""Vectorized sensor gravity from the frozen URDF. No translation is needed."""
import math
import xml.etree.ElementTree as ET

import numpy as np


def rpy(text):
    r, p, y = [float(v) for v in text.split()]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


class SensorGravity:
    def __init__(self, xml, tip):
        parents = {j.find('child').get('link'):j for j in ET.fromstring(xml).findall('joint')}
        chain = []
        while tip in parents:
            j = parents[tip]
            o = j.find('origin')
            axis = j.find('axis')
            a = np.array([float(v) for v in (axis.get('xyz') if axis is not None else '1 0 0').split()])
            if j.get('type') == 'fixed':
                a = np.array([1.,0.,0.])
            elif np.linalg.norm(a) == 0:
                raise ValueError('Zero joint axis: '+j.get('name'))
            else:
                a /= np.linalg.norm(a)
            chain.append((j.get('name'), j.get('type'), rpy(o.get('rpy','0 0 0') if o is not None else '0 0 0'), a))
            tip = j.find('parent').get('link')
        if tip != 'base_footprint':
            raise ValueError('Expected frozen base_footprint gravity frame')
        self.chain = chain[::-1]
        self.names = [name for name, kind, _, _ in self.chain if kind not in ('fixed',)]
        self.rotations = []
        origin = np.eye(3)
        for name, kind, rotation, axis in self.chain:
            origin = origin @ rotation
            if kind in ('revolute', 'continuous'):
                x, y, z = axis
                skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
                self.rotations.append((name, origin, np.outer(axis, axis), skew))
                origin = np.eye(3)
            elif kind not in ('fixed', 'prismatic'):
                raise ValueError('Unsupported joint: '+kind)
        self.final_rotation = origin

    def force_base(self, positions, index, force):
        """Rotate a sensor force into base_footprint at its own sample index."""
        f = self.final_rotation @ force
        for name, origin, outer, skew in reversed(self.rotations):
            angle = positions[name][index]
            c, s = math.cos(angle), math.sin(angle)
            f = origin @ (c*f + (1-c)*(outer @ f) + s*(skew @ f))
        return f

    def gravity(self, positions):
        n = len(next(iter(positions.values())))
        gravity = np.zeros((n, 3))
        gravity[:, 2] = -9.80665
        if self.rotations:
            q = np.column_stack([positions[name] for name, _, _, _ in self.rotations])
            cosine, sine = np.cos(q), np.sin(q)
            for j, (_, origin, outer, skew) in enumerate(self.rotations):
                gravity = gravity @ origin
                c, s = cosine[:, j:j+1], sine[:, j:j+1]
                # Row vector g^T R is equivalent to R^T g in sensor coordinates.
                gravity = c*gravity + (1-c)*(gravity @ outer) + s*(gravity @ skew)
        return gravity @ self.final_rotation
