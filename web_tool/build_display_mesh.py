"""Build a compressed visual-only mesh pack. Never edit URDF or physics assets."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import xml.etree.ElementTree as ET

import fast_simplification
import numpy as np

STL_FACE = np.dtype([('normal', '<f4', 3), ('xyz', '<f4', (3, 3)), ('flags', '<u2')])


def cluster(points, resolution):
    # Weld nearby vertices before simplification, including CAD export seams.
    low = points.min(axis=0)
    grid = np.rint((points - low) * (resolution / np.ptp(points, axis=0).max())).astype(np.int64)
    key = (grid[:, 0] << 32) | (grid[:, 1] << 16) | grid[:, 2]
    _, indices = np.unique(key, return_inverse=True)
    indices = indices.ravel()
    counts = np.bincount(indices)
    vertices = np.column_stack([np.bincount(indices, weights=axis) / counts for axis in points.T])
    faces = indices.reshape(-1, 3)
    a, b, c = faces.T
    return vertices, faces[(a != b) & (a != c) & (b != c)]


def simplify(path):
    raw = path.read_bytes()
    n = struct.unpack_from('<I', raw, 80)[0]
    if not n or len(raw) != 84 + n * STL_FACE.itemsize:
        raise ValueError(f'Expected a binary STL: {path}')
    points = np.frombuffer(raw, dtype=STL_FACE, offset=84)['xyz'].reshape(-1, 3)
    bounds = np.array([points.min(0), points.max(0)])
    span = np.ptp(bounds, axis=0).max()
    if not np.isfinite(bounds).all() or span <= 0:
        raise ValueError(f'Invalid source bounds: {path}')
    for resolution, target in ((260, 8000), (420, 16000), (620, 32000), (220, None), (140, None)):
        vertices, faces = cluster(points, resolution)
        if target and len(faces) > target:
            vertices, faces = fast_simplification.simplify(vertices, faces, target_count=target, agg=4)
        if not len(faces) or not np.isfinite(vertices).all():
            continue
        # Order by first use so most index differences fit in a few bits.
        used, first, inverse = np.unique(faces.ravel(), return_index=True, return_inverse=True)
        if len(used) > 65535:
            continue
        order = np.argsort(first)
        vertices = vertices[used[order]]
        faces = np.argsort(order)[inverse.ravel()].reshape(-1, 3)
        low, high = vertices.min(0), vertices.max(0)
        error = np.abs(np.array([low, high]) - bounds).max()
        if error > span * .01:
            continue
        size = high - low
        coords = np.rint((vertices - low) * 65535 / np.where(size > 0, size, 1))
        header = dict(low=low.tolist(), size=size.tolist(), vertices=len(vertices), faces=len(faces))
        return header, encode(coords) + encode(faces), int(n), float(error / span)
    raise ValueError(f'Cannot retain the visual bounds within 1%: {path}')


def encode(values):
    # Little-endian 16-bit modular deltas, zigzag, then separate low and high bytes.
    flat = values.astype('<u2').ravel()
    delta = np.diff(flat, prepend=np.uint16(0)).astype(np.int16)
    encoded = ((delta << 1) ^ (delta >> 15)).astype('<u2')
    return encoded.view(np.uint8).reshape(-1, 2).T.tobytes()


def build(urdf, package, output):
    xml = urdf.read_bytes()
    digest = hashlib.sha256(xml).hexdigest()
    uris = sorted({m.attrib['filename'] for m in ET.fromstring(xml).findall('link/visual/geometry/mesh')})
    if not uris:
        raise ValueError('No visual meshes')
    prefix = f'package://{package.name}/'
    entries, payload = {}, bytearray()
    source_bytes = source_faces = display_faces = 0
    max_error = 0.
    for i, uri in enumerate(uris):
        if not uri.startswith(prefix) or not uri.lower().endswith('.stl'):
            raise ValueError(f'Unexpected visual mesh: {uri}')
        path = (package / uri[len(prefix):]).resolve()
        if not path.is_relative_to(package):
            raise ValueError('Visual outside package')
        entry, data, count, error = simplify(path)
        entries['/mesh/' + uri[len('package://'):]] = entry
        payload.extend(data)
        source_bytes += path.stat().st_size
        source_faces += count
        display_faces += entry['faces']
        max_error = max(max_error, error)
        print(f"{i+1}/{len(uris)} {path.name}: {count} -> {entry['faces']} faces, bounds {error:.3%}", flush=True)
    header = json.dumps(dict(version=1, model=digest, meshes=entries),
                        allow_nan=False, separators=(',', ':')).encode()
    packed = gzip.compress(struct.pack('<I', len(header)) + header + payload, compresslevel=6, mtime=0)
    output.mkdir(parents=True, exist_ok=True)
    dest = output / f'v1-{digest}.bin'
    with tempfile.NamedTemporaryFile(dir=output, delete=False) as tmp:
        tmp.write(packed)
    Path(tmp.name).replace(dest)
    print(f'{dest}: {source_bytes} -> {len(packed)} bytes, {source_faces} -> {display_faces} faces, max bounds error {max_error:.3%}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True, help='Exact robot_description XML, preserving whitespace')
    parser.add_argument('--package', type=Path, required=True, help='ROS package directory containing the visual meshes')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'public' / 'display')
    args = parser.parse_args()
    build(args.urdf, args.package.resolve(), args.output)
