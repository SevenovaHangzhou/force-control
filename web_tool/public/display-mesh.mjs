// The live URDF still supplies every link, transform, scale and TCP.
// Only replace the matching visual mesh payloads, never collision geometry.
import * as THREE from './vendor/three.module.min.js';

function decode(bytes, start, count) {
  const data = new Uint16Array(count);
  let value = 0;
  for (let i = 0; i < count; i++) {
    const encoded = bytes[start + i] | (bytes[start + count + i] << 8);
    value = (value + ((encoded >>> 1) ^ -(encoded & 1))) & 65535;
    data[i] = value;
  }
  return data;
}

export function unpack(bytes, hash) {
  const length = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength).getUint32(0, true);
  let offset = 4 + length;
  if (offset > bytes.length) throw Error('显示资源索引不完整');
  const header = JSON.parse(new TextDecoder().decode(bytes.subarray(4, offset)));
  if (header.version !== 1 || header.model !== hash) throw Error('显示资源版本与模型不一致');
  const geometries = new Map();
  for (const [path, {vertices, faces, low, size}] of Object.entries(header.meshes)) {
    if (!Number.isInteger(vertices) || vertices < 3 || vertices > 65535 ||
        !Number.isInteger(faces) || faces < 1 || offset + 6 * (vertices + faces) > bytes.length ||
        low.length !== 3 || size.length !== 3 || ![...low, ...size].every(Number.isFinite)) {
      throw Error('显示资源格式无效');
    }
    const coords = decode(bytes, offset, 3 * vertices);
    offset += 6 * vertices;
    const indices = decode(bytes, offset, 3 * faces);
    offset += 6 * faces;
    if (indices.some(i => i >= vertices)) throw Error('显示资源顶点索引无效');
    const positions = new Float32Array(coords.length);
    for (let i = 0; i < coords.length; i++) {
      const axis = i % 3;
      positions[i] = low[axis] + size[axis] * (coords[i] / 65535);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setIndex(new THREE.BufferAttribute(indices, 1));
    geometries.set(path, geometry);
  }
  if (offset !== bytes.length || !geometries.size) throw Error('显示资源长度无效');
  return geometries;
}

export async function loadDisplayMeshes(hash) {
  if (!/^[a-f0-9]{64}$/.test(hash) || !globalThis.DecompressionStream) return null;
  try {
    const response = await fetch(`/static/display/v1-${hash}.bin`);
    if (!response.ok) return null;
    const raw = response.body.pipeThrough(new DecompressionStream('gzip'));
    return unpack(new Uint8Array(await new Response(raw).arrayBuffer()), hash);
  } catch (error) {
    console.warn('轻量显示资源不可用，回退到原始网格', error);
    return null;
  }
}
