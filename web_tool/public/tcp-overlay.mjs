import * as THREE from './vendor/three.module.min.js';
const reachVisible = () => false;

// One overlay works with the existing arm viewer or the standalone jog viewer.
export class TcpOverlay {
  constructor(scene, dirty) {
    this.dirty = dirty;
    this.group = new THREE.Group(); this.group.matrixAutoUpdate = false;
    scene.add(this.group);
    this.range = new THREE.Group(); this.group.add(this.range);
    this.positions = new Float32Array(4000*3);
    this.geometry = new THREE.BufferGeometry();
    this.geometry.setAttribute('position', new THREE.BufferAttribute(this.positions, 3));
    this.geometry.setDrawRange(0, 0);
    this.trail = new THREE.Line(this.geometry, new THREE.LineBasicMaterial({color: 0x62d9ff}));
    this.trail.frustumCulled = false;
    this.group.add(this.trail);
    this.marker = new THREE.Mesh(new THREE.SphereGeometry(.007, 12, 8),
      new THREE.MeshBasicMaterial({color: 0xffffff, depthTest: false, depthWrite: false, toneMapped: false}));
    this.marker.renderOrder = 17;
    this.group.add(this.marker);
    this.axes = new THREE.AxesHelper(.05); this.group.add(this.axes);
    this.trails = new Map(); this.points = []; this.enabled = false;
    this.group.visible = false;
  }
  setEnabled(enabled) { this.enabled = enabled; this.group.visible = enabled && Boolean(this.state?.feedback_fresh); this.dirty(); }
  update(robot, state) {
    this.state = state;
    this.group.visible = this.enabled && Boolean(state?.feedback_fresh && state.tcp_mm);
    if (!this.group.visible) { this.setReach(null); return; }
    const frame = robot?.links[state.frame], tip = robot?.links[state.tip];
    if (!frame || !tip) throw new Error('共享模型缺少所选臂参考系或 TCP');
    robot.updateMatrixWorld(true);
    this.group.matrix.copy(frame.matrixWorld);
    const p = new THREE.Vector3(...state.tcp_mm.map(v => v/1000));
    const displayed = frame.worldToLocal(tip.localToWorld(new THREE.Vector3(...state.tcp_xyz_m)));
    const alignment = displayed.distanceTo(p)*1000;
    if (alignment > .01) { this.group.visible = false; throw new Error(`共享模型 TCP 不一致（${alignment.toFixed(3)} mm）`); }
    if (state.model_identity !== this.identity) {
      this.identity = state.model_identity;
      this.points = this.trails.get(this.identity) || [];
      this.trails.set(this.identity, this.points);
    }
    if (!this.points.length || this.points.at(-1).distanceToSquared(p) > 1e-14) {
      this.points.push(p.clone()); if (this.points.length > 4000) this.points.shift();
    }
    this.points.forEach((point, i) => point.toArray(this.positions, i*3));
    this.geometry.attributes.position.needsUpdate = true; this.geometry.setDrawRange(0, this.points.length);
    this.marker.position.copy(p); this.axes.position.copy(p);
    if (this.preview && !reachVisible(this.preview, state, performance.now())) this.setReach(null);
    this.dirty();
  }
  clear() { this.points.length = 0; this.geometry.setDrawRange(0, 0); this.dirty(); }
  setReach(preview) {
    const resources = new Set();
    for (const object of [...this.range.children]) {
      object.traverse(child => {
        if (child.geometry) resources.add(child.geometry);
        for (const material of [child.material].flat()) {
          if (material?.map) resources.add(material.map);
          if (material) resources.add(material);
        }
      });
      this.range.remove(object);
    }
    for (const resource of resources) resource.dispose();
    this.preview = preview;
    if (preview && reachVisible(preview, this.state, performance.now())) {
      const origin = new THREE.Vector3(...preview.origin_mm.map(v => v/1000));
      for (const ray of preview.rays) {
        const color = {x: 0xff6670, y: 0x65ffa0, z: 0x63c6ff}[ray.axis[0]];
        const end = origin.clone().addScaledVector(new THREE.Vector3(...ray.direction), ray.length_mm/1000);
        // WebGL ignores wide LineBasicMaterial lines on common drivers. Draw
        // actual beam geometry so the rays remain visible in the whole model.
        const beam = new THREE.Group(); beam.name = `tcp-range-${ray.axis}`;
        const direction = new THREE.Vector3(...ray.direction).normalize(), length = ray.length_mm/1000;
        for (let offset = 0; offset < length; offset += ray.axis[1] === '+' ? length : .032) {
          const size = Math.min(ray.axis[1] === '+' ? length : .020, length-offset);
          for (const [radius, opacity] of [[.009, .4], [.004, 1]]) {
            const core = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, size, 8),
              new THREE.MeshBasicMaterial({color, depthTest: false, depthWrite: false,
                transparent: opacity < 1, opacity, toneMapped: false,
                blending: opacity < 1 ? THREE.AdditiveBlending : THREE.NormalBlending}));
            core.position.copy(origin).addScaledVector(direction, offset+size/2);
            core.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
            core.renderOrder = opacity < 1 ? 13 : 14; beam.add(core);
          }
        }
        for (const [radius, opacity] of [[.019, .4], [.012, 1]]) {
          const endpoint = new THREE.Mesh(new THREE.SphereGeometry(radius, 16, 12),
            new THREE.MeshBasicMaterial({color, depthTest: false, depthWrite: false, toneMapped: false,
              transparent: opacity < 1, opacity,
              blending: opacity < 1 ? THREE.AdditiveBlending : THREE.NormalBlending}));
          endpoint.name = opacity === 1 ? `tcp-endpoint-${ray.axis}` : `tcp-endpoint-glow-${ray.axis}`;
          endpoint.position.copy(end); endpoint.renderOrder = 15; beam.add(endpoint);
        }
        this.range.add(beam);
        if (ray.length_mm < 1) continue;
        const canvas = document.createElement('canvas'); canvas.width = 384; canvas.height = 64;
        const ctx = canvas.getContext('2d');
        ctx.fillStyle = '#101719dc'; ctx.fillRect(0, 0, 384, 64);
        ctx.font = 'bold 28px sans-serif'; ctx.fillStyle = new THREE.Color(color).getStyle();
        ctx.fillText(`${ray.axis.toUpperCase()} ${ray.capped ? '≥' : '≈'}${ray.length_mm.toFixed(1)} mm`, 10, 43);
        const texture = new THREE.CanvasTexture(canvas); texture.colorSpace = THREE.SRGBColorSpace;
        const label = new THREE.Sprite(new THREE.SpriteMaterial({map: texture,
          depthTest: false, depthWrite: false, sizeAttenuation: false, toneMapped: false}));
        label.renderOrder = 13;
        label.position.copy(end).addScaledVector(direction, .025).add(new THREE.Vector3(0, 0, .015));
        label.scale.set(.09, .015, 1);
        this.range.add(label);
      }
    }
    this.dirty();
  }
  focus(camera, controls) {
    if (!this.group.visible) return;
    const target = this.group.localToWorld(this.marker.position.clone());
    const direction = camera.position.clone().sub(controls.target).normalize();
    controls.target.copy(target); camera.position.copy(target).addScaledVector(direction, .35); this.dirty();
  }
}
