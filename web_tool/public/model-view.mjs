import * as THREE from './vendor/three.module.min.js';
import {OrbitControls} from './vendor/OrbitControls.js';
import URDFLoader from './vendor/URDFLoader.js';
import {parseRobot} from './mesh_loading.mjs';
import {loadDisplayMeshes} from './display-mesh.mjs';
import {TcpOverlay} from './tcp-overlay.mjs';

const TRAIL_LIMIT = 4000;
const SIDE_COLORS = {left: 0x70ffc4, right: 0x73b9ff};

export class ModelView {
  constructor(container, status) {
    this.status = status;
    this.renderer = new THREE.WebGLRenderer({antialias: true, alpha: true});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.setClearColor(0x111b1e, 1);
    container.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.reachOverlay = new TcpOverlay(this.scene, () => { this.needsDraw = true; });
    this.reachOverlay.setEnabled(true);
    this.reachOverlay.trail.visible = false; this.reachOverlay.marker.visible = false; this.reachOverlay.axes.visible = false;
    this.camera = new THREE.PerspectiveCamera(38, 1, .001, 30);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(2, -2, 1.6);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.needsDraw = true;
    this.controls.addEventListener('change', () => { this.needsDraw = true; });
    this.scene.add(new THREE.HemisphereLight(0xf4fff8, 0x3b474b, 2.4));
    const sun = new THREE.DirectionalLight(0xffffff, 2);
    sun.position.set(3, -4, 5); this.scene.add(sun);
    const grid = new THREE.GridHelper(4, 40, 0x45665c, 0x253a3d);
    grid.rotation.x = Math.PI / 2; this.scene.add(grid);
    this.scene.add(new THREE.AxesHelper(.2));
    this.robot = null; this.frame = null; this.lastState = null;
    this.tipNames = {};
    this.trails = new Map(); this.currentIdentity = null; this.activeLinks = new Set();
    this.sidePoints = new Map(); this.sideTraces = new Map();
    for (const side of ['left', 'right']) {
      const geometry = new THREE.BufferGeometry();
      const buffer = new Float32Array(TRAIL_LIMIT * 3);
      geometry.setAttribute('position', new THREE.BufferAttribute(buffer, 3));
      geometry.setDrawRange(0, 0);
      const color = SIDE_COLORS[side];
      const glow = new THREE.Line(geometry, new THREE.LineBasicMaterial({
        color, depthTest: false, transparent: true, opacity: .26
      }));
      const bright = new THREE.Line(geometry, new THREE.LineBasicMaterial({
        color, depthTest: false, transparent: true, opacity: 1
      }));
      glow.frustumCulled = false; glow.renderOrder = 9;
      bright.frustumCulled = false; bright.renderOrder = 10;
      const group = new THREE.Group();
      group.name = `tcp-trail-${side}`;
      group.add(glow, bright);
      group.userData.buffer = buffer;
      group.userData.geometry = geometry;
      this.sideTraces.set(side, group);
      this.sidePoints.set(side, []);
    }
    this.marker = new THREE.Mesh(new THREE.SphereGeometry(.0008, 16, 12),
      new THREE.MeshBasicMaterial({color: 0x78ffc2, depthTest: false}));
    this.marker.renderOrder = 11;
    this.axes = new THREE.AxesHelper(.07);
    this.failedMeshes = new Set();
    new ResizeObserver(() => {
      const w = container.clientWidth, h = container.clientHeight;
      if (w && h) { this.renderer.setSize(w, h, false); this.camera.aspect = w/h; this.camera.updateProjectionMatrix(); this.needsDraw = true; }
    }).observe(container);
    let lastDraw = -Infinity;
    this.renderer.setAnimationLoop(time => {
      this.controls.update();
      // Status/keyboard processing shares this thread. An unchanged full robot
      // must not keep submitting expensive frames and starve the input watchdog.
      if (document.hidden || !this.needsDraw || time - lastDraw < 50) return;
      this.needsDraw = false; lastDraw = time;
      this.renderer.render(this.scene, this.camera);
    });
  }

  attachVisuals() {
    this.frame.add(this.marker, this.axes);
    for (const group of this.sideTraces.values()) this.frame.add(group);
  }

  async load(info) {
    this.loaded = false;
    this.modelHash = info.model_hash;
    this.tipNames = info.tips || {left: info.tip, right: info.tip};
    this.tipName = info.tip;
    this.tcpOffset = new THREE.Vector3(...(info.tcp_xyz_m || [0, 0, 0]));
    const manager = new THREE.LoadingManager();
    manager.onError = url => { this.failedMeshes.add(url); this.status('模型 mesh 加载失败，请检查资源'); };
    manager.onProgress = (_url, loaded, total) => {
      if (!this.loaded && !this.failedMeshes.size) this.status(`机器人网格加载中 · ${loaded}/${total}；首次加载取决于模型大小与网络速度`);
    };
    const loader = new URDFLoader(manager);
    this.status('正在加载整机显示模型…');
    const meshes = await loadDisplayMeshes(this.modelHash);
    if (meshes) {
      const original = loader.defaultMeshLoader.bind(loader);
      loader.defaultMeshLoader = (path, manager, material, done) => {
        const geometry = meshes.get(path);
        if (!geometry) return original(path, manager, material, done);
        done(new THREE.Mesh(geometry, material));
      };
    }
    this.robot = await parseRobot(loader, info.urdf, 2, (loaded, total) => {
      this.status(`整机网格 ${loaded} / ${total}`);
    });
    this.frame = this.robot.links[info.frame];
    if (!this.frame) throw new Error('模型中缺少点动参考系，无法对齐轨迹');
    this.scene.add(this.robot);
    this.attachVisuals();
    this.robot.traverse(child => {
      if (child.isMesh && child !== this.marker) {
        child.material = new THREE.MeshStandardMaterial({color: 0xb9c8c8, metalness: .2, roughness: .55,
          flatShading: !child.geometry.hasAttribute('normal')});
      }
    });
    if (this.lastState) this.update(this.lastState);
    this.fit();
    if (this.failedMeshes.size) throw new Error('部分模型 mesh 未能加载');
    this.renderer.domElement.dataset.meshCount = String(this.robot.userData.loading.mesh_count);
    this.renderer.domElement.dataset.meshSource = meshes ? 'display' : 'original';
    this.loaded = true;
    this.status('完整机器人已加载 · 左右 TCP 亮光轨迹 · 限幅在停止后刷新');
  }

  fit(selectedOnly = false) {
    if (!this.robot) return;
    this.robot.updateMatrixWorld(true);
    // Frame visuals only: the trail and coordinate helpers must not affect camera fit.
    const box = new THREE.Box3();
    this.robot.traverse(child => {
      if (child.isMesh && child !== this.marker && (!selectedOnly || this.activeLinks.has(child))) box.expandByObject(child);
    });
    if (box.isEmpty()) return;
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    const fov = Math.min(THREE.MathUtils.degToRad(this.camera.fov),
      2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(this.camera.fov)/2) * this.camera.aspect));
    const distance = sphere.radius / Math.sin(fov / 2) * 1.08;
    this.controls.target.copy(sphere.center);
    this.camera.position.copy(sphere.center).addScaledVector(new THREE.Vector3(.9, -1.2, .65).normalize(), distance);
    this.camera.near = .001; this.camera.far = Math.max(30, distance * 10); this.camera.updateProjectionMatrix();
    this.needsDraw = true;
  }

  focusTCP() {
    if (!this.frame || !this.lastState?.tcp_mm) return;
    const target = this.frame.localToWorld(new THREE.Vector3(...this.lastState.tcp_mm.map(v => v / 1000)));
    const direction = this.camera.position.clone().sub(this.controls.target).normalize();
    this.controls.target.copy(target); this.camera.position.copy(target).addScaledVector(direction, .35);
  }

  clear() {
    for (const side of ['left', 'right']) {
      const points = this.sidePoints.get(side) || [];
      points.length = 0;
      const group = this.sideTraces.get(side);
      group?.userData.geometry.setDrawRange(0, 0);
    }
    if (this.lastState) this.update(this.lastState);
  }

  setReach(preview) { this.reachOverlay.setReach(preview); }
  invalidate() { this.reachOverlay.setReach(null); }

  updateTrail(side, position) {
    const group = this.sideTraces.get(side);
    if (!group || !position) return;
    const points = this.sidePoints.get(side) || [];
    if (!points.length || position.distanceToSquared(points.at(-1)) > 1e-14) {
      points.push(position.clone());
      if (points.length > TRAIL_LIMIT) points.shift();
    }
    this.sidePoints.set(side, points);
    const buffer = group.userData.buffer;
    points.forEach((point, i) => point.toArray(buffer, i * 3));
    const geometry = group.userData.geometry;
    geometry.attributes.position.needsUpdate = true;
    geometry.setDrawRange(0, points.length);
    return points.length;
  }

  update(state) {
    // A static preview has no joint samples. Avoid a new render and a false
    // trail to the origin on every gateway heartbeat.
    if (!state.feedback_fresh && !state.model_q_rad?.length && !state.q_rad?.length) return;
    this.needsDraw = true;
    this.lastState = state;
    if (!this.robot || !this.frame || !state.tcp_mm) return;
    if (this.modelHash && state.model_hash !== this.modelHash) { this.status('显示模型与状态身份不一致'); return; }
    const changed = this.currentIdentity !== state.model_identity || this.tipName !== state.tip;
    if (changed) {
      const frame = this.robot.links[state.frame], selectedTip = this.robot.links[state.tip];
      if (!frame || !selectedTip) { this.status('所选臂的参考系或 TCP 缺失'); return; }
      this.frame = frame;
      this.tipNames = state.tip_names || this.tipNames;
      this.tipName = state.tip;
      this.tcpOffset = new THREE.Vector3(...(state.tcp_xyz_m || [0, 0, 0]));
      this.attachVisuals();
      this.currentIdentity = state.model_identity;
      for (const side of ['left', 'right']) {
        const points = this.trails.get(`${this.currentIdentity}:${side}`) || [];
        this.trails.set(`${this.currentIdentity}:${side}`, points);
        this.sidePoints.set(side, points);
        this.sideTraces.get(side)?.userData.geometry.setDrawRange(0, points.length);
      }
    }
    this.activeLinks.clear();
    const firstJoint = (state.joint_names || []).find(name => name.startsWith(`${state.selected_arm}_`));
    if (firstJoint) this.robot.joints[firstJoint]?.traverse(child => { if (child.isMesh) this.activeLinks.add(child); });
    this.robot.traverse(child => {
      if (child.isMesh && child !== this.marker) child.material.color.setHex(this.activeLinks.has(child) ? 0x99d9c1 : 0xb9c8c8);
    });
    const jointNames = state.model_joint_names || state.joint_names || [];
    const q = state.model_q_rad || state.q_rad || [];
    jointNames.forEach((name, i) => {
      if (Number.isFinite(q[i])) this.robot.joints[name]?.setJointValue(q[i]);
    });
    this.robot.updateMatrixWorld(true);
    this.reachOverlay.update(this.robot, state);
    const selectedPosition = state.feedback_fresh
      ? new THREE.Vector3(...state.tcp_mm.map(v => v / 1000))
      : this.frame.worldToLocal(this.robot.links[state.tip].localToWorld(this.tcpOffset.clone()));
    const selected = state.selected_arm || 'left';
    const positions = {[selected]: selectedPosition};
    for (const side of ['left', 'right']) {
      if (positions[side]) continue;
      const tipName = (state.tip_names || this.tipNames || {})[side];
      const tip = tipName && this.robot.links[tipName];
      if (tip) positions[side] = this.frame.worldToLocal(tip.localToWorld(this.tcpOffset.clone()));
    }
    let trailPoints = 0;
    for (const side of ['left', 'right']) trailPoints = Math.max(trailPoints, this.updateTrail(side, positions[side]) || 0);
    this.marker.position.copy(selectedPosition); this.axes.position.copy(selectedPosition);
    this.renderer.domElement.dataset.activeArm = selected;
    this.renderer.domElement.dataset.activeTip = state.tip;
    this.renderer.domElement.dataset.trailPoints = String(trailPoints);
    // Independently compare the selected model TCP with backend FK in the same frame.
    const tip = this.robot.links[this.tipName];
    if (tip) {
      const expected = this.frame.worldToLocal(tip.localToWorld(this.tcpOffset.clone()));
      const error = expected.distanceTo(selectedPosition) * 1000;
      this.renderer.domElement.dataset.tcpAlignmentMm = error.toFixed(6);
      if (error > .01) this.status(`TCP 与模型对齐误差 ${error.toFixed(3)} mm`);
    }
  }
}
