/* 关节导纳测试台 · 模型计算
   只做算术，不碰页面，也不发任何命令；浏览器里挂在 window.DYN，node 里可以直接 require 做单测。

   1. 正运动学：按 model.js 里的运动链（取自工控机实际加载的 URDF）算每个连杆的位姿。
   2. 关节重力力矩：静止时每个关节为了托住它后面所有连杆需要输出的力矩（N·m）。
        tau_hold_i = − a_i · Σ_j (c_j − p_i) × (m_j · g)        j 取关节 i 之后的所有连杆
      a_i 关节轴、p_i 关节轴上一点、c_j 连杆质心，都在根坐标系里；g = model.gravity。
      等于重力势能对关节角的偏导，单测里用数值求导核对。符号按 URDF 关节正方向；
      驱动器电流的正方向是否一致，要靠使能后的实测数据确认。
   3. LA77 净力：和 force-control 仓库 la77-dual-net-wrench 节点（backend.cpp）同一套算式和常数。
        down   = 重力方向单位向量，从根坐标系沿运动链转到传感器坐标系
        force  = mass_kg × 9.80665 × down
        torque = center_of_mass_sensor_m × force
        net    = measured − gravity − bias
      零偏采集、会话失效、独立姿态验证的判据也照搬节点里的常数（见 LIMITS）。 */
(function (root) {
  "use strict";
  const STANDARD_GRAVITY = 9.80665;
  // 与 backend.cpp 一致的常数
  const LIMITS = {
    captureS: 5, captureMinSamples: 150, captureTimeoutS: 15, sampleGapS: 0.1,
    poseRangeRad: 0.002, forceStdN: 0.25, torqueStdNm: 0.02,
    freshS: 0.2, counterJump: 100000,
    validationS: 5, validationMinSamples: 150, validationMaxSamples: 20000,
    validationForceRmsN: 2.0, validationForceP99N: 4.0, validationMinAngleDeg: 10.0
  };

  /* ---------- 3×3 矩阵（行主序的 9 元数组）与向量 ---------- */
  function rpy(r, p, y) { // URDF 的固定轴 roll-pitch-yaw：R = Rz(y)·Ry(p)·Rx(r)
    const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr];
  }
  function axisAngle(a, q) { // 罗德里格斯公式
    const c = Math.cos(q), s = Math.sin(q), t = 1 - c, x = a[0], y = a[1], z = a[2];
    return [t * x * x + c, t * x * y - s * z, t * x * z + s * y,
            t * x * y + s * z, t * y * y + c, t * y * z - s * x,
            t * x * z - s * y, t * y * z + s * x, t * z * z + c];
  }
  function mul(A, B) {
    const o = new Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) o[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    return o;
  }
  const mv = (A, v) => [A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2], A[6] * v[0] + A[7] * v[1] + A[8] * v[2]];
  const tmv = (A, v) => [A[0] * v[0] + A[3] * v[1] + A[6] * v[2], A[1] * v[0] + A[4] * v[1] + A[7] * v[2], A[2] * v[0] + A[5] * v[1] + A[8] * v[2]]; // Aᵀ·v
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const norm = a => Math.sqrt(dot(a, a));
  const I3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];

  /* ---------- 运动链 ---------- */
  function create(model) {
    const byChild = {}, kids = {};
    for (const j of model.joints) {
      const n = norm(j.axis) || 1;
      byChild[j.child] = { name: j.name, type: j.type, parent: j.parent, child: j.child, xyz: j.xyz, R0: rpy(j.rpy[0], j.rpy[1], j.rpy[2]), axis: [j.axis[0] / n, j.axis[1] / n, j.axis[2] / n] };
      (kids[j.parent] = kids[j.parent] || []).push(j.child);
    }
    const order = []; // 从根往外的连杆顺序
    (function walk(l) { for (const c of kids[l] || []) { order.push(c); walk(c); } })(model.root);
    const jointByName = {}; for (const c of order) jointByName[byChild[c].name] = byChild[c];
    const inert = Object.assign({}, model.inertials || {});
    const g = model.gravity || [0, 0, -STANDARD_GRAVITY], gn = norm(g), gdir = [g[0] / gn, g[1] / gn, g[2] / gn];
    const subtree = {}; // 关节名 → 它后面所有带质量的连杆
    function below(l, out) { if (inert[l]) out.push(l); for (const c of kids[l] || []) below(c, out); return out; }

    /* q：{关节名: 位置}，缺的按 0。返回每个连杆在根坐标系里的姿态 R 和原点 p，以及每个关节的轴线。 */
    function pose(q) {
      const R = {}, p = {}, ax = {}, org = {};
      R[model.root] = I3; p[model.root] = [0, 0, 0];
      for (const c of order) {
        const j = byChild[c], Rp = R[j.parent], pp = p[j.parent], v = q && typeof q[j.name] === "number" && isFinite(q[j.name]) ? q[j.name] : 0;
        const o = mv(Rp, j.xyz); let pc = [pp[0] + o[0], pp[1] + o[1], pp[2] + o[2]], Rc = mul(Rp, j.R0);
        const a = mv(Rc, j.axis); ax[j.name] = a; org[j.name] = pc;
        if (j.type === "revolute" || j.type === "continuous") Rc = mul(Rc, axisAngle(j.axis, v));
        else if (j.type === "prismatic") pc = [pc[0] + a[0] * v, pc[1] + a[1] * v, pc[2] + a[2] * v];
        R[c] = Rc; p[c] = pc;
      }
      return { R, p, axis: ax, origin: org };
    }
    /* 重力方向（单位向量）在某个连杆坐标系里的表示。对应节点里的 SensorChain::down。 */
    function down(P, link) { return P.R[link] ? tmv(P.R[link], gdir) : null; }
    /* 一组关节的重力保持力矩（N·m；移动关节是 N）。payload 可选：{连杆名: {m, c}}，临时替换该连杆的质量参数。 */
    function gravityTorques(P, jointNames, payload) {
      return jointNames.map(n => {
        const j = jointByName[n]; if (!j) return NaN;
        const links = subtree[n] || (subtree[n] = below(j.child, []));
        const a = P.axis[n], o = P.origin[n]; let acc = [0, 0, 0], f = [0, 0, 0];
        for (const l of links) {
          const it = (payload && payload[l]) || inert[l]; if (!it || !it.m) continue;
          const c = mv(P.R[l], it.c), w = [c[0] + P.p[l][0] - o[0], c[1] + P.p[l][1] - o[1], c[2] + P.p[l][2] - o[2]];
          const F = [it.m * g[0], it.m * g[1], it.m * g[2]], t = cross(w, F);
          acc = [acc[0] + t[0], acc[1] + t[1], acc[2] + t[2]]; f = [f[0] + F[0], f[1] + F[1], f[2] + F[2]];
        }
        return j.type === "prismatic" ? -dot(a, f) : (j.type === "fixed" ? NaN : -dot(a, acc));
      });
    }
    /* 重力势能 U = −Σ m_j · g · c_j（J）。只用于单测里对保持力矩求导核对。 */
    function potential(P) {
      let U = 0;
      for (const l in inert) { if (!P.R[l]) continue; const c = mv(P.R[l], inert[l].c); U -= inert[l].m * (g[0] * (c[0] + P.p[l][0]) + g[1] * (c[1] + P.p[l][1]) + g[2] * (c[2] + P.p[l][2])); }
      return U;
    }
    return { pose, down, gravityTorques, potential, inertials: inert, gravity: g, hasLink: l => l === model.root || !!byChild[l], hasInertials: Object.keys(inert).length > 0 };
  }

  /* ---------- LA77 净力（与节点一致） ---------- */
  function gravityWrench(profile, d) { // profile: {mass_kg, center_of_mass_sensor_m}; d: down
    const w = profile.mass_kg * STANDARD_GRAVITY, f = [w * d[0], w * d[1], w * d[2]], c = profile.center_of_mass_sensor_m;
    return [f[0], f[1], f[2], c[1] * f[2] - c[2] * f[1], c[2] * f[0] - c[0] * f[2], c[0] * f[1] - c[1] * f[0]];
  }
  const netWrench = (measured, gravity, bias) => measured.map((m, i) => m - gravity[i] - bias[i]);
  /* 校验一份 calibration.json（仓库 profiles/<side>/calibration.json 的格式）。通过返回 null，否则返回原因。 */
  function checkProfile(p) {
    if (!p || typeof p !== "object") return "不是 JSON 对象";
    if (!(typeof p.mass_kg === "number" && p.mass_kg > 0 && p.mass_kg <= 100)) return "mass_kg 应在 0–100 kg 之间";
    const c = p.center_of_mass_sensor_m;
    if (!Array.isArray(c) || c.length !== 3 || !c.every(x => typeof x === "number" && isFinite(x) && Math.abs(x) <= 1)) return "center_of_mass_sensor_m 应是 3 个不超过 1 m 的数（单位是米，不是毫米）";
    if (typeof p.sensor_frame !== "string" || !/^(left|right)_/.test(p.sensor_frame)) return "sensor_frame 应以 left_ 或 right_ 开头";
    return null;
  }

  /* 一条数据流上的会话状态：零偏、采集、验证。样本：{t 秒, counter 或 null, measured[6], gravity[6], q[关节位置]}。
     规则照搬节点：
     - 相邻样本间隔 > 0.2 s，或计数一次跳变 ≥ 100000（含倒退）：视为新会话，零偏作废。
     - 采集：≥ 5 s 且 ≥ 150 个样本，15 s 内完成；期间间隔 ≤ 0.1 s、任一关节变化 ≤ 0.002 rad、
       任一力轴标准差 ≤ 0.25 N、任一力矩轴标准差 ≤ 0.02 N·m。零偏 = mean(measured − gravity)。
     - 验证：换一个重力方向相差 ≥ 10° 的姿态静止 5 s；净力模长 RMS ≤ 2.0 N 且 P99 < 4.0 N 为通过。 */
  function Session() {
    this.bias = null; this.biasGravity = null; this.biasT = 0; this.drop = ""; this.last = null;
    this.cap = null; this.capResult = ""; this.val = null; this.valResult = null; this.validated = false;
  }
  Session.prototype.reset = function (why) {
    if (this.bias) this.drop = why; this.bias = null; this.biasGravity = null; this.validated = false; this.valResult = null;
    if (this.cap) { this.cap = null; this.capResult = "中断：" + why; } if (this.val) { this.val = null; this.valResult = { ok: false, text: "中断：" + why }; }
  };
  Session.prototype.requestCapture = function () { if (this.val) return "正在验证"; this.cap = { n: 0, req: null }; this.capResult = ""; return ""; };
  /* 返回 ""（已开始）或不能开始的原因 */
  Session.prototype.requestValidation = function () {
    if (!this.bias || !this.last) return "还没有零偏"; if (this.cap) return "正在取零偏";
    const a = this.angleDeg(this.last.gravity); if (a < LIMITS.validationMinAngleDeg) return "姿态和取零偏时太接近（重力方向只差 " + a.toFixed(1) + "°，至少要 10°）";
    this.val = { F: [], T: [], angle: a }; this.valResult = null; return "";
  };
  /* 当前重力方向与取零偏时的夹角（度）；算法同节点：2·asin(|ΔF| / 2W) */
  Session.prototype.angleDeg = function (gravity) {
    if (!this.biasGravity) return NaN; const b = this.biasGravity, d = Math.hypot(gravity[0] - b[0], gravity[1] - b[1], gravity[2] - b[2]), w = Math.hypot(b[0], b[1], b[2]);
    return w > 0 ? 2 * Math.asin(Math.min(1, d / (2 * w))) * 180 / Math.PI : NaN;
  };
  Session.prototype.feed = function (s) {
    const prev = this.last;
    if (prev) {
      if (s.t - prev.t > LIMITS.freshS) this.reset("数据间隔超过 0.2 秒");
      else if (s.counter != null && prev.counter != null) { const d = s.counter - prev.counter; if (d < 0 || d >= LIMITS.counterJump) this.reset("传感器计数复位"); }
    }
    this.last = s;
    if (this.cap) this._capture(s, prev);
    if (this.val) this._validate(s);
    return this.bias ? netWrench(s.measured, s.gravity, this.bias) : null;
  };
  Session.prototype._capture = function (s, prev) {
    const c = this.cap, fail = why => { this.cap = null; this.capResult = why; };
    if (c.req == null) c.req = s.t;
    if (c.n && prev && s.t - prev.t > LIMITS.sampleGapS) return fail("没通过：数据有间隔");
    if (s.t - c.req > LIMITS.captureTimeoutS) return fail("没通过：超时");
    if (c.n === 0) { c.t0 = s.t; c.origin = s.measured.slice(); c.g0 = s.gravity.slice(0, 3); c.lo = s.q.slice(); c.hi = s.q.slice(); c.sum = new Array(6).fill(0); c.sq = new Array(6).fill(0); c.res = new Array(6).fill(0); }
    for (let j = 0; j < s.q.length; j++) { c.lo[j] = Math.min(c.lo[j], s.q[j]); c.hi[j] = Math.max(c.hi[j], s.q[j]); if (c.hi[j] - c.lo[j] > LIMITS.poseRangeRad) return fail("没通过：手臂动了"); }
    for (let a = 0; a < 6; a++) { const d = s.measured[a] - c.origin[a]; c.sum[a] += d; c.sq[a] += d * d; c.res[a] += s.measured[a] - s.gravity[a]; }
    c.n++;
    if (s.t - c.t0 < LIMITS.captureS) return;
    if (c.n < LIMITS.captureMinSamples) return fail("没通过：样本不够（" + c.n + " 个，至少 150）");
    const sd = c.sum.map((x, a) => Math.sqrt(Math.max(0, c.sq[a] / c.n - (x / c.n) * (x / c.n)))), fs = Math.max(sd[0], sd[1], sd[2]), ts = Math.max(sd[3], sd[4], sd[5]);
    if (fs > LIMITS.forceStdN || ts > LIMITS.torqueStdNm) return fail("没通过：信号不稳（力 σ " + fs.toFixed(3) + " N，力矩 σ " + ts.toFixed(4) + " N·m）");
    this.bias = c.res.map(x => x / c.n); this.biasGravity = c.g0; this.biasT = s.t; this.drop = ""; this.validated = false; this.valResult = null;
    this.cap = null; this.capResult = "已取零偏：" + c.n + " 个样本，力 σ " + fs.toFixed(3) + " N，力矩 σ " + ts.toFixed(4) + " N·m";
  };
  Session.prototype._validate = function (s) {
    const v = this.val, stop = why => { this.val = null; this.valResult = { ok: false, text: "中断：" + why }; };
    if (v.F.length) {
      if (s.t - v.tl > LIMITS.sampleGapS) return stop("数据有间隔");
      for (let j = 0; j < s.q.length; j++) if (Math.abs(s.q[j] - v.q0[j]) > LIMITS.poseRangeRad) return stop("手臂动了");
      if (v.F.length >= LIMITS.validationMaxSamples) return stop("样本过多");
    } else { v.t0 = s.t; v.q0 = s.q.slice(); }
    const n = netWrench(s.measured, s.gravity, this.bias);
    v.F.push(Math.hypot(n[0], n[1], n[2])); v.T.push(Math.hypot(n[3], n[4], n[5])); v.tl = s.t;
    if (s.t - v.t0 < LIMITS.validationS) return;
    const rms = a => Math.sqrt(a.reduce((x, y) => x + y * y, 0) / a.length);
    const pct = (a, f) => { const b = a.slice().sort((x, y) => x - y), r = f * (b.length - 1), lo = Math.floor(r), hi = Math.min(lo + 1, b.length - 1); return b[lo] + (r - lo) * (b[hi] - b[lo]); };
    const r = { samples: v.F.length, forceRms: rms(v.F), forceP99: pct(v.F, 0.99), torqueRms: rms(v.T), torqueP99: pct(v.T, 0.99), angle: v.angle };
    r.ok = r.samples >= LIMITS.validationMinSamples && r.forceRms <= LIMITS.validationForceRmsN && r.forceP99 < LIMITS.validationForceP99N;
    r.text = (r.ok ? "通过" : "未通过") + "：净力 RMS " + r.forceRms.toFixed(2) + " N，P99 " + r.forceP99.toFixed(2) + " N，力矩 RMS " + r.torqueRms.toFixed(3) + " N·m，重力方向相差 " + r.angle.toFixed(1) + "°";
    this.val = null; this.valResult = r; this.validated = r.ok;
  };

  const api = { STANDARD_GRAVITY, LIMITS, create, gravityWrench, netWrench, checkProfile, Session, _m: { rpy, axisAngle, mul, mv, tmv, cross, dot } };
  if (typeof module !== "undefined" && module.exports) module.exports = api; else root.DYN = api;
})(typeof window !== "undefined" ? window : this);
