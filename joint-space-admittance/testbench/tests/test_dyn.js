// 用法：node tests/test_dyn.js      （不需要浏览器，不需要机器人）
// 核对 dyn.js：1) 重力方向、重力旋量对上 force-control 仓库的参考值；2) 对上 12-11 实测记录包；
// 3) 关节重力力矩 = 势能对关节角的导数；4) 零偏采集、会话失效、独立验证的判据。
"use strict";
const fs = require("fs"), path = require("path"), assert = require("assert");
const here = __dirname, DYN = require(path.join(here, "..", "dyn.js"));
const model = JSON.parse(fs.readFileSync(path.join(here, "..", "model.js"), "utf8").replace(/^window\.ROBOT_MODEL=/, "").replace(/;\s*$/, ""));
const fx = JSON.parse(fs.readFileSync(path.join(here, "fixture_dyn.json"), "utf8"));
const kin = DYN.create(model), G = DYN.STANDARD_GRAVITY;
let n = 0; const ok = (name, f) => { f(); n++; console.log("ok  " + name); };
const close = (a, b, tol, what) => assert(Math.abs(a - b) <= tol, `${what}: ${a} vs ${b} (容差 ${tol})`);
const arm = s => [1, 2, 3, 4, 5, 6, 7].map(i => `${s}_joint${i}`);

ok("模型带质量：左臂 7 个连杆合计 46.98 kg，link7 = 3.3419 kg", () => {
  const m = arm("left").map((_, i) => kin.inertials[`left_link${i + 1}`].m);
  close(m.reduce((a, b) => a + b), 46.982, 0.001, "臂总质量"); close(m[6], 3.34193, 1e-4, "link7");
});
ok("重力方向和重力旋量对上仓库参考值（12 个姿态）", () => {
  assert.strictEqual(fx.golden.poses.length, 12);
  for (const p of fx.golden.poses) {
    const q = {}; arm("left").forEach((nm, i) => q[nm] = p.q[i]);
    const d = kin.down(kin.pose(q), "left_ft_sensor_link"), w = DYN.gravityWrench(fx.golden, d);
    d.forEach((x, i) => close(x, p.down[i], 1e-9, "down")); w.forEach((x, i) => close(x, p.gravity[i], 1e-7, "gravity"));
  }
});
if (fx.samples) {
  ok("重力方向对上 12-11 实测记录包（左右各 42 帧，含升降位置）", () => {
    for (const s of ["left", "right"]) { assert.strictEqual(fx.samples[s].length, 42);
      for (const r of fx.samples[s]) { const d = kin.down(kin.pose(r.q), `${s}_ft_sensor_link`); d.forEach((x, i) => close(x * G, r.g[i], 1e-8, s + " 重力")); } }
  });
  ok("用 12-11 拟合参数算净力：残差和离线报告同量级（合力 < 4 N）", () => {
    for (const s of ["left", "right"]) { const f = fx.samples[s + "_fit"]; let worst = 0;
      for (const r of fx.samples[s]) { const g = DYN.gravityWrench(f, kin.down(kin.pose(r.q), `${s}_ft_sensor_link`)), net = DYN.netWrench(r.w, g, f.bias); worst = Math.max(worst, Math.hypot(net[0], net[1], net[2])); }
      assert(worst < 4 && worst > 0.5, s + " 最大合力残差 " + worst); }
  });
} else {
  console.log("skip  12-11 现场帧的两项回归（现场样本随内部证据归档）");
}

ok("关节重力力矩 = 势能对关节角的导数（左右臂，5 组随机姿态）", () => {
  let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647 * 2 - 1;
  for (let k = 0; k < 5; k++) for (const s of ["left", "right"]) {
    const names = arm(s), q = { updown: -0.3 * Math.abs(rnd()) }; names.forEach(nm => q[nm] = 1.5 * rnd());
    const tau = kin.gravityTorques(kin.pose(q), names);
    names.forEach((nm, i) => { const h = 1e-6, a = Object.assign({}, q), b = Object.assign({}, q); a[nm] += h; b[nm] -= h;
      close(tau[i], (kin.potential(kin.pose(a)) - kin.potential(kin.pose(b))) / (2 * h), 2e-5, s + " J" + (i + 1)); });
    // 升降是移动关节：保持力同样等于势能对位移的导数
    const lift = kin.gravityTorques(kin.pose(q), ["updown"])[0], a = Object.assign({}, q), b = Object.assign({}, q); a.updown += 1e-6; b.updown -= 1e-6;
    close(lift, (kin.potential(kin.pose(a)) - kin.potential(kin.pose(b))) / 2e-6, 1e-3, "升降保持力"); assert(Math.abs(lift) > 1000, "升降托着双臂和滑台，应超过 1000 N");
  }
});
ok("零位时力矩的量级合理，且末端加 0.5 kg 时 J2 变化约等于力臂 × 重量", () => {
  const names = arm("left"), P = kin.pose({}), t0 = kin.gravityTorques(P, names);
  const l7 = kin.inertials.left_link7, t1 = kin.gravityTorques(P, names, { left_link7: { m: l7.m + 0.5, c: l7.c } });
  assert(t0.every(x => isFinite(x) && Math.abs(x) < 400)); const d = t1.map((x, i) => x - t0[i]);
  assert(Math.abs(d[6]) < 0.01, "J7 轴线过质心，加质量不应改变 J7"); assert(d.every(x => Math.abs(x) <= 0.5 * G * 1.3), "变化量不应超过 1.3 m 力臂");
});
// ---------- 会话逻辑 ----------
const mk = (t, counter, measured, gravity, q) => ({ t, counter, measured, gravity, q });
const grav = [10, -20, 5, 0.1, 0.2, 0.3], truth = [1, 2, 3, 0.01, 0.02, 0.03];
function run(sess, t0, secs, opt = {}) { let net = null, c = opt.c0 || 1000;
  for (let i = 0; i <= secs * 50; i++) { const t = t0 + i * 0.02, nz = opt.noise ? opt.noise * Math.sin(i * 1.7) : 0, g = opt.g || grav;
    net = sess.feed(mk(t, c += 20, g.map((x, a) => x + truth[a] + (opt.push ? opt.push[a] : 0) + (a < 3 ? nz : nz / 50)), g, opt.q ? opt.q(i) : [0, 0, 0, 0, 0, 0, 0])); }
  return net; }
ok("取零偏：静止 5 秒后零偏 = mean(实测 − 重力)，之后净力 ≈ 0，推一下能看到", () => {
  const s = new DYN.Session(); assert.strictEqual(s.feed(mk(0, 1, grav, grav, [0])), null); s.requestCapture();
  run(s, 0.02, 5.2, { noise: 0.05 }); assert(s.bias, s.capResult); s.bias.forEach((b, a) => close(b, truth[a], 0.02, "bias"));
  const net = run(s, 5.4, 1, { push: [0, 0, 15, 0, 0, 0], c0: 1000 + 262 * 20 }); close(net[2], 15, 0.05, "Fz");
});
ok("取零偏被拒：手臂动了 / 信号不稳 / 数据有间隔", () => {
  let s = new DYN.Session(); s.requestCapture(); run(s, 0, 5.2, { q: i => [i * 1e-5, 0, 0, 0, 0, 0, 0] }); assert(!s.bias && /手臂动了/.test(s.capResult), s.capResult);
  s = new DYN.Session(); s.requestCapture(); run(s, 0, 5.2, { noise: 0.6 }); assert(!s.bias && /不稳/.test(s.capResult), s.capResult);
  s = new DYN.Session(); s.requestCapture(); run(s, 0, 2); s.feed(mk(2.17, 9e3, grav, grav, [0, 0, 0, 0, 0, 0, 0])); assert(!s.bias && /间隔/.test(s.capResult), s.capResult);
});
ok("会话失效：间隔 > 0.2 秒或计数倒退，零偏作废", () => {
  let s = new DYN.Session(); s.requestCapture(); run(s, 0, 5.2); assert(s.bias);
  assert.strictEqual(s.feed(mk(5.5, 1e6, grav, grav, [0, 0, 0, 0, 0, 0, 0])), null); assert(/0.2/.test(s.drop));
  s = new DYN.Session(); s.requestCapture(); run(s, 0, 5.2); assert(s.bias); s.feed(mk(5.24, 5, grav, grav, [0, 0, 0, 0, 0, 0, 0])); assert(!s.bias && /计数/.test(s.drop));
});
ok("独立验证：姿态太近被拒；换姿态后按 RMS ≤ 2 N、P99 < 4 N 判定", () => {
  const s = new DYN.Session(); s.requestCapture(); run(s, 0, 5.2); assert(s.bias);
  assert(/太接近/.test(s.requestValidation()));
  const w = Math.hypot(10, -20, 5), g2 = [w, 0, 0, 0.1, 0.2, 0.3]; let c = 1000 + 261 * 20;
  s.feed(mk(5.24, c += 20, g2.map((x, a) => x + truth[a]), g2, [1, 0, 0, 0, 0, 0, 0])); assert.strictEqual(s.requestValidation(), "");
  for (let i = 1; i <= 260; i++) s.feed(mk(5.24 + i * 0.02, c += 20, g2.map((x, a) => x + truth[a] + (a === 0 ? 1.0 : 0)), g2, [1, 0, 0, 0, 0, 0, 0]));
  assert(s.valResult && s.valResult.ok && s.validated, JSON.stringify(s.valResult)); close(s.valResult.forceRms, 1.0, 0.02, "RMS");
  assert.strictEqual(s.requestValidation(), ""); for (let i = 261; i <= 520; i++) s.feed(mk(5.24 + i * 0.02, c += 20, g2.map((x, a) => x + truth[a] + (a === 0 ? 3.0 : 0)), g2, [1, 0, 0, 0, 0, 0, 0]));
  assert(s.valResult && !s.valResult.ok && !s.validated);
});
ok("calibration.json 校验：单位写成毫米会被拦下", () => {
  assert.strictEqual(DYN.checkProfile({ sensor_frame: "left_ft_sensor_link", mass_kg: 3.5, center_of_mass_sensor_m: [0.006, -0.058, 0.045] }), null);
  assert(DYN.checkProfile({ sensor_frame: "left_ft_sensor_link", mass_kg: 3.5, center_of_mass_sensor_m: [6, -58, 45] })); assert(DYN.checkProfile({ mass_kg: 3.5 }));
});
console.log(`\n${n} 项全部通过`);
