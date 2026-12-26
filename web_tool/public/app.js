import {ModelView} from './model-view.mjs';

const $ = id => document.getElementById(id);
const client = crypto.randomUUID?.() || Math.random().toString(36).slice(2);
let socket, state = {}, epoch = '', view = null, selected = 'left';
let wasMoving = false;
let rangeRequest = 0, rangeGeneration = 0;
let switching = false, submitting = false, renewAt = 0;
let initializePose = true;
let displayedLimits = null;
let displayedLimitsKey = '';
let statusExpiry;

function show(text) { $('message').textContent = text; }
const poseIds = ['px', 'py', 'pz', 'rr', 'rp', 'ry'];
function changeArm(side) {
  selected = side;
  $('arm').value = side;
  initializePose = true;
  poseIds.forEach(id => $(id).value = '');
  rangeRequest = 0;
  ++rangeGeneration;
  displayedLimits = null;
  displayedLimitsKey = '';
  view?.setReach(null);
  $('limit-state').textContent = '停止姿态 · 等待刷新';
  $('limit-rows').innerHTML = '<span class="muted">等待所选臂限幅</span>';
}
function controls() {
  const mine = state.lease === 'you' && Boolean(epoch) && state.epoch === epoch;
  const locked = !mine || moving(state) || switching || submitting;
  $('arm').disabled = locked;
  $('arm-control').disabled = locked;
  $('send').disabled = locked || state.selected_arm !== selected;
  $('stop').disabled = !mine;
  document.querySelectorAll('.jog').forEach(button => {
    button.disabled = $('send').disabled || !state.feedback_fresh;
  });
}
function moving(s) {
  return Boolean(s?.busy || ['moving', 'stopping'].includes(s?.control_authority?.phase));
}
function renderLimits(value) {
  const rows = $('limit-rows');
  if (!value?.rays?.length) {
    rows.innerHTML = '<span class="muted">暂无可用限幅结果</span>';
    return;
  }
  rows.innerHTML = value.rays.map(ray => {
    const axis = ray.axis.toUpperCase();
    const reason = ray.detail || ray.reason || '局部连续估计';
    const cap = ray.capped ? '上限' : '边界';
    return `<div class="limit-row"><b>${axis}</b><strong>${Number(ray.length_mm).toFixed(1)} mm</strong><span>${cap} · ${reason}</span></div>`;
  }).join('');
}
function setLimits(value) {
  if (!value || !Array.isArray(value.rays)) return;
  displayedLimits = value;
  displayedLimitsKey = JSON.stringify(value);
  renderLimits(value);
  $('limit-state').textContent = '停止姿态 · 已更新';
  $('limit-note').textContent = `固定姿态局部估计 · ${value.fixed_orientation ? '保持当前方向' : '包含姿态变化'} · 运动中保持此结果`;
  view?.setReach(value);
}
async function refreshLimits() {
  if (moving(state) || rangeRequest) return;
  const token = rangeRequest = ++rangeGeneration;
  $('limit-state').textContent = '停止姿态 · 计算中';
  try {
    const response = await fetch('/api/jog/reach', {
      method: 'POST', headers: {'content-type': 'application/json'},
      body: JSON.stringify({arm: selected})
    });
    const value = await response.json();
    if (token !== rangeRequest || moving(state) || (value.arm && value.arm !== selected)) return;
    if (!response.ok || !Array.isArray(value.rays)) throw Error(value.message || 'TCP XYZ 限幅计算失败');
    setLimits(value);
  } catch (error) {
    if (token === rangeRequest) {
      $('limit-state').textContent = '停止姿态 · 未获取';
      $('limit-note').textContent = error.message;
    }
  } finally {
    if (token === rangeRequest) rangeRequest = 0;
  }
}
function planSummary(plan) {
  if (!plan) return '';
  const lines = [`最近规划 · ${plan.limiter}限制 · ${Number(plan.duration_s).toFixed(2)} s` +
    (plan.retime_count ? `（重定时 ${plan.retime_count} 次）` : '')];
  if ([plan.linear_bound_mps2, plan.angular_bound_deg_s2].every(Number.isFinite)) {
    lines[0] += ` · 全程估计上界 ${(plan.linear_bound_mps2 * 1000).toFixed(1)} mm/s²、` +
      `${plan.angular_bound_deg_s2.toFixed(2)} °/s²`;
  }
  const r = plan.rolling;
  if (r && [r.first_send_ms, r.max_compute_ms, r.min_lead_ms, r.required_ms].every(Number.isFinite)) {
    lines.push(`Rolling · 首窗耗时 ${r.first_send_ms.toFixed(0)} ms · 最长准备 ${r.max_compute_ms.toFixed(1)} ms` +
      ` · 最小提前量 ${r.min_lead_ms.toFixed(1)} ms（要求 ${r.required_ms} ms）`);
  }
  return lines.join('\n').replace(/(\d) (ms|mm\/s²|°\/s²|s)/g, '$1\u00a0$2');
}

function drawAcceleration(data) {
  const arm = data?.arms?.[selected];
  const plan = data?.plans?.[selected];
  const side = selected === 'left' ? '左臂' : '右臂';
  const unavailable = data?.reason || arm?.reason;
  const axes = arm?.axes;
  const valid = !unavailable && Array.isArray(axes) && axes.length === 6 &&
    axes.every(a => Number.isFinite(a?.symmetric) && Array.isArray(a.joints)) &&
    [data.linear_limit_mps2, data.angular_limit_deg_s2, arm.linear_reference_mps2,
     arm.angular_reference_deg_s2].every(Number.isFinite);
  $('acc-values').hidden = !valid;
  $('acc-plan').hidden = !plan;
  $('acc-plan').textContent = planSummary(plan);
  if (!valid) {
    $('acc-reference').textContent = side + ' · 暂无估算';
    $('acc-note').textContent = unavailable || '等待完整的加速度反馈';
    return;
  }
  const latency = Number.isFinite(data.snapshot_ms) ? ' · 计算 ' + data.snapshot_ms.toFixed(2) + ' ms' : '';
  $('acc-reference').textContent = side + (arm.tracking ? ' · 轨迹参考' : ' · 零加速度参考') + latency;
  function metric(id, remaining, unit, candidates, scale) {
    const tight = candidates.reduce((a, b) => a.symmetric <= b.symmetric ? a : b);
    $(id).textContent = `${remaining.toFixed(1)} ${unit}`;
    const joints = tight.joints.map(n => String(n).replace(/^(left|right)_joint(\d+)$/, 'J$2'));
    $(id + '-axis').textContent = `关节包络最小余量 · ${tight.axis}${tight.sign}  ${(tight.symmetric * scale).toFixed(1)} ${unit} · ${joints.join(' / ')}`;
  }
  metric('acc-linear', (data.linear_limit_mps2 - arm.linear_reference_mps2) * 1000,
    'mm/s²', axes.slice(0, 3), 1000);
  metric('acc-angular', data.angular_limit_deg_s2 - arm.angular_reference_deg_s2,
    '°/s²', axes.slice(3), 180 / Math.PI);
  $('acc-note').textContent = `规划余量按上限 ${(1000 * data.linear_limit_mps2).toFixed(1)} mm/s² 和 ${data.angular_limit_deg_s2.toFixed(1)} °/s² 扣除参考值。关节包络按基座单轴独立估算，仅供观测。`;
}

function draw(s) {
  const previous = state;
  state = s;
  const isMoving = moving(s);
  const armChanged = s.selected_arm && s.selected_arm !== selected;
  if (armChanged) changeArm(s.selected_arm);
  drawAcceleration(s.acceleration);
  const fresh = s.feedback_fresh && s.actual_xyz?.length === 3 && s.actual_rpy?.length === 3;
  ['x', 'y', 'z'].forEach((key, i) => $(key).textContent = fresh ? (s.actual_xyz[i] * 1000).toFixed(2) : '—');
  $('rpy-view').textContent = fresh ? s.actual_rpy.map(v => Number(v).toFixed(1)).join(' / ') : '—';
  if (initializePose && fresh) {
    const pose = [...s.actual_xyz, ...s.actual_rpy];
    poseIds.forEach((id, i) => $(id).value = Number(pose[i].toFixed(6)));
    initializePose = false;
  }
  $('lease-state').textContent = s.lease === 'you' ? '已持有控制权' : s.lease === 'other' ? '他人控制中' : '未持有控制权';
  $('authority').textContent = s.control_authority?.phase || '—';
  $('motion-state').textContent = isMoving ? '运动中' : '空闲';
  $('result').textContent = s.message || '—';
  $('model-state').textContent = view?.loaded && view.modelHash === s.model_hash
    ? '完整模型已加载' : (s.model_hash ? '模型加载中' : '等待模型');
  if (s.model_hash && view) view.update({...s, tcp_mm: s.tcp_mm || [0, 0, 0]});
  controls();
  $('acquire').textContent = s.lease === 'you' ? '释放控制权' : '获取控制权';
  if (epoch && s.epoch === epoch && s.lease === 'you' &&
      (!document.hidden || isMoving) && performance.now() >= renewAt) {
    renewAt = performance.now() + 1000;
    send('heartbeat').catch(error => show(error.message));
  }

  // Keep the last envelope visible while moving. A fresh read-only estimate is
  // requested only after the motion has returned to idle.
  if (!isMoving && s.tcp_limits?.arm === selected && !rangeRequest) {
    const key = JSON.stringify(s.tcp_limits);
    if (key !== displayedLimitsKey) setLimits(s.tcp_limits);
  }
  if (wasMoving && !isMoving) setTimeout(refreshLimits, 280);
  if ((!previous.model_hash || armChanged) && s.model_hash && !isMoving) setTimeout(refreshLimits, 450);
  wasMoving = isMoving;
}
function send(type, body = {}) {
  return new Promise((resolve, reject) => {
    const id = Math.random().toString(36).slice(2);
    const channel = socket;
    if (channel?.readyState !== WebSocket.OPEN) return reject(Error('网关尚未连接'));
    function finish(error, message) {
      clearTimeout(timer);
      channel.removeEventListener('message', receive);
      channel.removeEventListener('close', disconnected);
      if (error) reject(error);
      else resolve(message);
    }
    function disconnected() { finish(Error('网关已断开')); }
    function receive(event) {
      const message = JSON.parse(event.data);
      if (message.type === 'result' && message.id === id) {
        finish(message.ok ? null : Error(message.message || message.error), message);
      }
    }
    const timer = setTimeout(() => finish(Error('网关响应超时')), 5000);
    channel.addEventListener('message', receive);
    channel.addEventListener('close', disconnected);
    channel.send(JSON.stringify({type, id, epoch, ...body}));
  });
}
async function submit(target) {
  if ($('send').disabled) throw Error('请确认所选臂和控制权，并等待当前目标结束');
  submitting = true;
  controls();
  try {
    await send('move_pose', {arm: selected, frame: state.frame, ...target,
      v: Number($('speed').value), angular_velocity: Number($('angular').value)});
  } finally {
    submitting = false;
    controls();
  }
}
async function absolute() {
  const pose = poseIds.map(id => $(id).valueAsNumber);
  if (!pose.every(Number.isFinite)) throw Error('请完整填写目标位置与姿态');
  await submit({xyz: pose.slice(0, 3), rpy: pose.slice(3)});
}
async function command(fn) { try { await fn(); show('请求已提交'); } catch (error) { show(error.message); } }
function connect() {
  socket = new WebSocket((location.protocol === 'https:' ? 'wss:' : 'ws:') +
    `//${location.host}/ws/jog?client=${encodeURIComponent(client)}`);
  socket.onopen = () => {
    $('connection').textContent = '网关已连接'; $('connection').style.color = 'var(--lime)';
  };
  socket.onmessage = async event => {
    const message = JSON.parse(event.data);
    if (message.type === 'status') {
      clearTimeout(statusExpiry);
      statusExpiry = setTimeout(() => {
        state.lease = 'none';
        controls();
        state.acceleration = {reason: '网关状态更新超时'};
        drawAcceleration(state.acceleration);
      }, 1000);
      draw(message.cartesian);
    }
    if (message.type === 'motion_result' && (!message.arm || message.arm === selected)) {
      draw({...state, ...message.result}); show(message.result.message || '运动结束');
    }
  };
  socket.onclose = () => {
    $('connection').textContent = '网关已断开'; $('connection').style.color = 'var(--coral)';
    clearTimeout(statusExpiry);
    epoch = '';
    controls();
    state.acceleration = {reason: '网关已断开'};
    drawAcceleration(state.acceleration);
    setTimeout(connect, 1000);
  };
}
$('acquire').onclick = () => command(async () => {
  if (state.lease === 'you') { await send('release'); epoch = ''; return; }
  const result = await send('acquire'); epoch = result.epoch;
});
$('arm-control').onclick = () => command(async () => { const result = await send('arm'); epoch = result.epoch || epoch; });
$('send').onclick = () => command(absolute);
$('stop').onclick = () => command(() => send('stop'));
$('arm').onchange = event => {
  const requested = event.target.value;
  switching = true;
  controls();
  command(async () => {
    try {
      await send('select_arm', {arm: requested});
      // Only the gateway's acknowledged status can switch coordinates and targets.
    } finally {
      switching = false;
      $('arm').value = selected;
      controls();
    }
  });
};
poseIds.forEach(id => $(id).oninput = () => { initializePose = false; });
document.querySelectorAll('.jog').forEach(button => button.onclick = () => command(() =>
  submit({relative_axis: button.dataset.axis, sign: Number(button.dataset.sign)})));
controls();
$('fit').onclick = () => view?.fit();
$('focus').onclick = () => view?.focusTCP();
$('clear').onclick = () => view?.clear();

// Gateway state and the stop button must not wait for model transfers.
connect();
(async () => {
  try {
    let info;
    for (let attempt = 0; attempt < 30; attempt++) {
      const response = await fetch('/api/jog/model', {cache: 'no-store'});
      if (!response.ok) throw Error('模型接口 HTTP ' + response.status);
      info = await response.json();
      if (info.ready !== false) break;
      $('model-status').textContent = info.message || '等待机器人模型';
      await new Promise(resolve => setTimeout(resolve, 500));
    }
    if (!info?.model_hash) throw Error(info?.message || '模型未就绪');
    view = new ModelView($('model-view'), text => $('model-status').textContent = text);
    await view.load(info);
    if (displayedLimits) view.setReach(displayedLimits);
  } catch (error) {
    $('model-status').textContent = '模型加载失败 · ' + error.message;
  }
})();
