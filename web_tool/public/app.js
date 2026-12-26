import {ModelView} from './model-view.mjs';

const $ = id => document.getElementById(id);
const client = crypto.randomUUID?.() || Math.random().toString(36).slice(2);
let socket, state = {}, epoch = '', view = null, selected = 'left';
let wasMoving = false;
let rangeRequest = 0;
let displayedLimits = null;
let displayedLimitsKey = '';

function show(text) { $('message').textContent = text; }
function setInputs(p) {
  if (!p) return;
  ['x', 'y', 'z'].forEach((key, i) => $(`p${key}`).value = Number(p[i] || 0).toFixed(4));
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
  const token = ++rangeRequest;
  $('limit-state').textContent = '停止姿态 · 计算中';
  try {
    const response = await fetch('/api/jog/reach', {
      method: 'POST', headers: {'content-type': 'application/json'},
      body: JSON.stringify({arm: selected})
    });
    const value = await response.json();
    if (token !== rangeRequest || moving(state)) return;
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
function draw(s) {
  const previous = state;
  state = s;
  const isMoving = moving(s);
  const p = s.actual_xyz || [0, 0, 0], r = s.actual_rpy || [0, 0, 0];
  ['x', 'y', 'z'].forEach((key, i) => $(key).textContent = (p[i] * 1000).toFixed(2));
  $('rpy-view').textContent = r.map(v => Number(v).toFixed(1)).join(' / ');
  $('lease-state').textContent = s.lease === 'you' ? '已持有控制权' : s.lease === 'other' ? '他人控制中' : '未持有控制权';
  $('authority').textContent = s.control_authority?.phase || '—';
  $('motion-state').textContent = isMoving ? '运动中' : '空闲';
  $('result').textContent = s.message || '—';
  $('model-state').textContent = s.model_hash ? '完整模型已加载' : '等待模型';
  if (s.model_hash && view) view.update({...s, tcp_mm: s.tcp_mm || [0, 0, 0]});
  const mine = s.lease === 'you';
  $('arm-control').disabled = !mine;
  $('send').disabled = !mine || isMoving;
  $('stop').disabled = !mine;
  $('acquire').textContent = mine ? '释放控制权' : '获取控制权';

  // Keep the last envelope visible while moving. A fresh read-only estimate is
  // requested only after the motion has returned to idle.
  if (!isMoving && s.tcp_limits?.arm === selected && !rangeRequest) {
    const key = JSON.stringify(s.tcp_limits);
    if (key !== displayedLimitsKey) setLimits(s.tcp_limits);
  }
  if (wasMoving && !isMoving) setTimeout(refreshLimits, 280);
  if (!previous.model_hash && s.model_hash && !isMoving) setTimeout(refreshLimits, 450);
  wasMoving = isMoving;
}
function send(type, body = {}) {
  return new Promise((resolve, reject) => {
    const id = Math.random().toString(36).slice(2);
    const timer = setTimeout(() => reject(Error('网关响应超时')), 5000);
    socket.send(JSON.stringify({type, id, epoch, ...body}));
    const receive = event => {
      const message = JSON.parse(event.data);
      if (message.type === 'result' && message.id === id) {
        clearTimeout(timer); socket.removeEventListener('message', receive);
        message.ok ? resolve(message) : reject(Error(message.message || message.error));
      }
    };
    socket.addEventListener('message', receive);
  });
}
async function absolute() {
  const xyz = ['x', 'y', 'z'].map(key => Number($(`p${key}`).value));
  const rpy = ['rr', 'rp', 'ry'].map(key => Number($(key).value));
  await send('move_pose', {arm: selected, frame: state.frame || 'base_link', xyz, rpy,
    v: Number($('speed').value), angular_velocity: Number($('angular').value)});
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
    if (message.type === 'status') draw(message.cartesian);
    if (message.type === 'motion_result') {
      draw({...state, ...message.result}); show(message.result.message || '运动结束');
    }
  };
  socket.onclose = () => {
    $('connection').textContent = '网关已断开'; $('connection').style.color = 'var(--coral)';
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
  selected = event.target.value;
  displayedLimits = null; displayedLimitsKey = '';
  view?.setReach(null);
  $('limit-state').textContent = '停止姿态 · 等待刷新';
  $('limit-rows').innerHTML = '<span class="muted">切换机械臂后将在停止状态重新计算</span>';
  command(async () => { await send('select_arm', {arm: selected}); if (!moving(state)) await refreshLimits(); });
};
document.querySelectorAll('.jog').forEach(button => button.onclick = () => command(async () => {
  const map = {x: 'px', y: 'py', z: 'pz'}, sign = Number(button.dataset.sign);
  const input = $(map[button.dataset.axis]); input.value = (Number(input.value) + sign * .005).toFixed(4); await absolute();
}));
$('fit').onclick = () => view?.fit();
$('focus').onclick = () => view?.focusTCP();
$('clear').onclick = () => view?.clear();

(async () => {
  try {
    const info = await (await fetch('/api/jog/model')).json();
    if (info.ready === false) throw Error(info.message || '模型未就绪');
    view = new ModelView($('model-view'), text => $('model-status').textContent = text);
    await view.load(info);
  } catch (error) {
    $('model-status').textContent = '等待模型或模型加载失败：' + error.message;
  }
  connect();
})();
