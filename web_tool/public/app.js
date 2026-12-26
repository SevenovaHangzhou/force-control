import {ModelView} from './model-view.mjs';
const $=id=>document.getElementById(id);
const client=crypto.randomUUID?.()||Math.random().toString(36).slice(2);
let socket, state={}, epoch='', view=null, modelLoaded=false, selected='left';
function show(text){$('message').textContent=text}
function setInputs(p){if(!p)return;['x','y','z'].forEach((k,i)=>$(`p${k}`).value=Number(p[i]||0).toFixed(4));}
function draw(s){state=s; const p=s.actual_xyz||[0,0,0], r=s.actual_rpy||[0,0,0]; ['x','y','z'].forEach((k,i)=>$(k).textContent=(p[i]*1000).toFixed(2)); $('rpy-view').textContent=r.map(v=>Number(v).toFixed(1)).join(' / '); $('lease-state').textContent=s.lease==='you'?'已持有控制权':s.lease==='other'?'他人控制中':'未持有控制权'; $('authority').textContent=s.control_authority?.phase||'—'; $('motion-state').textContent=s.busy?'运动中':'空闲'; $('result').textContent=s.message||'—'; $('model-state').textContent=s.model_hash?'完整模型已加载':'等待模型'; if(s.model_hash&&view){view.update({...s,tcp_mm:s.tcp_mm||[0,0,0],model_identity:s.model_identity,model_hash:s.model_hash});} const mine=s.lease==='you'; $('arm-control').disabled=!mine; $('send').disabled=!mine||s.busy; $('stop').disabled=!mine; $('acquire').textContent=mine?'释放控制权':'获取控制权';}
function send(type,body={}){return new Promise((resolve,reject)=>{const id=Math.random().toString(36).slice(2);const timer=setTimeout(()=>reject(Error('网关响应超时')),5000);socket.send(JSON.stringify({type,id,epoch,...body}));const f=e=>{const m=JSON.parse(e.data);if(m.type==='result'&&m.id===id){clearTimeout(timer);socket.removeEventListener('message',f);m.ok?resolve(m):reject(Error(m.message||m.error));}};socket.addEventListener('message',f);});}
async function absolute(){const xyz=['x','y','z'].map(k=>Number($(k==='x'?'px':k==='y'?'py':'pz').value));const rpy=['rr','rp','ry'].map(k=>Number($(k).value));await send('move_pose',{arm:selected,frame:state.frame||'base_link',xyz,rpy,v:Number($('speed').value),angular_velocity:Number($('angular').value)});}
async function command(fn){try{await fn();show('请求已提交')}catch(e){show(e.message)}}
function connect(){socket=new WebSocket((location.protocol==='https:'?'wss:':'ws:')+'//'+location.host+'/ws/jog?client='+encodeURIComponent(client));socket.onopen=()=>{$('connection').textContent='网关已连接';$('connection').style.color='var(--lime)'};socket.onmessage=async e=>{const m=JSON.parse(e.data);if(m.type==='status')draw(m.cartesian);if(m.type==='motion_result'){draw({...state,...m.result});show(m.result.message||'运动结束')}};socket.onclose=()=>{ $('connection').textContent='网关已断开';$('connection').style.color='var(--coral)';setTimeout(connect,1000)}}
$('acquire').onclick=()=>command(async()=>{if(state.lease==='you'){await send('release');epoch='';return}const r=await send('acquire');epoch=r.epoch;});
$('arm-control').onclick=()=>command(async()=>{const r=await send('arm');epoch=r.epoch||epoch});
$('send').onclick=()=>command(absolute);
$('stop').onclick=()=>command(()=>send('stop'));
$('arm').onchange=e=>{selected=e.target.value;command(()=>send('select_arm',{arm:selected}))};
document.querySelectorAll('.jog').forEach(b=>b.onclick=()=>command(async()=>{const map={x:'px',y:'py',z:'pz'}, sign=Number(b.dataset.sign);const input=$(map[b.dataset.axis]);input.value=(Number(input.value)+sign*.005).toFixed(4);await absolute()}));
$('fit').onclick=()=>view?.fit();$('focus').onclick=()=>view?.focusTCP();$('clear').onclick=()=>view?.clear();
(async()=>{try{const info=await (await fetch('/api/jog/model')).json();view=new ModelView($('model-view'),text=>$('model-status').textContent=text);await view.load(info);modelLoaded=true}catch(e){$('model-status').textContent='等待模型或模型加载失败：'+e.message}connect()})();
