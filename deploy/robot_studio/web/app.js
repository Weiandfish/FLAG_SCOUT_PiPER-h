'use strict';

const $ = id => document.getElementById(id);
const all = selector => [...document.querySelectorAll(selector)];
const set = (id, value) => {
  if ($(id).textContent !== String(value)) $(id).textContent = value;
};
const clamp = (v, min, max) => Math.min(max, Math.max(min, v));
const fmt = (v, decimals = 1) => Number.isFinite(v) ? v.toFixed(decimals) : '—';
const six = fn => Array.from({length: 6}, (_, i) => fn(i));
const vector = (v, n = 6) => Array.isArray(v) && v.length === n && v.every(Number.isFinite);
const slotName = key => key.toUpperCase().replace('_', '-');
const icons = {
  home: 'M3 11 12 3l9 8M5 10v10h5v-6h4v6h5V10',
  estop: 'M8 2h8l6 6v8l-6 6H8l-6-6V8ZM9 9h6v6H9Z',
  stack: 'M3 3h7v7H3zM14 3h7v7h-7zM3 14h7v7H3zM14 14h7v7h-7z',
  layers: 'm2 7 10-5 10 5-10 5zM2 12l10 5 10-5M2 17l10 5 10-5',
  bolt: 'M14 2 4 14h7l-1 8 10-13h-7z',
  eye: 'M2 12Q12-4 22 12 12 28 2 12ZM15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
  box: 'M3 7l9-5 9 5v10l-9 5-9-5zM3 7l9 5 9-5M12 12v10M7 5l10 5',
  orbit: 'M21 9A9 9 0 1 0 20 17M21 4v5h-5M15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
  arm: 'M2 21h13M5 21v-4h7v4M6 17l4-9m1 9 3-8M15 5a3 3 0 1 1-6 0 3 3 0 1 1 6 0M15 4l6 6-3 3-5-5m6 5v4h3',
  car: 'M3 9l4-4h10l4 4v8H3zM3 10h18M6 14h2m8 0h2M4 17v3h4v-3m8 0v3h4v-3',
  battery: 'M2 6h17v12H2zM22 10v4M6 10v4m4-4v4m4-4v4',
  tune: 'M3 6h5m4 0h9M3 18h9m4 0h5M12 6a2 2 0 1 0-4 0 2 2 0 1 0 4 0M16 18a2 2 0 1 0-4 0 2 2 0 1 0 4 0',
  sync: 'M21 10A9 9 0 0 0 4 8M3 4v5h5m-5 5a9 9 0 0 0 17 2m1 4v-5h-5',
  chip: 'M5 5h14v14H5zM9 9h6v6H9zM9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3',
  send: 'M2 10 22 2l-8 20-3-9zM11 13 22 2',
  game: 'M8 5h8q4 0 5 7l1 5q0 5-6-1H8q-6 6-6 1l1-5q1-7 5-7M6 11h4m-2-2v4m7-1h.1M18 10h.1',
  terminal: 'm4 5 7 7-7 7m9 0h7',
  standby: 'M12 2v9M6 5a9 9 0 1 0 12 0',
  axes: 'M12 3v10L3 18m9-5 9 5M9 6l3-3 3 3M3 14v4h4m10 0h4v-4',
  line: 'M5 19 19 5M11 5h8v8M4 14v6h6',
  wave: 'M2 12h5l3-9 4 18 3-9h5',
  grip: 'M5 4v8l7 5 7-5V4m-14 0h3m11 0h-3m-4 13v4',
  drag: 'M6 12V7a2 2 0 0 1 4 0v4-7a2 2 0 0 1 4 0v7-5a2 2 0 0 1 4 0v6-3q3-2 3 2v4q0 7-7 7h-2q-4 0-10-10 1-3 4 0z'
};
function icon(name) {
  return `<svg aria-hidden="true" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round"><path d="${icons[name]}"/></svg>`;
}
all('[data-icon]').forEach(el => el.insertAdjacentHTML('afterbegin', icon(el.dataset.icon)));

let state = null, online = false, lastOK = 0, pendingStop = false;
const units = [
  {name: 'UNIT-0', armId: 'arm_0', baseId: 'base_0', slot: '实机槽', targets: {}},
  {name: 'UNIT-1', armId: 'arm_1', baseId: 'base_1', slot: '预留槽', targets: {}}
];
let unit = units[0], tab = 'pose';
let linear = false, dirty = false, editingSeek = false, paused = null;
const frame = () => paused || state;
const arm = () => frame()?.arms[unit.armId];
const base = () => frame()?.bases[unit.baseId];
const driving = () => tab === 'drive';
const fresh = () => online && performance.now() - lastOK < 850;
const stopped = () => pendingStop || state?.estop_active;
const playable = () => fresh() && !stopped() && !replayBusy && !state.replay.active && !paused;
const canControl = () => playable() && (state.sim_mode || (state.allow_live_arm && state.armed));
const armReady = () => canControl() && !Number(arm()?.error_code) && (arm()?.simulated || arm()?.connected);
const baseReady = () => canControl() && !base()?.estop_active && !Number(base()?.fault_code) &&
  (base()?.simulated || (base()?.connected && base()?.can_ready));
const armPath = (action, key = unit.armId) => `/api/arm/${key}/${action}`;
const basePath = (action, key = unit.baseId) => `/api/base/${key}/${action}`;

let toastTimer;
function notify(message) {
  clearTimeout(toastTimer);
  set('toast', message);
  $('toast').hidden = false;
  toastTimer = setTimeout(() => $('toast').hidden = true, 3600);
}
function modal(title, detail, confirm = false) {
  releaseDrive();
  const dialog = $('modal');
  set('title', title);
  set('details', detail);
  $('accept').hidden = !confirm;
  dialog.returnValue = '';
  dialog.showModal();
  return new Promise(resolve => dialog.addEventListener('close', () => resolve(dialog.returnValue === 'yes'), {once: true}));
}

async function request(url, body, timeout = 4000) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeout);
  try {
    const response = await fetch(url, {
      method: body === undefined ? 'GET' : 'POST', cache: 'no-store',
      headers: body === undefined ? {} : {'Content-Type': 'application/json'},
      body: JSON.stringify(body), signal: controller.signal, keepalive: body !== undefined
    });
    const data = await response.json();
    if (!response.ok || !data.ok) throw Error(data.error || '请求被拒绝');
    return data;
  } finally { clearTimeout(timer); }
}
async function post(url, body = {}) {
  try { return await request(url, body); }
  catch (err) { notify('指令未确认 · ' + err.message); return null; }
}
async function armCommand(action, body) {
  if (!armReady()) return notify('请先核对机械臂状态和控制权限');
  return post(armPath(action), body);
}
async function baseCommand(action, body) {
  if (!baseReady()) return notify('请先核对底盘状态和控制权限');
  return post(basePath(action), body);
}

$('estop').onclick = async () => {
  pendingStop = true;
  paused = null;
  if ($('modal').open) $('modal').close('cancel');
  const stop = post('/api/system/estop');
  releaseDrive(false);
  renderSafety();
  if (!await stop) notify('急停未确认！请立即使用现场硬件急停');
};
$('modalStop').onclick = () => $('estop').click();
$('clear').onclick = async () => {
  if (await modal('解除软件急停', '请确认现场无人处于运动范围内，故障已排除，设备已静止。解除后请重新核对状态。', true)
      && fresh() && state.estop_active) await post('/api/system/clear_estop');
};
$('unlock').onclick = async () => {
  const armed = !state.armed;
  if (armed && !await modal('解锁 LIVE ARMED', '请核对设备序列号、现场急停和保护状态。解锁会切换服务端授权，不能解除硬件故障。', true)) return;
  if (!armed || (playable() && state.allow_live_arm)) post('/api/system/arm_live', {armed});
};
for (const [id, flag] of [['startHome','on_start'], ['endHome','on_task_end']]) {
  $(id).onclick = async () => {
    if (!canControl()) return;
    const next = $(id).getAttribute('aria-checked') !== 'true';
    const results = await Promise.all(Object.entries(state.arms).map(([key, a]) =>
      post(armPath('auto_home', key), {on_start: a.auto_home_on_start, on_task_end: a.auto_home_on_task_end, [flag]: next})));
    if (!results.every(Boolean)) notify('未能同步全部机械臂，请核对开关状态');
  };
}
function renderSafety() {
  $('alert').hidden = !stopped();
  $('clear').hidden = !fresh() || !state.estop_active;
  set('alarmText', pendingStop ? '急停未确认 · 请使用硬件急停，连接恢复后重按急停' : '软件急停已锁定 · 解除后请逐臂重新使能');
  const status = !online ? '离线' : stopped() ? 'E-STOP' : state.armed ? 'LIVE ARMED' : state.sim_mode ? 'SIM 仿真' : 'LIVE 只读';
  $('status').lastChild.textContent = status;
  $('status').style.setProperty('--tone', !online || stopped() ? '#ff7373' : state.sim_mode && !state.armed ? '#7bcbb0' : '#edb777');
  $('unlock').disabled = !fresh() || (!state.armed && (!playable() || !state.allow_live_arm));
  $('unlock').setAttribute('aria-checked', !!state?.armed);
  $('unlock').title = state?.allow_live_arm ? '切换授权' : '服务端未开放 LIVE 解锁';
  for (const [id, key] of [['startHome','auto_home_on_start'], ['endHome','auto_home_on_task_end']]) {
    const values = Object.values(state?.arms || {}).map(a => a[key]);
    $(id).setAttribute('aria-checked', new Set(values).size > 1 ? 'mixed' : !!values[0]);
    $(id).disabled = !canControl();
  }
  // Opening the teaching card is always available, including in read-only mode.
  all('[data-permit="arm"], [data-mode]:not([data-mode="drag_gravity"])').forEach(el =>
    el.disabled = !armReady() || !!arm()?.stopped);
  const live = unit.armId === 'arm_0' && state?.armed && state.allow_live_arm && !arm()?.simulated && playable();
  const native = $('nativeIK').checked;
  const path = tab === 'joints' ? 'MOVE_J' : linear ? 'MOVE_L' : 'MOVE_P';
  set('positionAction', tab === 'pose' && !native ? '预览离线 IK' : live ? '真机执行 ' + path : '发送目标');
  set('sendGrip', live ? '真机执行夹爪' : '应用夹爪');
  const target = unit.targets[tab];
  const pending = target?.at === null;
  if ((tab === 'pose' && armBusy()) || pending) $('sendPosition').disabled = true;
  if (pending) $('sendGrip').disabled = true;
  $('targetBar').hidden = !target;
  $('object').parentElement.hidden = !!target;
  $('sync').hidden = !!target;
  $('syncTarget').disabled = pending || !fresh() || !arm()?.connected;
  set('targetStatus', pending ? '提交中…' : dirty ? '正在编辑' : '目标已下发');
  renderPresets(live);
  renderDrag();
  all('[data-permit="base"], [data-wheel], [data-drive], #resetPose, #preset').forEach(el => el.disabled = !baseReady());
  all('[data-macro]').forEach(el => el.disabled = !canControl() ||
    Object.values(state.arms).some(a => a.stopped || Number(a.error_code) || !(a.connected || a.simulated)) ||
    (el.dataset.macro === 'orbit_scan' && Object.values(state.bases).some(b =>
      b.estop_active || Number(b.fault_code) || !(b.simulated || (b.connected && b.can_ready)))));
  $('enable').disabled = !armReady();
  $('preview').disabled = !fresh() || !!paused || !!state?.replay.active;
  $('record').disabled = !fresh() || (!state.recording.active && !playable());
  $('play').disabled = replayBusy || !fresh() || stopped() || state.recording.active || !(state.replay.active || paused || $('library').value);
  $('stopPlay').disabled = !paused && !state?.replay.active;
  $('seek').disabled = !fresh() || !(paused || state.replay.active);
  if (!baseReady()) releaseDrive();
}

function selectUnit(next) {
  if (unit === next) return;
  releaseDrive();
  resetDrag();
  unit = next;
  syncDrag();
  openTab(tab, true);
}

for (const u of units) {
  const button = document.createElement('button');
  button.className = 'slot';
  button.id = u.name;
  button.innerHTML = `<span class="unitTitle"><strong>${u.name}</strong><small>${u.slot}</small><i class="dot"></i></span>
    <span class="device">${icon('arm')}PiPER-H <small></small></span>
    <span class="device">${icon('car')}SCOUT MINI <small></small></span>
    <span class="fault" hidden></span>`;
  button.onclick = () => selectUnit(u);
  $('slots').append(button);
}

function renderSlots() {
  let count = 0;
  for (const u of units) {
    const button = $(u.name);
    const devices = [frame()?.arms[u.armId], frame()?.bases[u.baseId]];
    const faults = [];
    const connected = online && devices.every(d => d?.connected || d?.simulated);
    if (connected) count++;
    button.querySelectorAll('.device').forEach((row,i) => {
      const d = devices[i];
      const code = Number(i ? d?.fault_code : d?.error_code);
      const fault = code ? '0x' + code.toString(16).padStart(4,'0') + (i && (code & 4) ? ' 遥控信号丢失' : '') : '';
      if (fault) faults.push((i ? '底盘 ' : '臂 ') + fault);
      const kind = !online ? '离线' : d?.estop_active ? '急停' : d?.stopped ? '停止' :
        d?.macro_running ? '自动中' : d?.simulated ? 'SIM' : !d?.connected ? '未连接' :
        d.drag_active && !paused && !state.replay.active ? '拖动中' : '实机';
      row.querySelector('small').textContent = kind;
      row.title = [i ? u.baseId : u.armId, d?.serial, d?.last_message, fault, ...(d?.fault_bits || [])].filter(Boolean).join(' · ');
    });
    const warning = button.querySelector('span.fault');
    warning.hidden = !faults.length;
    warning.textContent = faults.join(' · ');
    const dot = button.querySelector('.dot');
    dot.classList.toggle('online', connected);
    dot.classList.toggle('fault', !!faults.length || !!stopped());
    button.classList.toggle('on', unit === u);
    button.setAttribute('aria-pressed', unit === u);
  }
  set('deviceCount', count + ' / 2');
  set('object', unit.name);
  set('modeArm', slotName(unit.armId));
  set('unitName', unit.name);
  set('dockUnit', unit.name);
  $('dockUnit').title = unit.armId + ' + ' + unit.baseId + ' · ' + (arm()?.mode || '—') + ' / ' + (base()?.drive_mode || '—');
  $('home').title = '回零 ' + slotName(unit.armId);
}

function openTab(next, reset = false, selectDrag = false) {
  releaseDrive();
  const changed = next !== tab;
  dragSelected = selectDrag;
  tab = next;
  all('article').forEach(el => el.hidden = el.id !== next);
  all('[data-tab]').forEach(el => {
    el.classList.toggle('on', el.dataset.tab === next);
    el.setAttribute('aria-pressed', el.dataset.tab === next);
  });
  $('enable').hidden = driving();
  $('resetPose').hidden = !driving();
  $('speed').hidden = $('sendPosition').hidden = !['joints','pose'].includes(next);
  $('speedHint').hidden = next !== 'pose';
  if (reset || changed) {
    $('controls').scrollTop = 0;
    resetInputs();
  }
  render();
}
all('[data-tab]').forEach(el => el.onclick = () => openTab(el.dataset.tab));

const modes = {
  move_p: ['MOVE_P','axes','pose','位姿'],
  move_l: ['MOVE_L','line','pose','直线'],
  mit: ['MIT','wave','force','力位混合'],
  torque: ['纯力控','bolt','force','Torque'],
  drag_gravity: ['拖动重补','drag','force','重力补偿'],
  gripper_only: ['仅夹爪','grip','grip','Gripper'],
  standby: ['待机','standby','pose','Standby'],
  move_j: ['MOVE_J','arm','joints','关节']
};
for (const [mode, [name, symbol, target, info]] of Object.entries(modes)) {
  const el = document.createElement('button');
  el.innerHTML = icon(symbol) + name;
  el.title = name + ' · ' + info;
  el.dataset.mode = mode;
  el.onclick = async () => {
    releaseDrive();
    if (mode === 'drag_gravity') {
      // LIVE motion is requested only by the dedicated Start button.
      openTab('force', true, true);
      if (matchMedia('(max-width: 999px)').matches) $('dragCard').scrollIntoView({block: 'nearest'});
      if (state?.sim_mode && !state.armed && arm()?.simulated && armReady() && !arm().stopped)
        await armCommand('mode', {mode});
      return;
    }
    const selected = unit;
    if (!state.sim_mode && target === 'force' &&
        !await modal(name, '请先支撑机械臂并确认已完成力矩方向、限幅和负载验证。', true)) return;
    if (unit !== selected || !await armCommand('mode', {mode}) || selected !== unit) return;
    openTab(target, true);
    if (target === 'pose') {
      chooseLinear(mode === 'move_l');
      renderSafety();
    }
  };
  $('modes').append(el);
  if (target === 'force') {
    const choice = el.cloneNode(false);
    choice.textContent = mode === 'mit' ? 'MIT 混合' : name;
    choice.onclick = el.onclick;
    $('forceModes').append(choice);
  }
}
all('[data-macro]').forEach(el => el.onclick = async () => {
  releaseDrive();
  const macro = el.dataset.macro;
  if (macro === 'orbit_scan' && Object.values(state.bases).some(b => !b.simulated && b.wheels !== 'mecanum'))
    return notify('绕点扫视需要两台底盘均为麦轮');
  if (!state.sim_mode && !await modal('双臂双车联动', '将对所有设备执行「' + el.textContent + '」，请确认工作空间已清空。', true)) return;
  if (canControl() && await post('/api/macro/run', {macro})) {
    dirty = false;
    if (macro === 'orbit_scan') openTab('drive');
  }
});

const value = id => $(id).valueAsNumber;
function fill(el) {
  el.style.setProperty('--fill', (el.valueAsNumber - +el.min) / (+el.max - +el.min) * 100 + '%');
}
function adjust(id, v, bounds) {
  const range = $(id + 'Range'), field = $(id);
  if (bounds && (!range.hasAttribute('min') || +range.min !== bounds[0] || +range.max !== bounds[1])) {
    for (const el of [range, field]) [el.min, el.max] = bounds;
    range.nextElementSibling.innerHTML = `<span>${range.min}</span><span>${range.max}</span>`;
  }
  range.value = v;
  field.value = range.value;
  fill(range);
}
function slider(container, id, label, min, max, step, start) {
  const row = document.createElement('div');
  row.className = 'slider';
  row.innerHTML = `<span>${label}</span><div><input id="${id}Range" aria-label="${label} 滑块" type="range" step="${step}"><div class="scale"></div></div>
    <input type="number" aria-label="${label} 数值" id="${id}" required step="${step}">`;
  $(container).append(row);
  adjust(id, start, [min,max]);
  const range = $(id + 'Range');
  range.oninput = () => adjust(id, range.value);
  $(id).oninput = () => {
    if ($(id).validity.valid) {
      range.value = value(id);
      fill(range);
    }
  };
}
function valid(...containers) {
  return containers.every(id => all('#' + id + ' input').every(input => input.reportValidity()));
}
$('controls').addEventListener('input', event => {
  if (!event.target.closest('#dragSettings')) dirty = true;
});
const limits = [[-154,154],[0,195],[-175,0],[-127,127],[-90,90],[-170,170]];
const gains = ['kp','kd','torque_ff_nm','dq_des'];
six(i => {
  slider('axes', 'q' + i, 'J' + (i+1), ...limits[i], .1, 0);
  const axis = ['X','Y','Z','RX','RY','RZ'][i], mm = i < 3;
  const step = mm ? 'stepMM' : 'stepDeg';
  if (i % 3 === 0) {
    const name = mm ? '位置' : '姿态';
    $('coords').insertAdjacentHTML('beforeend', `<h3>${name} <small>${mm ? 'mm' : '°'}</small>
      <label>步进 <select id="${step}" aria-label="${name}步进">
        <option>0.1</option><option selected>1</option><option>5</option><option>10</option>
      </select></label><small>当前值</small></h3>`);
  }
  $('coords').insertAdjacentHTML('beforeend', `<div class="coord">
    <label for="p${i}">${axis}</label>
    <div class="stepper"><button aria-label="减小 ${axis}">−</button>
      <input type="number" step="any" required id="p${i}" aria-label="${axis} ${mm ? 'mm' : '°'}">
      <button aria-label="增大 ${axis}">+</button></div>
    <output id="now${i}">—</output></div>`);
  const field = $('p' + i);
  [field.previousElementSibling, field.nextElementSibling].forEach((button, n) => {
    button.onclick = () => {
      if (!field.reportValidity()) return;
      field.value = fmt(field.valueAsNumber + (n ? 1 : -1) * +$(step).value, 3);
      dirty = true;
    };
  });
  $('solutions').insertAdjacentHTML('beforeend', `<div>J${i+1}<span id="pair${i}"></span></div>`);
  $('gravity').insertAdjacentHTML('beforeend', `<div>J${i+1}<b id="nm${i}"></b><i id="bar${i}"></i></div>`);
  $('mitAxis').add(new Option('J' + (i+1), i));
});
slider('speed','speedPct','速度 %',1,100,1,60);
slider('gains','kp','Kp',0,500,.1,6);
slider('gains','kd','Kd',.04,5,.01,.8);
slider('gains','torque_ff_nm','τ_ff N·m',-4,4,.01,0);
slider('gains','dq_des','dq_des rad/s',-1,1,.01,0);
slider('gripSettings','stroke','行程 mm',0,100,.1,0);
slider('gripSettings','effort','夹持力矩 N·m',.2,5,.1,1);
slider('driveSettings','radius','半径 m',.2,3,.05,.8);
slider('driveSettings','velocity','速度 m/s',.05,1.1,.01,.15);

// Drag teaching has independent gains. Never copy the MIT preview into a live command.
const dragRanges = all('#dragSettings input');
const dragGravRanges = all('#dragGravAxes input');
const dragAxisRanges = all('#dragFrictionAxes input');
let dragSelected = false, dragPending = null, dragEdit = null, dragWrittenAt = 0;
let calibPendingSince = null;
const dragActive = () => arm()?.drag_active === true && !paused && !state.replay.active;
function dragParams() {
  const a = arm(), friction = value('dragFriction') / 100;
  const grav6 = dragGravRanges.map(input => input.valueAsNumber / 100);
  const gains6 = dragAxisRanges.map(input => input.valueAsNumber / 100);
  const params = {kp: value('dragKp'), kd: value('dragKd'), grav_gain: value('dragGain') / 100};
  if (a?.drag_params?.grav_gains != null || grav6.some(v => v !== grav6[0])) {
    params.grav_gains = grav6;
  }
  // Older hubs reject unknown keys. A supported gain must also be writable back to zero.
  if (gains6.some(Boolean) || a?.drag_params?.friction_gains != null) {
    params.friction_gains = gains6;
  } else if (friction || a?.drag_params?.friction_gain != null || a?.calib_status || a?.ff_torques_nm) {
    params.friction_gain = friction;
  }
  return params;
}
function dragBlock(calibration = false) {
  if (!fresh()) return '等待实时反馈';
  if (stopped()) return '急停已锁定';
  if (!playable()) return '回放期间不可操作';
  // With --allow-live-arm alone the hub connects arm_0 on the first explicit
  // command. sim_mode still describes the rest of the studio after unlocking.
  const offlineFit = calibration && state.sim_mode && arm()?.simulated && !state.allow_live_arm;
  if (!offlineFit) {
    if (unit.armId !== 'arm_0') return '请切换至 UNIT-0 实机槽';
    if (!state.allow_live_arm || !state.armed || state.preview_only ||
        ((state.sim_mode || arm()?.simulated) && state.preview_only !== false)) return '先开启 LIVE 解锁';
  }
  if (!armReady()) return '请检查机械臂连接及故障状态';
  if (arm().stopped) return '请先重新使能';
  if (calibPendingSince !== null) return '等待标定状态确认';
  if (arm().calib_status?.running) return '重力标定中';
  if (arm().home_active) return '机械臂正在回零';
  if (arm().enabling) return '正在使能机械臂';
  return '';
}
function showDragValue(input) {
  fill(input);
  const percent = input.id === 'dragGain' || input.id === 'dragFriction'
    || input.id.startsWith('dragF') || input.id.startsWith('dragG');
  const text = percent ? input.value + '%' : fmt(input.valueAsNumber, input.id === 'dragKd' ? 2 : 1);
  input.nextElementSibling.value = text;
  input.setAttribute('aria-valuetext', text);
}
function cancelDragEdit() {
  clearTimeout(dragEdit?.timer);
  dragEdit = null;
}
function resetDrag() {
  cancelDragEdit();
  dragWrittenAt = 0;
  for (const input of dragRanges) {
    input.value = input.defaultValue;
    showDragValue(input);
  }
}
function syncDrag(pollStart = Infinity) {
  if (dragPending) {
    const a = state?.arms[dragPending.key];
    if (stopped() || a?.drag_active === dragPending.starting) dragPending = null;
    else if (performance.now() > dragPending.deadline) {
      notify('拖动状态未确认，请核对机械臂反馈');
      dragPending = null;
    }
  }
  // A poll started before the last write may still contain the previous values.
  const params = arm()?.drag_params;
  if (!dragActive() || !params || dragEdit || pollStart < dragWrittenAt) return;
  const values = {dragKd: params.kd, dragKp: params.kp, dragGain: params.grav_gain * 100,
    dragFriction: params.friction_gain * 100};
  if (Array.isArray(params.grav_gains) && params.grav_gains.length === 6) {
    params.grav_gains.forEach((v, i) => { values['dragG' + (i + 1)] = Math.round(v * 100); });
  }
  if (Array.isArray(params.friction_gains) && params.friction_gains.length === 6) {
    params.friction_gains.forEach((v, i) => { values['dragF' + (i + 1)] = Math.round(v * 100); });
  }
  dragRanges.forEach(input => {
    if (!Number.isFinite(values[input.id])) return;
    input.value = values[input.id];
    showDragValue(input);
  });
}
async function sendDragEdit(edit) {
  if (dragEdit !== edit) return;
  if (!dragActive() || dragBlock() || dragPending) return cancelDragEdit();
  edit.changed = false;
  const ok = await post(armPath('drag_params'), dragParams());
  if (dragEdit !== edit) return;
  dragWrittenAt = performance.now();
  if (ok && edit.changed) edit.timer = setTimeout(sendDragEdit, 100, edit);
  else dragEdit = null;
}
$('dragSettings').oninput = event => {
  const target = event.target;
  showDragValue(target);
  if (target.id === 'dragGain') {
    dragGravRanges.forEach(input => {
      input.value = target.value;
      showDragValue(input);
    });
  } else if (target.dataset.gaxis !== undefined) {
    const avg = Math.round(dragGravRanges.reduce((s, inp) => s + inp.valueAsNumber, 0) / 6);
    const master = $('dragGain');
    master.value = String(avg);
    showDragValue(master);
  } else if (target.id === 'dragFriction') {
    dragAxisRanges.forEach(input => {
      input.value = target.value;
      showDragValue(input);
    });
  } else if (target.dataset.axis !== undefined) {
    const avg = Math.round(dragAxisRanges.reduce((s, inp) => s + inp.valueAsNumber, 0) / 6);
    const master = $('dragFriction');
    master.value = String(avg);
    showDragValue(master);
  }
  if (!dragActive() || dragBlock() || dragPending) return;
  // Coalesce all ranges and keep only one request in flight.
  if (dragEdit) dragEdit.changed = true;
  else {
    dragEdit = {};
    dragEdit.timer = setTimeout(sendDragEdit, 100, dragEdit);
  }
};
$('dragAction').onclick = async () => {
  const starting = !dragActive();
  if (dragPending || !playable() || (starting && dragBlock())) return;
  cancelDragEdit();
  const pending = {key: unit.armId, starting, deadline: Infinity};
  dragPending = pending;
  renderDrag();
  const ok = starting ? await post(armPath('drag_start'), dragParams()) : await post(armPath('drag_stop'));
  if (dragPending !== pending) return;
  // Six-axis enabling can take 2.5 s before drag_active becomes true.
  if (ok) pending.deadline = performance.now() + 4000;
  else dragPending = null;
  renderDrag();
};
function canCalibrate() {
  return !dragPending && !dragActive() && !dragBlock(true);
}
async function calibrate(clear) {
  if (!canCalibrate() || (clear && arm().calib_status?.loaded !== true)) return;
  calibPendingSince = Infinity;
  renderDrag();
  const ok = clear ? await post(armPath('calib/clear')) : await post(armPath('calib/start'), {n_poses: 24});
  // Wait for a state poll begun after the command before accepting another action.
  calibPendingSince = ok ? performance.now() : null;
  renderDrag();
}
$('calibStart').onclick = () => calibrate(false);
$('calibClear').onclick = () => calibrate(true);
function renderCalibration(status) {
  const disabled = !canCalibrate();
  const running = status?.running === true, loaded = status?.loaded === true;
  const badge = $('calibStatus');
  badge.classList.toggle('running', running);
  badge.classList.toggle('loaded', loaded && !running);
  const message = status?.message || '';
  set('calibMessage', message);
  $('calibMessage').hidden = !message || message === '使用内置近似模型';
  let label = '未标定 · 近似模型';
  if (running) {
    const p = Number.isFinite(status.progress) ? status.progress : 0;
    label = '标定中 ' + Math.round(clamp(p, 0, 1) * 100) + '%';
  } else if (loaded) {
    label = `已标定 · ${status.model_type || '—'} · RMSE ${fmt(status.cv_rmse_nm, 2)} N·m`;
  }
  set('calibStatus', label);
  $('calibStart').disabled = disabled;
  $('calibClear').disabled = disabled || !loaded;
}
six(i => $('currents').insertAdjacentHTML('beforeend',
  `<div class="axisReadout">J${i+1}<i id="currentBar${i}"></i><span id="currentA${i}">—</span>
    <i class="ffBar" id="ffBar${i}"></i><span id="ffNm${i}">—</span></div>`));
function renderDrag() {
  const a = arm(), active = dragActive(), blocked = dragBlock();
  const busy = dragPending?.key === unit.armId;
  const live = active && !blocked;
  if (!live || busy) cancelDragEdit();
  $('dragCard').classList.toggle('selected', dragSelected || a?.mode === 'drag_gravity');
  $('dragCard').classList.toggle('active', live && !busy);
  set('dragStatus', busy ? (active ? '正在锁稳…' : '正在启动…') :
    live ? '拖动中 · 可轻推机械臂' : active ? '拖动状态待核对' : '待机');
  set('dragAction', active ? '退出并锁稳' : '开始拖动示教');
  set('dragHint', blocked || (active ? '保持当前位置，确认锁稳不坠落后再松手' :
    a?.simulated ? '启动将连接实机，请先托稳机械臂' : '请先托稳机械臂再启动'));
  $('dragAction').disabled = !!dragPending || !playable() || (!active && !!blocked);
  for (const input of dragRanges) input.disabled = busy || !playable() || (active && !!blocked);
  renderCalibration(a?.calib_status);
  const feedback = fresh() && (a?.connected || a?.simulated) ? a : null;
  const currents = feedback?.motor_currents_a, torques = feedback?.ff_torques_nm;
  const peak = Math.max(1, ...six(i => Number.isFinite(currents?.[i]) ? Math.abs(currents[i]) : 0));
  const ffPeak = Math.max(.1, ...six(i => Number.isFinite(torques?.[i]) ? Math.abs(torques[i]) : 0));
  six(i => {
    const amps = currents?.[i], valid = Number.isFinite(amps);
    set('currentA' + i, valid ? fmt(amps, 2) + ' A' : '—');
    $('currentBar' + i).style.setProperty('--bar', (valid ? Math.abs(amps) / peak * 100 : 0) + '%');
    const torque = torques?.[i], end = Number.isFinite(torque) ? 50 + torque / ffPeak * 50 : 50;
    set('ffNm' + i, fmt(torque, 2));
    const bar = $('ffBar' + i);
    bar.style.setProperty('--left', Math.min(50, end) + '%');
    bar.style.setProperty('--right', Math.max(50, end) + '%');
  });
}
resetDrag();

function armBusy() {
  const a = arm();
  return !!unit.pendingMotion || unit.motionAck?.ee_active || a?.ee_active || a?.home_active ||
    a?.drag_active || dragPending?.key === unit.armId;
}
async function submitMotion(action, body) {
  if (armBusy() || arm()?.stopped) return;
  const selected = unit;
  selected.pendingMotion = action;
  renderSafety();
  try {
    const result = await armCommand(action, body);
    if (result) {
      // A poll already in flight can still contain the previous preset and idle flag.
      selected.motionAck = {at: performance.now(), ee_active: result.ee_active};
      if (action === 'mit_preset') selected.submittedPreset = result.mit_preset ?? body.preset;
    }
    return result;
  } finally {
    delete selected.pendingMotion;
    renderSafety();
  }
}
function chooseLinear(next) {
  linear = next;
  const speed = linear ? 50 : 60;
  adjust('speedPct', speed);
  set('speedAdvice', '推荐 ' + speed + '%');
  set('speedMetric', linear ? '+X 35 mm · 直线偏离 2.86 mm' : '末端误差 · 实测 0.25–0.46 mm');
  all('[data-linear]').forEach(el => {
    const selected = !!+el.dataset.linear === next;
    el.classList.toggle('on', selected);
    el.setAttribute('aria-pressed', selected);
  });
}
all('[data-linear]').forEach(el => el.onclick = () => {
  const next = !!+el.dataset.linear;
  if (linear === next) return;
  dirty = true;
  chooseLinear(next);
  renderSafety();
});
$('nativeIK').onchange = () => { renderSafety(); renderArm(); };

// PiPER-H step tests, grouped as J1–J3 and J4–J6. These are preset references,
// independent of both the manual MIT editor and drag teaching.
const mitPresets = {
  soft:     [[0.5, 0.04], [5.0, 0.40]],
  balanced: [[1.5, 0.08], [14.0, 0.65]],
  crisp:    [[3.0, 0.12], [26.0, 0.90]]
};
const presetButtons = all('[data-mit-preset]');
const gainPair = ([kp, kd]) => fmt(kp, 1) + ' / ' + fmt(kd, 2);
function renderPresets(live) {
  const pending = unit.pendingMotion === 'mit_preset';
  const submitted = playable() && unit.submittedPreset;
  const reported = arm()?.mit_preset;
  const preset = submitted || reported;
  const profile = Object.hasOwn(mitPresets, preset) ? mitPresets[preset] : null;
  const disabled = !armReady() || arm()?.stopped || armBusy();
  for (const button of presetButtons) {
    const selected = button.dataset.mitPreset === preset;
    button.disabled = disabled;
    button.classList.toggle('on', selected);
    button.setAttribute('aria-pressed', selected);
  }
  set('mitPresetStatus', pending ? '提交中…' : !fresh() ? '离线' :
    arm()?.ee_active ? (arm().mode === 'mit' ? 'MIT 运行中' : '末端运行中') :
    live && !disabled ? '点击即真机保持' : !profile ? '未回报' : submitted ? '已提交' : '已回读');
  set('mitProximal', profile ? gainPair(profile[0]) : '—');
  set('mitDistal', profile ? gainPair(profile[1]) : '—');
}
for (const button of presetButtons) {
  const preset = button.dataset.mitPreset;
  const [proximal, distal] = mitPresets[preset];
  button.title = 'Kp / Kd · J1–J3 ' + gainPair(proximal) + ' · J4–J6 ' + gainPair(distal);
  button.onclick = async () => {
    if (button.disabled) return;
    const selected = unit;
    const result = await submitMotion('mit_preset', {preset});
    if (selected === unit && result?.preview_only) notify(unit.name + ' · MIT 预设仅预览');
  };
}
function syncGains() {
  const params = arm()?.mit_params;
  if (!params) return;
  const fixed = ['torque','drag_gravity'].includes(arm().mode);
  $('mitAxis').hidden = !Array.isArray(params.kp);
  $('gainScope').hidden = !$('mitAxis').hidden;
  for (const id of gains) {
    const v = Array.isArray(params[id]) ? params[id][+$('mitAxis').value] : params[id];
    const lock = fixed && ['kp','dq_des'].includes(id);
    $(id).disabled = $(id + 'Range').disabled = lock;
    adjust(id, lock ? 0 : v, id === 'kd' ? [fixed ? .2 : .04, 5] : null);
  }
}
$('mitAxis').onchange = syncGains;

function motionMode(a) {
  if (a.joints_active) return 'move_j';
  if (a.ee_active) return a.ee_mode || a.live_motion || a.mode;
  if (a.home_active) return 'home';
  if (a.drag_active) return 'drag';
  return a.live_motion;
}
function motionLabel(mode) {
  if (!mode) return '待机';
  const names = {home: '回零', drag: '拖动示教', gripper: '夹爪', joints: 'MOVE_J'};
  return (names[mode] || String(mode).toUpperCase()) + ' 运行中';
}

// Track the submitted values separately from both measured feedback and subsequent edits.
async function submitTarget(action, body) {
  const selected = unit, panel = tab;
  const target = {body, at: null, seenMotion: false};
  selected.targets[panel] = target;
  dirty = false;
  renderSafety();
  const result = action === 'cartesian' ? await submitMotion(action, body) : await armCommand(action, body);
  if (selected.targets[panel] !== target) return;
  const visible = selected === unit && tab === panel;
  if (result?.preview_only === false) {
    target.at = performance.now();
  } else {
    delete selected.targets[panel];
    if (!result && visible) dirty = true;
  }
  if (!visible) return;
  renderSafety();
  if (!result) return;
  if (panel === 'grip') notify(result.preview_only ? '夹爪目标仅预览' : '夹爪指令已下发，请核对实测行程');
  else notify(unit.name + (result.preview_only ? ' · 目标仅预览' : ' · 目标已提交，请核对反馈'));
}
function updateTargets(u, start) {
  const a = state.arms[u.armId];
  if (state.estop_active || state.replay.active || a.stopped) {
    u.targets = {};
    return;
  }
  for (const [panel, target] of Object.entries(u.targets)) {
    // A request started before acknowledgement may still report the previous idle state.
    if (target.at === null || start < target.at) continue;
    if (!state.armed || a.simulated) delete u.targets[panel];
    else if (motionMode(a)) target.seenMotion = true;
    // Fast gripper commands can finish between polls. Allow feedback to catch up
    // when no active frame was observed, including on older servers without live_motion.
    else if (target.seenMotion || start - target.at >= 900) delete u.targets[panel];
  }
}

// These preferences have no corresponding feedback fields in /api/state.
function resetInputs() {
  dirty = false;
  if (tab === 'pose') chooseLinear(unit.targets.pose?.body.linear ?? (arm()?.mode === 'move_l'));
  $('nativeIK').checked = true;
  $('stepMM').value = $('stepDeg').value = '1';
  $('mitAxis').value = '0';
  adjust('effort', 1);
  syncInputs();
}
function syncInputs(current = false) {
  const a = arm(), b = base();
  if (!a || !b) return;
  const body = current ? null : unit.targets[tab]?.body;
  const q = current ? a.joints_deg : body?.joints_deg ?? a.target_joints_deg;
  const pose = body?.xyz_mm ? [...body.xyz_mm, ...body.rpy_deg] : [...a.end_pose.xyz_mm, ...a.end_pose.rpy_deg];
  six(i => {
    adjust('q' + i, q[i], a.limits_deg[i]);
    $('p' + i).value = fmt(pose[i], 3);
  });
  if (body?.speed_pct != null) adjust('speedPct', body.speed_pct);
  else if (tab === 'joints') adjust('speedPct', a.speed_pct);
  syncGains();
  adjust('stroke', current ? a.gripper_mm : body?.stroke_mm ?? a.target_gripper_mm, a.gripper_range_mm);
  if (body?.effort_nm != null) adjust('effort', body.effort_nm);
  $('preset').value = b.preset;
  if (b.orbit_params) {
    const p = b.orbit_params;
    adjust('radius', p.radius_m);
    adjust('velocity', p.speed_mps);
    const clockwise = b.drive_mode === 'orbit_target' ? p.direction === 1 : p.direction === -1;
    $('direction').value = p.direction === 'cw' || clockwise ? 'cw' : 'ccw';
  }
}
$('sync').onclick = $('syncTarget').onclick = () => {
  delete unit.targets[tab];
  syncInputs(true);
  dirty = true;
  render();
};
$('enable').onclick = () => armCommand('enable', {enable: !arm().enabled});
$('home').onclick = $('zero').onclick = async () => {
  releaseDrive();
  const selected = unit;
  if ((!state.sim_mode || (state.armed && unit.armId === 'arm_0')) &&
      !await modal('回零 ' + slotName(unit.armId), '确认机械臂有足够净空，已检查零位和机械限位。', true)) return;
  if (await armCommand('home', {duration_s: 8, speed_pct: 15}) && selected === unit) dirty = false;
};
$('sendPosition').onclick = () => {
  if ($('sendPosition').disabled || !valid(tab,'speed')) return;
  const speed_pct = value('speedPct');
  if (tab === 'joints') return submitTarget('joints', {joints_deg: six(i => value('q' + i)), speed_pct});
  const positions = six(i => value('p' + i));
  return submitTarget('cartesian', {xyz_mm: positions.slice(0,3), rpy_deg: positions.slice(3), linear, use_native_ik: $('nativeIK').checked, speed_pct});
};
$('preview').onclick = async () => {
  const selected = unit;
  const data = await post(armPath('preview_can'));
  if (data && selected === unit && !stopped()) modal('CAN 帧预览 · ' + selected.name, data.frames?.length ?
    data.frames.map(f => f.id + '   ' + f.data).join('\n') : '暂无帧，请先在仿真中提交指令。');
};
$('sendMIT').onclick = async () => {
  if (!valid('gains')) return;
  const selected = unit;
  const params = {};
  for (const id of gains) {
    const previous = arm().mit_params[id];
    params[id] = Array.isArray(previous) ? previous.map((v,i) => i === +$('mitAxis').value ? value(id) : v) : value(id);
  }
  if (await armCommand('mit', params) && selected === unit) {
    delete unit.submittedPreset;
    dirty = false;
    notify(unit.name + ' · 已提交 MIT 参数');
  }
};
all('[data-grip]').forEach(el => el.onclick = () => {
  const [lo, hi] = arm()?.gripper_range_mm || [0,100];
  adjust('stroke', lo + (hi-lo)*+el.dataset.grip);
  renderClaw();
  dirty = true;
});
$('sendGrip').onclick = () => {
  if ($('sendGrip').disabled || !valid('gripSettings')) return;
  return submitTarget('gripper', {stroke_mm: value('stroke'), effort_nm: value('effort')});
};

function renderClaw() {
  const stroke = value('strokeRange');
  $('claw').style.setProperty('--opening', (36 + stroke * .65) + 'px');
  set('gripTarget', fmt(stroke) + ' mm');
}
$('gripSettings').addEventListener('input', renderClaw);
function renderArm() {
  const a = arm();
  if (!a) return;
  const selectedMode = dragSelected || dragActive() ? 'drag_gravity' : a.mode;
  all('[data-mode]').forEach(el => el.classList.toggle('on', el.dataset.mode === selectedMode));
  set('enable', a.enabled ? '已使能 · 关闭' : a.stopped ? '重新使能' : '使能');
  $('enable').classList.toggle('on', a.enabled);
  const pose = [...a.end_pose.xyz_mm, ...a.end_pose.rpy_deg];
  const feedback = fresh() && (a.connected || a.simulated);
  const ik = feedback && vector(a.native_ik_joints_deg);
  set('ikStatus', !feedback ? '离线' : !$('nativeIK').checked ? '已关闭' : ik ? '已反馈' : '等待反馈');
  $('ikStatus').classList.toggle('on', !!ik && $('nativeIK').checked);
  const motion = feedback && !stopped() && !a.stopped && motionMode(a);
  $('jointStatus').hidden = !unit.targets.joints || motion !== 'move_j';
  $('eeStatus').hidden = !feedback || stopped() || a.stopped || (!motion && typeof a.ee_active !== 'boolean');
  $('eeStatus').classList.toggle('on', !!motion);
  set('eeStatus', motion ? motionLabel(motion) : '末端待机');
  const maxTorque = Math.max(.1, ...a.gravity_comp_nm.map(Math.abs));
  six(i => {
    set('now' + i, fmt(pose[i], 2));
    const compare = fmt(a.joints_deg[i]) + ' / ' + fmt(a.native_ik_joints_deg?.[i]);
    set('pair' + i, compare);
    set('nm' + i, fmt(a.gravity_comp_nm[i], 2));
    $('bar' + i).style.setProperty('--bar', Math.abs(a.gravity_comp_nm[i]) / maxTorque * 100 + '%');
  });
  set('gripRead', '当前 ' + fmt(a.gripper_mm) + ' mm');
  renderClaw();
  const t = a.teleop;
  set('teleState', t.enabled ? t.source : '预留 · 待接入');
  set('deadman', '死人开关 · ' + (t.deadman == null ? '未接入' : t.deadman ? '按下' : '释放'));
  $('deadman').classList.toggle('on', !!t.deadman);
}

const driveModes = {
  omni_direct: '全向直控', crab_walk: '螃蟹平移', pivot_turn: '原地自旋', ackermann_sim: '模拟阿克曼',
  orbit_target: '绕点公转', figure8_demo: '8 字演示', square_patrol: '方框巡航'
};
const mecanum = () => base()?.wheels === 'mecanum';
function setDrive(mode) {
  releaseDrive();
  if (!valid('driveSettings')) return;
  // The orbit controller takes a lateral sign and computes wz = -vy / radius.
  const sign = $('direction').value === 'cw' ? -1 : 1;
  baseCommand('drive_mode', {mode, radius_m: value('radius'), speed_mps: value('velocity'),
    direction: mode === 'orbit_target' ? -sign : sign});
}
for (const [mode, label] of Object.entries(driveModes)) {
  const el = document.createElement('button');
  el.textContent = label;
  el.dataset.drive = mode;
  el.onclick = () => setDrive(mode);
  $('driveModes').append(el);
}
$('applyOrbit').onclick = () => setDrive('orbit_target');
all('[data-wheel]').forEach(el => el.onclick = () => {
  releaseDrive();
  baseCommand('wheels', {wheels: el.dataset.wheel});
});
$('preset').onchange = async () => {
  releaseDrive();
  const preset = $('preset').value;
  const unlock_fast = preset === 'fast_demo';
  if (unlock_fast && !await modal('解锁 fast_demo', '高速档仅供预览。确认切换当前底盘的速度上限？', true)) {
    $('preset').value = base().preset;
    return;
  }
  baseCommand('preset', {preset, unlock_fast});
};
$('resetPose').onclick = () => baseCommand('reset_pose');
$('stopMacro').onclick = () => {
  releaseDrive();
  post(basePath('stop_macro'));
};

const keys = new Set();
const neutral = {vx: 0, vy: 0, wz: 0, steer_rad: 0};
let drive = null;
function releaseDrive(send = true) {
  keys.clear();
  if (!drive) return;
  const key = drive.key;
  drive = null;
  $('stick').firstElementChild.style.transform = '';
  if (send) post(basePath('vel', key), neutral);
}
function manual() {
  return driving() && baseReady() && !base().macro_running && !$('modal').open && !document.hidden;
}
function startDrive(source, pointerId) {
  if (!manual() || drive) return false;
  drive = {key: unit.baseId, source, pointerId, x: 0, y: 0, turn: 0, busy: false};
  return true;
}
async function pulse() {
  if (!drive) return;
  if (!manual()) return releaseDrive();
  const d = drive;
  if (d.busy) return;
  const [v, w] = ({safe_bringup:[.15,.4], agile_omni:[.65,1.4], fast_demo:[.9,1.75]})[base().preset] || [.1,.2];
  const mode = base().drive_mode;
  const direct = mode === 'omni_direct' || mode === 'crab_walk';
  const lateral = direct && mecanum();
  const norm = Math.max(1, Math.hypot(d.x, d.y));
  const turn = clamp(d.turn + (lateral ? 0 : d.y), -1, 1);
  const command = {
    vx: mode === 'pivot_turn' ? 0 : d.x * v / norm,
    vy: lateral ? d.y * v / norm : 0,
    wz: mode === 'crab_walk' || mode === 'ackermann_sim' ? 0 : turn * w,
    steer_rad: mode === 'ackermann_sim' ? turn * .55 : 0
  };
  const directional = d.action && direct;
  d.busy = true;
  const result = directional ? await baseCommand('direction', {action:d.action, speed:v}) : await baseCommand('vel',command);
  d.busy = false;
  if (!result && drive === d) releaseDrive();
  // A release may race the last in-flight nonzero request.
  if (drive?.key !== d.key && !stopped()) post(basePath('vel', d.key), neutral);
}
setInterval(pulse, 90);
function pointStick(event) {
  if (!drive || drive.source !== 'stick' || drive.pointerId !== event.pointerId) return;
  const rect = $('stick').getBoundingClientRect();
  const x = (rect.top + rect.height / 2 - event.clientY) / (rect.height * .32);
  const y = (rect.left + rect.width / 2 - event.clientX) / (rect.width * .32);
  const norm = Math.max(1, Math.hypot(x,y));
  drive.x = x / norm;
  drive.y = y / norm;
  $('stick').firstElementChild.style.transform = `translate(${-drive.y*84}%,${-drive.x*84}%)`;
}
$('stick').onpointerdown = event => {
  if (event.button || !startDrive('stick',event.pointerId)) return;
  $('stick').setPointerCapture(event.pointerId);
  pointStick(event);
  pulse();
};
$('stick').onpointermove = pointStick;
const arrows = ['diag_fl','forward','diag_fr','strafe_left','stop','strafe_right','diag_bl','backward','diag_br'];
arrows.forEach((action,i) => {
  const el = document.createElement('button');
  el.textContent = '↖↑↗←■→↙↓↘'[i];
  el.title = action;
  el.dataset.action = action;
  if (action === 'stop') el.onclick = $('stopMacro').onclick;
  else el.onpointerdown = event => {
    if (event.button || !startDrive('pad',event.pointerId)) return;
    el.setPointerCapture(event.pointerId);
    drive.action = action;
    drive.x = 1 - Math.floor(i / 3);
    drive.y = 1 - i % 3;
    pulse();
  };
  $('pad').append(el);
});
for (const eventName of ['pointerup','pointercancel','lostpointercapture']) {
  window.addEventListener(eventName, event => {
    if (drive?.pointerId === event.pointerId) releaseDrive();
  });
}
window.addEventListener('blur', () => releaseDrive());
window.addEventListener('pagehide', () => releaseDrive());
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseDrive(); });
function keyboardDrive() {
  if (!keys.size) return releaseDrive();
  drive.x = keys.has('KeyW') - keys.has('KeyS');
  drive.y = keys.has('KeyA') - keys.has('KeyD');
  drive.turn = keys.has('KeyQ') - keys.has('KeyE');
  pulse();
}
window.addEventListener('keydown', e => {
  const editing = e.target instanceof Element && (e.target.matches('input,select,textarea') || e.target.isContentEditable);
  if (e.code === 'Space' || e.key === ' ') {
    if (e.isComposing || (editing && !e.target.matches('#dragSettings input'))) return;
    e.preventDefault();
    if (!e.repeat) $('estop').click();
    return;
  }
  if (e.key === 'Escape') releaseDrive();
  if (!/^Key[WASDQE]$/.test(e.code) || e.ctrlKey || e.metaKey || e.altKey || e.isComposing ||
      editing || !manual()) return;
  e.preventDefault();
  if (e.repeat || (drive && drive.source !== 'keyboard')) return;
  if (!drive) startDrive('keyboard');
  keys.add(e.code);
  keyboardDrive();
}, true);
window.addEventListener('keyup', e => {
  if (keys.delete(e.code)) keyboardDrive();
});

function renderDrive() {
  const b = base();
  if (!b) return;
  all('[data-wheel]').forEach(el => el.classList.toggle('on', el.dataset.wheel === b.wheels));
  if (document.activeElement !== $('preset')) $('preset').value = b.preset;
  all('[data-drive]').forEach(el => {
    const mode = el.dataset.drive;
    el.classList.toggle('on', mode === b.drive_mode);
    if (!mecanum() && ['crab_walk','orbit_target'].includes(mode)) el.disabled = true;
  });
  $('applyOrbit').disabled = !baseReady() || !mecanum();
  all('[data-action]').forEach((el,i) => {
    const pivot = b.drive_mode === 'pivot_turn';
    el.disabled = i !== 4 && (!manual() || (pivot ? i < 3 || i > 5 : !mecanum() && i % 3 !== 1));
  });
  set('odometry', 'X ' + fmt(b.pose.x, 2) + ' m   Y ' + fmt(b.pose.y, 2) + ' m   Yaw ' + fmt(b.pose.yaw * 180 / Math.PI) + '°');
  set('baseHint', b.macro_running ? '自动运动中 · 停止后可手动驾驶' :
    !mecanum() ? '普通轮禁止横移 · A/D 转向，公转需麦轮' : b.last_message || '麦轮支持横移');
}

let libraryLoaded = false, replayBusy = false, lastLogs = '';
async function library(selected) {
  try {
    const {items} = await request('/api/recordings');
    const previous = selected || $('library').value;
    $('library').replaceChildren(new Option('历史录制',''), ...items.map(item => new Option(item.name,item.name)));
    $('library').value = items.some(item => item.name === previous) ? previous : '';
    libraryLoaded = true;
    renderSafety();
  } catch (error) { notify('历史录制读取失败 · ' + error.message); }
}
$('library').onchange = renderSafety;
// Names are local drafts. The server always records both units in one file.
const recordDrafts = new Map();
$('recordName').oninput = () => recordDrafts.set(unit, $('recordName').value);
$('record').onclick = async () => {
  const active = state.recording.active;
  const selected = unit;
  const result = active ? await post('/api/record/stop') : await post('/api/record/start', {name: $('recordName').value.trim()});
  if (result && !active) recordDrafts.delete(selected);
};
function showProgress(p) {
  $('seek').value = p;
  fill($('seek'));
  set('progress', Math.round(p * 100) + '%');
}
$('seek').oninput = () => { editingSeek = true; showProgress(value('seek')); };
$('seek').onchange = async () => {
  const progress = value('seek');
  if (paused) paused.progress = progress;
  else if (state.replay.active) await post('/api/replay/seek', {progress});
  editingSeek = false;
};
$('seek').onpointercancel = () => { editingSeek = false; };
$('play').onclick = async () => {
  if (replayBusy) return;
  releaseDrive();
  replayBusy = true;
  renderSafety();
  const replay = state.replay;
  try {
    if (replay.active && !replay.paused && !paused) {
      // There is no pause route. Stop the server clock and retain its last preview locally.
      const frame = {name: replay.name, progress: replay.progress, arms: state.arms, bases: state.bases};
      if (await post('/api/replay/stop') && !stopped()) paused = frame;
    } else {
      const resume = paused || (replay.paused ? replay : null);
      const name = resume?.name || $('library').value;
      const progress = resume?.progress;
      if (replay.active && replay.paused && !await post('/api/replay/stop')) return;
      if (!fresh() || stopped()) return;
      if (name && await post('/api/replay/start', {name, speed: +$('rate').value, loop: $('loop').checked})) {
        paused = null;
        if (progress && !stopped()) await post('/api/replay/seek', {progress});
      }
    }
  } finally { replayBusy = false; render(); }
};
$('stopPlay').onclick = async () => {
  paused = null;
  editingSeek = false;
  await post('/api/replay/stop');
  render();
};
function renderTransport() {
  if (!state) return;
  const {recording:r, replay:p, logs} = state;
  const elapsed = Math.floor(r.duration_s);
  set('counter', [Math.floor(elapsed/60), elapsed%60].map(x => String(x).padStart(2,'0')).join(':') + ' · ' + r.frames + ' 帧');
  const name = r.active ? r.name : recordDrafts.get(unit) || '';
  if ($('recordName').value !== name) $('recordName').value = name;
  $('recordName').disabled = r.active;
  set('record', r.active ? '■ 停止录制' : '● 录制全部');
  set('play', paused || p.paused ? '▶ 继续' : p.active ? 'Ⅱ 暂停' : '▶ 播放');
  $('library').disabled = !!paused || p.active;
  $('rate').disabled = $('loop').disabled = p.active && !paused;
  if (p.active && !paused) {
    $('library').value = p.name;
    $('rate').value = String(p.speed).replace(/^0\./,'.');
    $('loop').checked = !!p.loop;
  }
  if (!editingSeek) showProgress(paused?.progress ?? p.progress);
  const signature = JSON.stringify(logs);
  if (signature === lastLogs) return;
  lastLogs = signature;
  const nodes = logs.slice().reverse().map(entry => {
    const row = document.createElement('div'), level = document.createElement('b');
    level.textContent = entry.level.toUpperCase();
    level.className = entry.level === 'warning' ? 'warn' : entry.level;
    row.append(new Date(entry.ts*1000).toLocaleTimeString('zh-CN',{hour12:false}), level, entry.msg ?? entry.message);
    return row;
  });
  $('log').replaceChildren(...nodes);
}
$('toggleLog').onclick = () => {
  const expanded = $('events').classList.toggle('open');
  $('toggleLog').setAttribute('aria-expanded', expanded);
  if (!expanded) $('log').scrollTop = 0;
};

let scene;
function sceneUnavailable() {
  $('sceneError').hidden = false;
  set('sceneError', '三维视图不可用，请检查本地场景资源与 WebGL。');
  all('[data-view]').forEach(el => el.disabled = true);
  scene = null;
}
try {
  if (window.createAgilex3DScene) scene = window.createAgilex3DScene($('viewport'));
  if (!scene) sceneUnavailable();
} catch (error) {
  console.error('初始化三维视图失败', error);
  sceneUnavailable();
}
function markCamera(preset) {
  all('[data-view]').forEach(el => {
    el.classList.toggle('on', el.dataset.view === preset);
    el.setAttribute('aria-pressed', el.dataset.view === preset);
  });
}
all('[data-view]').forEach(el => {
  el.disabled = !scene || scene.isWebGL === false;
  el.onclick = () => {
    scene?.setCameraPreset(el.dataset.view);
    markCamera(el.dataset.view);
  };
});
markCamera('iso');
for (const event of ['pointerdown', 'wheel']) {
  $('viewport').addEventListener(event, () => markCamera(null), {passive:true});
}

function renderStage() {
  const a = arm(), b = base();
  set('feed', !online ? (state ? '最后反馈' : '等待服务') : paused || state.replay.paused ? '回放暂停' :
    state.replay.active ? '回放预览' : state.preview_only ? '仅预览' : '');
  ['X','Y','Z'].forEach((key,i) => set('tcp' + key, fmt(a?.end_pose.xyz_mm[i])));
  set('gripMM', fmt(a?.gripper_mm));
  for (const key of ['vx','vy','wz']) set(key, fmt(b?.cmd_vel[key], 2));
  const baseOnline = fresh() && (b?.connected || b?.simulated);
  const code = baseOnline && b.fault_code != null ? Number(b.fault_code) : NaN;
  set('voltage', baseOnline ? fmt(b.battery_voltage_v) : '—');
  set('faultCode', Number.isInteger(code) ? '0x' + code.toString(16).padStart(4, '0') : '—');
  $('faultCode').classList.toggle('fault', !!code);
  $('faultCode').title = ['底盘故障码', ...(b?.fault_bits || [])].join(' · ');
  const armOnline = fresh() && (a?.connected || a?.simulated);
  const motion = armOnline && !stopped() && !a.stopped && motionMode(a);
  set('liveMotion', !armOnline ? '离线' : stopped() ? '急停' : a.stopped ? '停止' : motionLabel(motion));
  $('liveMotion').classList.toggle('on', !!motion);
  if (!scene || !a || !b) return;
  try {
    const frozen = !online || paused || state.replay.paused;
    const target = tab === 'joints' && (dirty || unit.targets.joints) ? six(i => value('q' + i)) : null;
    scene.update({
      arm: vector(target) ? {...a, target_joints_deg: target} : a,
      base: frozen ? {...b, cmd_vel: neutral} : b,
      unitLabel: unit.name, estopActive: !!stopped()
    });
  } catch (error) {
    console.error('三维视图更新失败', error);
    sceneUnavailable();
  }
}
function render() {
  renderSafety();
  renderSlots();
  renderArm();
  renderDrive();
  renderTransport();
  renderStage();
}
async function poll() {
  const start = performance.now();
  try {
    const next = await request('/api/state', undefined, 750);
    if (!units.every(u => next.arms?.[u.armId]?.end_pose && next.bases?.[u.baseId]?.cmd_vel)) {
      throw Error('单元状态不完整');
    }
    if (next.estop_active) { pendingStop = false; paused = null; }
    const mode = next.arms[unit.armId].mode;
    const modeChanged = arm()?.mode !== mode;
    const reset = !online || state.replay.active !== next.replay.active ||
      state.estop_active !== next.estop_active || (tab !== 'pose' && modeChanged) ||
      base()?.drive_mode !== next.bases[unit.baseId].drive_mode || base()?.wheels !== next.bases[unit.baseId].wheels;
    if (state?.recording.active && !next.recording.active) library(next.recording.name);
    if ((dragActive() && !next.arms[unit.armId].drag_active) || (!state?.estop_active && next.estop_active) ||
        state?.replay.active !== next.replay.active) resetDrag();
    state = next;
    for (const u of units) {
      updateTargets(u, start);
      if (start < u.motionAck?.at) continue;
      delete u.motionAck;
      if (next.arms[u.armId].mit_preset != null || !online || next.estop_active) delete u.submittedPreset;
    }
    online = true;
    lastOK = performance.now();
    if (calibPendingSince !== null && start >= calibPendingSince) calibPendingSince = null;
    syncDrag(start);
    set('latency', 'API · ' + Math.round(lastOK-start) + ' ms');
    if (!libraryLoaded) library();
    if (reset && !unit.targets[tab]) resetInputs();
    else if (!unit.targets[tab] && !dirty && !document.activeElement.matches('#controls input, #controls select')) {
      // Returning to MOVE_J after completion must not reset the chosen path or speed.
      if (tab === 'pose' && modeChanged && ['move_p', 'move_l'].includes(mode) && linear !== (mode === 'move_l'))
        chooseLinear(mode === 'move_l');
      syncInputs();
    }
  } catch (err) {
    online = false;
    libraryLoaded = false;
    set('latency', '连接中断 · 控制已锁定');
  } finally {
    setTimeout(poll, online ? Math.max(10,180-(performance.now()-start)) : 1000);
    render();
  }
}
openTab('pose', true);
if (location.protocol !== 'file:') poll();
else set('latency','离线 · 请通过 Robot Studio 服务访问');
