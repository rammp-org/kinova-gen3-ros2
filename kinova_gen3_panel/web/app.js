// Arm control panel page. Talks only to the panel node over one WebSocket (/ws).
// The node is the authority on every safety rule; this page also does its part:
// held jog messages come only from a 50 ms timer started by a press, and every
// way of letting go (release, blur, hidden tab, lost socket) stops it.
import { createView } from './view3d.js';

const $ = id => document.getElementById(id);
const DEG = 180 / Math.PI;
const HOLD_MS = 50;
const STALE_MS = 500; // state is 20 Hz
const DEAD_MS = 3000; // no state at all for this long: drop the socket and reconnect
const EE_AXES = [['x', 'X', 'w', 's'], ['y', 'Y', 'a', 'd'], ['z', 'Z', 'r', 'f'],
  ['roll', 'Roll', 'j', 'l'], ['pitch', 'Pitch', 'i', 'k'], ['yaw', 'Yaw', 'u', 'o']];
const KEYS = {};
EE_AXES.forEach(([axis, , plus, minus]) => { KEYS[plus] = [axis, 1]; KEYS[minus] = [axis, -1]; });
const TERMINAL = ['done', 'succeeded', 'success', 'aborted', 'canceled', 'cancelled', 'rejected', 'failed', 'error'];
const LEVELS = [['OK', 'good'], ['Warn', 'warning'], ['Error', 'critical'], ['Stale', '']];

// ---------------------------------------------------------------- state
let ws = null, backoff = 250, linkUp = false;
let hello = null, st = null, stateAt = 0, features = {};
let frame = 'mount', poseMode = 'rel';
let hold = null; // { msg, key, btn, timer }
let pending = null; // the request a confirm dialog would re-send

// ---------------------------------------------------------------- socket
function connect() {
  setLink('connecting');
  const sock = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws = sock;
  sock.onopen = () => { if (ws === sock) { linkUp = true; stateAt = performance.now(); setLink('up'); } };
  sock.onmessage = e => { if (ws === sock) { backoff = 250; try { onMessage(JSON.parse(e.data)); } catch (err) { console.error(err); } } };
  sock.onerror = () => { if (ws === sock) stopHold(false); };
  sock.onclose = () => { if (ws === sock) lost(); };
}

function lost() {
  const sock = ws;
  ws = null;
  linkUp = false;
  stopHold(false);
  if (sock) { sock.onopen = sock.onmessage = sock.onerror = sock.onclose = null; try { sock.close(); } catch (e) { /* already closed */ } }
  hello = null; st = null; features = {};
  closeConfirm();
  renderAll();
  const wait = backoff;
  backoff = Math.min(2000, backoff * 2);
  setLink('down', wait);
  setTimeout(connect, wait);
}

function send(obj) {
  if (!ws || ws.readyState !== WebSocket.OPEN) return false;
  ws.send(JSON.stringify(obj));
  return true;
}

function setLink(s, wait) {
  const el = $('linkState');
  el.className = 'ax-status ' + (s === 'up' ? 'good' : s === 'down' ? 'critical' : 'warning');
  el.textContent = s === 'up' ? 'Connected' : s === 'down' ? `Disconnected, retrying in ${(wait / 1000).toFixed(1)} s` : 'Connecting';
  $('estopBtn').classList.toggle('offline', s !== 'up');
}

function onMessage(m) {
  switch (m.t) {
    case 'hello':
      hello = m;
      features = m.features || {};
      setupFromHello();
      break;
    case 'state':
      st = m;
      stateAt = performance.now();
      if (hold && !jogAllowed()) stopHold();
      view.setJoints(m.q, m.gripper ? m.gripper.position : null);
      break;
    case 'features':
      features = m.features || {};
      renderAll();
      break;
    case 'diag':
      renderDiag(Array.isArray(m.items) ? m.items : Array.isArray(m.diag) ? m.diag : []);
      break;
    case 'collision_model':
      view.setCollisionModel(m.model || m);
      break;
    case 'confirm':
      openConfirm(m);
      break;
    case 'event':
      addEvent(m.level, m.text);
      break;
  }
}

// ---------------------------------------------------------------- derived
const connected = () => linkUp && !!hello;
const has = f => !!(features[f] && features[f].ok);
const viewOnly = () => !!(st && st.role === 'viewer' && st.control && st.control.ours);
const canCommand = () => connected() && has('arm') && !viewOnly();
const estopped = () => !!(st && st.estop && (st.estop.state === 'engaged' || st.estop.state === 'releasing'));
const goalActive = () => !!(st && st.goal && !TERMINAL.includes(String(st.goal.phase).toLowerCase()));
const jogAllowed = () => canCommand() && !estopped() && !goalActive() && !pending;

// ---------------------------------------------------------------- hold-to-jog
function startHold(msg, key, btn) {
  if (!jogAllowed()) { explainJog(); return; }
  if (hold) clearHold();
  const m = { t: 'jog', ...msg, frame };
  send(m);
  hold = { msg: m, key, btn, timer: setInterval(() => { if (!send(m)) stopHold(false); }, HOLD_MS) };
  btn?.classList.add('held');
}

function clearHold() {
  clearInterval(hold.timer);
  hold.btn?.classList.remove('held');
  hold = null;
}

function stopHold(sendStop = true) {
  if (!hold) return;
  clearHold();
  if (sendStop) send({ t: 'jog_stop' });
}

function explainJog() {
  if (!connected()) flash('warning', 'Not connected to the panel node.');
  else if (estopped()) flash('warning', 'The panel e-stop is engaged. Release it first.');
  else if (goalActive()) flash('warning', 'A planned move is running. Cancel it to jog.');
  else if (viewOnly()) flash('warning', 'View only: another browser has control. Take over first.');
  else if (pending) flash('warning', 'Answer the confirm first.');
}

function holdButton(btn, msg) {
  btn.addEventListener('pointerdown', e => {
    if (e.button !== 0) return;
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch (err) { /* pointer already gone */ }
    startHold(msg, null, btn);
  });
  const end = () => { if (hold && hold.btn === btn) stopHold(); };
  ['pointerup', 'pointercancel', 'pointerleave', 'lostpointercapture'].forEach(ev => btn.addEventListener(ev, end));
  btn.addEventListener('contextmenu', e => e.preventDefault());
}

const typing = el => el && (el.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(el.tagName) && el.type !== 'range' && el.type !== 'checkbox');

window.addEventListener('keydown', e => {
  if (e.key === 'Escape') { e.preventDefault(); if (!e.repeat) estop(); return; }
  if (e.repeat || e.ctrlKey || e.metaKey || e.altKey || typing(e.target)) return;
  const k = KEYS[e.key.toLowerCase()];
  if (!k) return;
  e.preventDefault();
  startHold({ target: 'ee', axis: k[0], dir: k[1] }, e.key.toLowerCase(), $(`jog-${k[0]}-${k[1]}`));
});
window.addEventListener('keyup', e => { if (hold && hold.key && e.key.toLowerCase() === hold.key) stopHold(); });
window.addEventListener('blur', () => stopHold());
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'hidden') stopHold(); });
window.addEventListener('pagehide', () => stopHold());

// ---------------------------------------------------------------- e-stop and control
function estop() {
  const ok = send({ t: 'estop' });
  stopHold();
  closeConfirm();
  if (!ok) flash('critical', 'Not connected: this e-stop cannot reach the arm. Use the hardware e-stop.');
}
const estopBtn = $('estopBtn');
estopBtn.addEventListener('pointerdown', e => { if (e.button === 0) estop(); });
estopBtn.addEventListener('click', e => { if (e.detail === 0) estop(); }); // keyboard activation
$('estopReleaseBtn').onclick = () => send({ t: 'estop_release' });
$('takeBtn').onclick = () => send({ t: 'take_control', force: false });
$('takeoverBtn').onclick = () => send({ t: 'takeover', force: false });
$('releaseBtn').onclick = () => { stopHold(); send({ t: 'release' }); };

const dlg = $('confirm');
function openConfirm(m) {
  stopHold();
  pending = m.req;
  $('confirmText').textContent = m.text;
  const t = pending && pending.t;
  $('confirmOk').textContent = ['jog', 'take_control', 'takeover'].includes(t) ? 'Take control' : 'Take control and send';
  if (!dlg.open) dlg.show(); // not modal: the e-stop must stay clickable
}
function closeConfirm() { pending = null; if (dlg.open) dlg.close(); }
$('confirmCancel').onclick = closeConfirm;
dlg.addEventListener('close', () => { pending = null; });
$('confirmOk').onclick = () => {
  const req = pending;
  closeConfirm();
  if (!req) return;
  // A jog is a held command: re-sending one would move the arm with nothing held.
  // Take control instead; the next press jogs.
  if (req.t === 'jog') send({ t: 'take_control', force: true });
  else send({ ...req, force: true });
};

// ---------------------------------------------------------------- one-shot commands
function cmd(btn, msg, label) {
  if (!send(msg)) { flash('warning', 'Not connected to the panel node.'); return; }
  if (!btn) return;
  axBusy(btn, true, label);
  setTimeout(() => axBusy(btn, false), 1500);
}

$('clearFaults').onclick = e => cmd(e.currentTarget, { t: 'clear_faults' }, 'Clearing');
$('recoverLimits').onclick = e => cmd(e.currentTarget, { t: 'recover_joint_limits' }, 'Recovering');
const gripTarget = $('gripTarget');
gripTarget.oninput = () => { $('gripTargetVal').textContent = `${gripTarget.value} %`; };
$('gripMove').onclick = e => cmd(e.currentTarget, { t: 'gripper', position: gripTarget.value / 100 }, 'Moving');
$('gripOpen').onclick = e => cmd(e.currentTarget, { t: 'gripper', position: 0 }, 'Opening');
$('gripClose').onclick = e => cmd(e.currentTarget, { t: 'gripper', position: hello ? hello.gripper_closed : 0.9 }, 'Closing');
const scaleTarget = $('scaleTarget');
scaleTarget.oninput = () => { $('scaleTargetVal').textContent = `${scaleTarget.value} %`; scaleTarget.dataset.touched = '1'; };
$('scaleSet').onclick = e => cmd(e.currentTarget, { t: 'speed_scale', value: scaleTarget.value / 100 }, 'Setting');
$('contactProfile').onchange = e => { send({ t: 'contact_profile', profile: e.target.value }); e.target.blur(); };
$('mode').onchange = e => { send({ t: 'mode', mode: e.target.value }); e.target.blur(); };
const jogSpeed = $('jogSpeed');
let speedSent = 0;
jogSpeed.oninput = () => {
  $('jogSpeedVal').textContent = `${jogSpeed.value} %`;
  const now = performance.now();
  if (now - speedSent > 100) { speedSent = now; send({ t: 'jog_speed', frac: jogSpeed.value / 100 }); }
};
jogSpeed.onchange = () => { send({ t: 'jog_speed', frac: jogSpeed.value / 100 }); jogSpeed.blur(); };

function setFrame(f) {
  frame = f;
  $('frameMount').setAttribute('aria-pressed', String(f === 'mount'));
  $('frameTool').setAttribute('aria-pressed', String(f === 'tool'));
}
$('frameMount').onclick = () => setFrame('mount');
$('frameTool').onclick = () => setFrame('tool');

// ---------------------------------------------------------------- jog buttons
EE_AXES.forEach(([axis, label, plus, minus]) => {
  const grid = $('eeJog');
  const name = document.createElement('span');
  name.className = 'name';
  name.textContent = label;
  grid.appendChild(name);
  [[-1, minus], [1, plus]].forEach(([dir, key]) => {
    const b = document.createElement('button');
    b.className = 'ax-btn jog';
    b.id = `jog-${axis}-${dir}`;
    b.dataset.cmd = '';
    b.innerHTML = `${dir < 0 ? '−' : '+'}${label} <kbd>${key.toUpperCase()}</kbd>`;
    holdButton(b, { target: 'ee', axis, dir });
    grid.appendChild(b);
  });
});
const jointNames = [];
for (let i = 0; i < 7; i++) {
  const grid = $('jointJog');
  const name = document.createElement('span');
  name.className = 'name';
  name.innerHTML = `J${i + 1}<small>—</small>`;
  jointNames.push(name);
  grid.appendChild(name);
  [-1, 1].forEach(dir => {
    const b = document.createElement('button');
    b.className = 'ax-btn jog';
    b.dataset.cmd = '';
    b.textContent = `${dir < 0 ? '−' : '+'}J${i + 1}`;
    holdButton(b, { target: 'joint', axis: i, dir });
    grid.appendChild(b);
  });
}
function focusJoint(k) {
  jointNames.forEach((n, i) => n.classList.toggle('focus', i === k));
  if (k >= 0) jointNames[k].scrollIntoView({ block: 'nearest', behavior: 'smooth' });
}

// ---------------------------------------------------------------- planned moves
const jointInputs = [];
for (let i = 0; i < 7; i++) {
  const l = document.createElement('label');
  l.innerHTML = `J${i + 1}<input class="ax-input" type="number" step="1" value="0">`;
  $('jointTarget').appendChild(l);
  jointInputs.push(l.querySelector('input'));
}
const POSE_FIELDS = [['X', 'mm'], ['Y', 'mm'], ['Z', 'mm'], ['Roll', '°'], ['Pitch', '°'], ['Yaw', '°']];
const poseInputs = POSE_FIELDS.map(([n, u]) => {
  const l = document.createElement('label');
  l.innerHTML = `${n}, ${u}<input class="ax-input" type="number" step="${u === 'mm' ? 5 : 1}" value="0">`;
  $('poseTarget').appendChild(l);
  return l.querySelector('input');
});
const fin = v => Number.isFinite(v);
function moveSpeed() {
  const s = parseFloat($('moveSpeed').value);
  return fin(s) && s > 0 && s <= 1 ? s : null;
}
function goal(btn, body) {
  const speed = moveSpeed();
  if (speed == null) { flash('warning', 'Move speed must be above 0 and at most 1.'); return; }
  cmd(btn, { t: 'goal', ...body, speed }, 'Sending');
}
$('jointUseCurrent').onclick = () => {
  if (!st || !st.q) { flash('warning', 'No joint angles yet.'); return; }
  st.q.forEach((v, i) => { jointInputs[i].value = v == null ? '' : (v * DEG).toFixed(1); });
};
$('jointGo').onclick = e => {
  const joints = jointInputs.map(el => parseFloat(el.value) / DEG);
  if (!joints.every(fin)) { flash('warning', 'Fill in all seven joint angles.'); return; }
  goal(e.currentTarget, { kind: 'joints', joints });
};
function setPoseMode(m) {
  poseMode = m;
  $('poseAbs').setAttribute('aria-pressed', String(m === 'abs'));
  $('poseRel').setAttribute('aria-pressed', String(m === 'rel'));
}
$('poseAbs').onclick = () => setPoseMode('abs');
$('poseRel').onclick = () => { setPoseMode('rel'); poseInputs.forEach(el => (el.value = 0)); };
$('poseUseCurrent').onclick = () => {
  const p = st && st.ee && st.ee.pose;
  if (!p || !p.every(fin)) { flash('warning', 'No end effector pose yet.'); return; }
  const rpy = quatToRpy(p.slice(3));
  setPoseMode('abs');
  [p[0] * 1000, p[1] * 1000, p[2] * 1000, ...rpy.map(a => a * DEG)].forEach((v, i) => { poseInputs[i].value = v.toFixed(1); });
};
$('poseGo').onclick = e => {
  const v = poseInputs.map(el => parseFloat(el.value));
  if (!v.every(fin)) { flash('warning', 'Fill in all six pose fields.'); return; }
  let xyz = v.slice(0, 3).map(x => x / 1000), quat = rpyToQuat(v.slice(3).map(a => a / DEG));
  if (poseMode === 'rel') {
    const p = st && st.ee && st.ee.pose;
    if (!p || !p.every(fin)) { flash('warning', 'No end effector pose yet.'); return; }
    xyz = xyz.map((d, i) => p[i] + d);
    quat = quatMul(quat, p.slice(3)); // offset applied in the arm_mount frame
  }
  goal(e.currentTarget, { kind: 'pose', pose: { xyz, quat_xyzw: quat }, hold: $('poseHold').value });
};
$('goalCancel').onclick = () => send({ t: 'cancel_goal' });

// Quaternions are [x, y, z, w]; rpy is fixed-axis X, Y, Z (ROS convention).
function rpyToQuat([r, p, y]) {
  const cr = Math.cos(r / 2), sr = Math.sin(r / 2), cp = Math.cos(p / 2), sp = Math.sin(p / 2), cy = Math.cos(y / 2), sy = Math.sin(y / 2);
  return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy];
}
function quatToRpy([x, y, z, w]) {
  return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
    Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))),
    Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))];
}
function quatMul([ax, ay, az, aw], [bx, by, bz, bw]) {
  return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz];
}

// ---------------------------------------------------------------- hello
function setupFromHello() {
  const sel = $('mode');
  sel.innerHTML = '';
  (hello.modes || []).forEach(m => {
    const o = document.createElement('option');
    o.value = m;
    o.textContent = m === 'position' ? 'Position' : `Impedance, ${m}`;
    sel.appendChild(o);
  });
  const pr = $('presets');
  pr.innerHTML = '';
  (hello.presets || []).forEach(name => {
    const b = document.createElement('button');
    b.className = 'ax-btn';
    b.dataset.cmd = '';
    b.textContent = `Go to ${name}`;
    b.onclick = () => goal(b, { kind: 'preset', name });
    pr.appendChild(b);
  });
  view.load(hello.urdf || '');
  renderAll();
}

// ---------------------------------------------------------------- rendering
const fmt = (v, d) => (v == null || !fin(v) ? '—' : v.toFixed(d));
const mul = (v, k) => (v == null ? null : v * k); // the node sends null for a non-finite value
const cell = (label, v, unit) => `<div><span class="ax-label">${label}</span><b>${v}<small>${unit}</small></b></div>`;
const jointRows = $('jointRows');
for (let i = 0; i < 7; i++) jointRows.insertAdjacentHTML('beforeend', `<tr><td>J${i + 1}</td><td class="num">—</td><td class="num">—</td><td class="num">—</td></tr>`);

function status(el, cls, text) {
  const c = 'ax-status ' + cls;
  if (el.className !== c) el.className = c;
  if (el.textContent !== text) el.textContent = text;
}

function renderTiles() {
  const s = st;
  [...jointRows.rows].forEach((tr, i) => {
    const vals = [s && s.q && mul(s.q[i], DEG), s && s.qd && mul(s.qd[i], DEG), s && s.tau && s.tau[i]];
    [1, 2, 3].forEach(c => { tr.cells[c].textContent = fmt(vals[c - 1], c === 3 ? 2 : 1); });
    jointNames[i].querySelector('small').textContent = `${fmt(vals[0], 1)}°`;
  });
  const p = s && s.ee && s.ee.pose, w = s && s.ee && s.ee.wrench;
  const rpy = p && p.every(fin) ? quatToRpy(p.slice(3)).map(a => a * DEG) : [null, null, null];
  $('eePose').innerHTML = cell('X', fmt(p && mul(p[0], 1000), 1), 'mm') + cell('Y', fmt(p && mul(p[1], 1000), 1), 'mm') + cell('Z', fmt(p && mul(p[2], 1000), 1), 'mm') +
    cell('Roll', fmt(rpy[0], 1), '°') + cell('Pitch', fmt(rpy[1], 1), '°') + cell('Yaw', fmt(rpy[2], 1), '°');
  $('eeWrench').innerHTML = cell('Fx', fmt(w && w[0], 2), 'N') + cell('Fy', fmt(w && w[1], 2), 'N') + cell('Fz', fmt(w && w[2], 2), 'N') +
    cell('Tx', fmt(w && w[3], 2), 'N·m') + cell('Ty', fmt(w && w[4], 2), 'N·m') + cell('Tz', fmt(w && w[5], 2), 'N·m');
  const g = s && s.gripper;
  setValue($('gripVal'), g && g.present ? g.position * 100 : null, 0);
  $('gripSub').textContent = !g ? 'no data on /gripper_state' : g.present ? `effort ${fmt(g.effort, 2)}` : 'no gripper reported';
  setValue($('scaleVal'), s && s.speed_scale != null ? s.speed_scale * 100 : null, 0);
  if (s && s.speed_scale != null && !scaleTarget.dataset.touched && document.activeElement !== scaleTarget) {
    scaleTarget.value = Math.round(s.speed_scale * 100);
    $('scaleTargetVal').textContent = `${scaleTarget.value} %`;
  }
}

// axSet tweens and flashes; only call it when the shown value really changes.
function setValue(el, v, digits) {
  const text = v == null ? '—' : v.toFixed(digits);
  if (el.dataset.shown === text) return;
  el.dataset.shown = text;
  if (v == null) { el.firstChild.textContent = '—'; return; }
  axSet(el, v, { digits });
}

function ownerText(c) {
  if (!c || !c.owned) return ['Nobody', ''];
  if (c.ours) return st.role === 'controller' ? ['This page', 'good'] : ['Panel, another browser', 'warning'];
  return [c.owner || 'unknown', 'warning'];
}

function renderHeader() {
  const fresh = st && performance.now() - stateAt < STALE_MS;
  status($('live'), !connected() ? '' : fresh ? 'live' : 'warning', !connected() ? 'No data' : fresh ? 'Live' : 'Stale');
  const c = st && st.control;
  $('arbitration').hidden = !(c && !c.arbitration);
  const [who, cls] = ownerText(c);
  status($('owner'), c ? cls : '', c ? who : 'Unknown');
  $('ownerVal').textContent = c ? who : '—';
  const j = st && st.jog;
  $('jogVal').textContent = !j ? '—' : j.active ? 'Streaming' : 'Idle';
  $('jogSub').textContent = !j ? 'no data' : `${j.active ? j.controller + ' · ' : ''}${j.mode} · ${Math.round(j.frac * 100)} %`;
  $('ownerSub').textContent = c ? (c.owned ? `${c.owner} · generation ${c.generation}` : `generation ${c.generation}`) : 'no data';

  const vo = viewOnly(), ours = c && c.ours && !vo;
  $('takeBtn').hidden = !!(ours || vo);
  $('takeBtn').disabled = !connected() || !has('arm');
  $('takeoverBtn').hidden = !vo;
  $('takeoverBtn').disabled = !connected();
  $('releaseBtn').hidden = !ours;

  const e = st && st.estop, armStop = c && c.estopped;
  const es = $('estopState');
  if (e && e.state === 'engaged') status(es, 'critical', 'Panel e-stop engaged');
  else if (e && e.state === 'releasing') status(es, 'warning', e.clearer ? 'Releasing, waiting for the MIB' : 'Releasing e-stop');
  else if (armStop) status(es, 'critical', 'Arm e-stopped');
  es.hidden = !(e && (e.state === 'engaged' || e.state === 'releasing')) && !armStop;
  $('estopReleaseBtn').hidden = es.hidden;
  $('estopReleaseBtn').disabled = !connected() || (e && e.state === 'releasing');
}

function renderFeatures() {
  const shown = new Map(); // panel -> texts already shown there: one line per reason
  document.querySelectorAll('[data-need]').forEach(el => {
    let why = el.previousElementSibling;
    if (!why || !why.classList.contains('feature-why')) {
      why = document.createElement('p');
      why.className = 'why feature-why';
      el.before(why);
    }
    let text = '';
    if (!connected()) text = linkUp ? 'Waiting for the panel node.' : 'Not connected to the panel node.';
    else {
      const miss = el.dataset.need.split(' ').find(f => !has(f));
      if (miss) text = (features[miss] && features[miss].why) || `${miss} is not available.`;
    }
    const panel = el.closest('.ax-panel');
    if (!shown.has(panel)) shown.set(panel, new Set());
    why.textContent = text;
    why.hidden = !text || shown.get(panel).has(text);
    shown.get(panel).add(text);
    el.hidden = !!text;
  });
  const cm = features.collision_model;
  $('curoboToggle').hidden = !has('collision_model');
  $('curoboWhy').hidden = !connected() || has('collision_model');
  $('curoboWhy').textContent = cm && cm.why ? cm.why : '';
}

function renderControls() {
  const ok = canCommand();
  document.querySelectorAll('[data-cmd]').forEach(el => {
    if (el.getAttribute('aria-busy')) return;
    const jog = el.classList.contains('jog');
    const d = !ok || (jog && !jogAllowed());
    if (el.disabled !== d) el.disabled = d;
  });
  $('scaleSet').disabled = !connected() || !has('arm') || !!$('scaleSet').getAttribute('aria-busy');
  $('jogWhy').hidden = !viewOnly() && !estopped() && !goalActive();
  $('jogWhy').textContent = viewOnly() ? 'View only: another browser has control. Use Take over to command the arm.'
    : estopped() ? 'The panel e-stop is engaged. Release it to jog.'
    : goalActive() ? 'A planned move is running. Jog is off until it ends.' : '';
  const g = st && st.gripper;
  $('gripWhy').hidden = !!(g && g.present);
  $('gripWhy').textContent = !g ? 'No data on /gripper_state.' : 'The arm node reports no gripper.';
  $('gripCtl').hidden = !(g && g.present);
  if (st && st.jog) {
    if (document.activeElement !== jogSpeed) {
      jogSpeed.value = Math.round(st.jog.frac * 100);
      $('jogSpeedVal').textContent = `${jogSpeed.value} %`;
    }
    const mode = $('mode');
    if (document.activeElement !== mode && mode.value !== st.jog.mode) mode.value = st.jog.mode;
  }
  const caps = hello && hello.caps, f = jogSpeed.value / 100;
  $('jogCaps').textContent = caps ? `${(caps.lin * f).toFixed(3)} m/s · ${(caps.ang * f).toFixed(2)} rad/s · ${(caps.joint * f).toFixed(2)} rad/s per joint` : '';
  const cp = $('contactProfile');
  if (st && st.contact && st.contact.profile && document.activeElement !== cp) cp.value = st.contact.profile;
}

function renderFaults() {
  const lvl = l => LEVELS[l] || ['Unknown', ''];
  const link = st && st.link, ct = st && st.contact;
  status($('linkDiag'), link ? lvl(link.level)[1] : '', link ? `${lvl(link.level)[0]}: ${link.message}` : 'Unknown');
  status($('contactDiag'), ct ? lvl(ct.level)[1] : '', ct ? `${lvl(ct.level)[0]}: ${ct.profile || 'no profile'}, ${ct.message}` : 'Unknown');
}

function renderGoal() {
  const g = st && st.goal;
  const active = goalActive();
  $('goalCancel').disabled = !active || !connected();
  if (!g) {
    status($('goalStatus'), '', 'None yet');
    $('goalBar').style.width = '0';
    $('goalText').textContent = 'Pick a preset or a target above.';
    return;
  }
  const word = String(g.status || g.phase || '').toLowerCase();
  const cls = active ? 'live' : /succe|done/.test(word) ? 'good' : /cancel/.test(word) ? 'warning' : 'critical';
  status($('goalStatus'), cls, `${g.kind}: ${g.phase}${g.status ? `, ${g.status}` : ''}`);
  $('goalBar').style.width = `${Math.round(Math.max(0, Math.min(1, g.fraction || 0)) * 100)}%`;
  $('goalText').textContent = g.text || '';
}

function renderAll() {
  renderHeader();
  renderFeatures();
  renderControls();
  renderTiles();
  renderFaults();
  renderGoal();
}

// ---------------------------------------------------------------- tables and events
function renderDiag(items) {
  const rows = [...items].sort((a, b) => String(a.name).localeCompare(String(b.name)));
  $('diagRows').innerHTML = '';
  rows.forEach(r => {
    const [word, cls] = LEVELS[r.level] || ['Unknown', ''];
    const tr = document.createElement('tr');
    tr.innerHTML = '<td></td><td><span></span></td><td></td>';
    tr.cells[0].textContent = r.name;
    tr.cells[1].firstChild.className = 'ax-status ' + cls;
    tr.cells[1].firstChild.textContent = word;
    tr.cells[2].textContent = r.message;
    $('diagRows').appendChild(tr);
  });
  $('diagWhy').hidden = rows.length > 0;
}

const stamp = () => { const d = new Date(); return d.toTimeString().slice(0, 8) + '.' + String(d.getMilliseconds()).padStart(3, '0'); };
const EV_CLS = { info: '', warn: 'warning', error: 'critical' };
function addEvent(level, text) {
  const tr = document.createElement('tr');
  tr.innerHTML = '<td class="time"></td><td><span></span></td><td></td>';
  tr.cells[0].textContent = stamp();
  tr.cells[1].firstChild.className = 'ax-status ' + (EV_CLS[level] ?? '');
  tr.cells[1].firstChild.textContent = level === 'warn' ? 'Warning' : level === 'error' ? 'Error' : 'Info';
  tr.cells[2].textContent = text;
  const body = $('eventRows');
  body.prepend(tr);
  while (body.rows.length > 40) body.deleteRow(-1);
  $('eventWhy').hidden = true;
  flash(EV_CLS[level] ?? '', text);
}

let noticeTimer;
function flash(cls, text) {
  const n = $('notice');
  n.innerHTML = '<span></span>';
  n.firstChild.className = 'ax-status ' + cls;
  n.firstChild.textContent = text;
  n.hidden = false;
  clearTimeout(noticeTimer);
  noticeTimer = setTimeout(() => { n.hidden = true; }, cls === 'critical' ? 15000 : 8000);
}

// ---------------------------------------------------------------- charts
const N = 101; // 10 s at 10 Hz
const CHARTS = [
  { names: ['J1', 'J2', 'J3', 'J4'], pick: s => s.tau && s.tau.slice(0, 4), y: 'Joint torque, N·m', unit: 'N·m' },
  { names: ['J5', 'J6', 'J7'], pick: s => s.tau && s.tau.slice(4, 7), y: 'Joint torque, N·m', unit: 'N·m' },
  { names: ['Fx', 'Fy', 'Fz'], pick: s => s.ee && s.ee.wrench && s.ee.wrench.slice(0, 3), y: 'Force, N', unit: 'N' },
];
CHARTS.forEach((c, k) => {
  c.series = null;
  c.svg = $(`chart${k}`);
  c.svg.style.display = 'none';
  const lg = $(`lg${k}`);
  c.names.forEach((n, i) => { const e = document.createElement('span'); e.style.setProperty('--c', `var(--ax-s${i + 1})`); e.textContent = n; lg.appendChild(e); });
});

function sample() {
  if (!st || performance.now() - stateAt > STALE_MS) return;
  CHARTS.forEach(c => {
    const v = c.pick(st);
    if (!v || v.some(x => x == null)) return;
    if (!c.series) c.series = c.names.map((name, i) => ({ name, values: Array(N).fill(v[i]) }));
    c.series.forEach((s, i) => { s.values.shift(); s.values.push(v[i]); });
  });
}

function niceTicks(lo, hi) {
  if (!(hi - lo > 1e-9)) { lo -= 1; hi += 1; }
  const raw = (hi - lo) / 4, mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const step = [1, 2, 2.5, 5, 10].map(f => f * mag).find(s => s >= raw);
  const t = [];
  for (let x = Math.floor(lo / step) * step; x <= hi + step * 0.999; x += step) t.push(Number(x.toFixed(6)));
  return t;
}

function drawCharts() {
  if (document.visibilityState === 'hidden') return;
  CHARTS.forEach((c, k) => {
    $(`chartWhy${k}`).hidden = !!c.series;
    if (!c.series) return;
    c.svg.style.display = '';
    const all = c.series.flatMap(s => s.values);
    const width = Math.max(280, Math.round(c.svg.parentElement.clientWidth - 36));
    axLine(c.svg, { series: c.series, yTicks: niceTicks(Math.min(...all), Math.max(...all)), unit: c.unit, width, height: 230,
      x: i => (i === N - 1 ? 'now' : `-${((N - 1 - i) / 10).toFixed(0)}`), xTicks: [0, 20, 40, 60, 80, 100],
      xLabel: 'Time before now, s', yLabel: c.y });
  });
}

// ---------------------------------------------------------------- 3D
const view = createView($('view'), {
  onPick: k => focusJoint(k),
  onStatus: text => { $('viewEmpty').textContent = text; $('viewEmpty').hidden = !text; },
});
$('showCollision').onchange = e => view.showCollision(e.target.checked);
$('showCurobo').onchange = e => view.showCurobo(e.target.checked);

// ---------------------------------------------------------------- timers
setInterval(() => {
  if (linkUp && performance.now() - stateAt > DEAD_MS) { flash('warning', 'No data from the panel node for 3 s. Reconnecting.'); lost(); return; }
  renderAll();
}, 100);
setInterval(sample, 100);
setInterval(drawCharts, 250); // charts redraw at 4 Hz
document.fonts.ready.then(drawCharts);
renderAll();
connect();
