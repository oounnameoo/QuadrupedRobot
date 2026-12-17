// Rumi dashboard: status, control, calibration, motor IDs and URDF for 12 Dynamixel MX-64 on USB-RS485.
const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const DEG = 180 / Math.PI;
const LEGS = ['FL', 'FR', 'BL', 'BR'];
const PARTS = ['hip', 'thigh', 'calf'];
const LEG_TITLE = { FL: 'Front left', FR: 'Front right', BL: 'Back left', BR: 'Back right' };
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const num = (v) => v !== null && v !== undefined && Number.isFinite(v);
const f = (v, d = 1, plus = false) => (num(v) ? (plus && v >= 0 ? '+' : '') + v.toFixed(d) : '–');
const deg = (rad, d = 1, plus = true) => (num(rad) ? f(rad * DEG, d, plus) : '–');

let info = null, state = null, viewer = null, selected = null, activeTab = 'status';
let renderQueued = false, lastLogSeq = 0, connecting = false;
const dragging = new Set();
const refs = { status: {}, calib: {}, sliders: {}, cards: {} };

// ------------------------------------------------------------------ helpers
async function api(cmd, body = {}, { quiet = false } = {}) {
  const r = await fetch('/api/' + cmd, { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Rumi': '1' },
    body: JSON.stringify(body) });
  const j = await r.json();
  if (!j.ok) {
    if (!quiet) toast(j.error, 'err', 9000);
    throw new Error(j.error);
  }
  return j.result;
}
function toast(msg, kind = 'ok', ms = 3500) {
  const el = document.createElement('div');
  el.className = 'toast ' + kind;
  el.textContent = msg;
  $('#toasts').appendChild(el);
  setTimeout(() => el.remove(), ms);
}
function throttle(fn, ms) {
  let last = 0, timer = null, args = null;
  return (...a) => {
    args = a;
    const now = Date.now();
    if (now - last >= ms) { last = now; fn(...args); }
    else if (!timer) timer = setTimeout(() => { timer = null; last = Date.now(); fn(...args); }, ms - (now - last));
  };
}
// Replace innerHTML only when it changes: the UI re-renders 10x per second and a button that is
// recreated between mouse-down and mouse-up never receives its click.
function setHTML(el, html) {
  if (el._html === html) return false;
  el._html = html;
  el.innerHTML = html;
  return true;
}
const joint = (name) => state && state.joints.find((j) => j.name === name);
const jinfo = (name) => info.joints.find((j) => j.name === name);
const connected = () => !!(state && state.connection.connected);
function guard(fn) { return (...a) => Promise.resolve(fn(...a)).catch(() => {}); }
// Setting inputs show the server's value, except while the user is editing them (until Apply).
function editable(...ids) { for (const id of ids) for (const ev of ['input', 'change']) $(id).addEventListener(ev, () => { $(id).dataset.dirty = '1'; }); }
function showSetting(id, value) { const el = $(id); if (el.dataset.dirty !== '1' && document.activeElement !== el) el.value = value; }
function applied(...ids) { for (const id of ids) delete $(id).dataset.dirty; }

// ------------------------------------------------------------------ build static UI
function buildStatus() {
  const tb = $('#statusTable tbody');
  for (const leg of LEGS) {
    tb.insertAdjacentHTML('beforeend', `<tr class="leg"><td colspan="13">${LEG_TITLE[leg].toUpperCase()}</td></tr>`);
    for (const p of PARTS) {
      const name = `${leg}_${p}_joint`;
      const tr = document.createElement('tr');
      tr.className = 'j';
      tr.innerHTML = `<td><span class="dot"></span>${p}</td><td class="num mono">${jinfo(name).id}</td><td class="tq"></td>
        <td class="num q"></td><td class="num cmd"></td><td class="num raw mono"></td><td class="num dq"></td><td class="num eff"></td><td class="num effort"></td>
        <td class="num v"></td><td class="num temp"></td><td class="mode muted"></td><td class="errs"></td>`;
      tr.onclick = () => selectJoint(name);
      tb.appendChild(tr);
      refs.status[name] = tr;
    }
  }
}

function slider(container, { key, label, min, max, step, value, unit = '', onInput }) {
  const row = document.createElement('div');
  row.className = 'slider';
  row.innerHTML = `<span class="name">${esc(label)}</span><input type="range" min="${min}" max="${max}" step="${step}" value="${value}"><span class="val"></span>`;
  const input = $('input', row), val = $('.val', row);
  const show = () => { val.textContent = (+input.value).toFixed(step < 1 ? 1 : 0) + unit; };
  input.addEventListener('pointerdown', () => dragging.add(key));
  input.addEventListener('pointerup', () => dragging.delete(key));
  input.addEventListener('change', () => dragging.delete(key));
  input.addEventListener('input', () => { show(); onInput && onInput(+input.value); });
  show();
  container.appendChild(row);
  return { row, input, show };
}

function buildControl() {
  const pb = $('#poseButtons');
  for (const name of Object.keys(info.poses)) {
    const b = document.createElement('button');
    b.textContent = name;
    b.onclick = guard(() => api('pose', { name, duration: +$('#poseTime').value }));
    pb.appendChild(b);
  }
  $('#poseTime').oninput = () => { $('#poseTimeVal').textContent = (+$('#poseTime').value).toFixed(1) + ' s'; };

  const sh = info.stand_height * 100;
  const body = {};
  const bodyArgs = () => ({ ...Object.fromEntries(Object.entries(body).map(([k, s]) => [k, +s.input.value])), duration: 0.35 });
  const sendBody = throttle(() => api('body', bodyArgs(), { quiet: true }).catch((e) => toast(e.message, 'warn')), 250);
  const bodyDefs = [['height_cm', 'Height', sh - 12, sh + 3, 0.5, sh, ' cm'], ['x_cm', 'Forward', -5, 5, 0.5, 0, ' cm'],
    ['y_cm', 'Sideways', -5, 5, 0.5, 0, ' cm'], ['roll', 'Roll', -15, 15, 1, 0, '°'], ['pitch', 'Pitch', -15, 15, 1, 0, '°'],
    ['yaw', 'Yaw', -15, 15, 1, 0, '°']];
  for (const [k, label, min, max, step, value, unit] of bodyDefs) {
    body[k] = slider($('#bodySliders'), { key: 'body_' + k, label, min, max, step, value, unit, onInput: () => sendBody() });
  }
  $('#bodyReset').onclick = guard(async () => {
    for (const [k, , , , , value] of bodyDefs) { body[k].input.value = value; body[k].show(); }
    await api('pose', { name: 'stand', duration: 1.0 });
  });

  const gait = {};
  const gaitArgs = () => Object.fromEntries(Object.entries(gait).map(([k, s]) => [k, +s.input.value]));
  const sendGait = throttle(() => {
    if (state && state.motion && state.motion.kind === 'gait') api('gait_set', gaitArgs(), { quiet: true }).catch(() => {});
  }, 150);
  for (const [k, label, min, max, step, value, unit] of [['vx_cm', 'Forward', -15, 15, 1, 0, ' cm/s'],
    ['vy_cm', 'Sideways', -8, 8, 1, 0, ' cm/s'], ['wz_deg', 'Turn', -30, 30, 2, 0, ' °/s'],
    ['period', 'Period', 0.3, 1.0, 0.05, 0.5, ' s'], ['step_cm', 'Step height', 1, 6, 0.5, 4, ' cm']]) {
    gait[k] = slider($('#gaitSliders'), { key: 'gait_' + k, label, min, max, step, value, unit, onInput: sendGait });
  }
  $('#gaitStart').onclick = guard(() => api('gait_start', gaitArgs()));
  $('#gaitStop').onclick = guard(() => api('gait_stop'));

  const js = $('#jointSliders');
  for (const leg of LEGS) {
    const box = document.createElement('div');
    box.className = 'box';
    box.innerHTML = `<h4>${LEG_TITLE[leg]}</h4>`;
    for (const p of PARTS) {
      const name = `${leg}_${p}_joint`, ji = jinfo(name);
      const send = throttle((v) => api('targets', { deg: { [name]: v } }, { quiet: true }).catch((e) => toast(e.message, 'warn')), 60);
      refs.sliders[name] = slider(box, { key: name, label: `${p} · ${ji.id}`, min: (ji.lower * DEG).toFixed(1),
        max: (ji.upper * DEG).toFixed(1), step: 0.5, value: 0, unit: '°', onInput: send });
    }
    js.appendChild(box);
  }
  editable('#maxSpeed', '#profileSpeed', '#faultAction', '#effortStop', '#effortTime', '#effortWarn');
  $('#saveSettings').onclick = guard(() => api('settings', { max_speed: +$('#maxSpeed').value,
    profile_speed: +$('#profileSpeed').value }).then(() => {
    applied('#maxSpeed', '#profileSpeed');
    toast('Settings applied (profile speed is used at the next torque on)');
  }));
  $('#saveProtection').onclick = guard(() => api('settings', { fault_action: $('#faultAction').value,
    effort_stop: +$('#effortStop').value, effort_time: +$('#effortTime').value, effort_warn: +$('#effortWarn').value })
    .then(() => { applied('#faultAction', '#effortStop', '#effortTime', '#effortWarn'); toast('Protection settings applied'); }));
  $('#lieDown').onclick = guard(() => api('lie_down').then(() => toast('Lying down, then torque off')));
}

function buildCalib() {
  const tb = $('#calTable tbody');
  for (const leg of LEGS) {
    tb.insertAdjacentHTML('beforeend', `<tr class="leg"><td colspan="9">${LEG_TITLE[leg].toUpperCase()}</td></tr>`);
    for (const p of PARTS) {
      const name = `${leg}_${p}_joint`, ji = jinfo(name);
      const tr = document.createElement('tr');
      tr.className = 'j';
      tr.innerHTML = `<td>${p}</td><td class="num mono">${ji.id}</td><td class="num q"></td><td class="num raw mono"></td>
        <td class="num zero mono"></td><td class="num dir"></td><td class="st"></td><td class="muted wrap">${esc(ji.positive)}</td>
        <td><button class="small cap">Capture</button> <button class="small test">Test +</button> <button class="small flip">Flip</button></td>`;
      tr.onclick = (e) => { if (e.target.tagName !== 'BUTTON') selectJoint(name); };
      $('.cap', tr).onclick = guard(() => api('calib_capture', { joints: [name] }));
      $('.test', tr).onclick = guard(() => { selectJoint(name); return api('calib_dir_test', { joint: name }); });
      $('.flip', tr).onclick = guard(() => api('calib_set', { joint: name, direction: -(joint(name)?.cal.direction || 1) }));
      tb.appendChild(tr);
      refs.calib[name] = tr;
    }
  }
  $('#calTorqueOff').onclick = guard(() => api('torque', { on: false }));
  $('#captureAll').onclick = guard(async () => {
    if (!confirm('Capture the zero of all 12 joints? The robot must be in the zero pose (match the ghost).')) return;
    const changes = await api('calib_capture', {});
    const big = changes.filter((c) => Math.abs(((c.new - c.old + 540) % 360) - 180) > 3);
    toast(`Captured 12 zeros${big.length ? `; changed more than 3°: ${big.map((c) => c.joint).join(', ')}` : ''}. Save to keep them.`);
  });
  $('#calSave').onclick = guard(async () => { await api('calib_save'); toast('Saved joint_mapping.json (old file in URDF/calib_backups)'); });
  $('#calReload').onclick = guard(() => api('calib_reload'));
  $('#simPlace').onclick = guard(() => api('sim_hand_pose', { pose: 'zero' }));
}

function buildMotors() {
  const m = $('#idmap');
  m.innerHTML = '<div></div>' + PARTS.map((p) => `<div class="hdr">${p}</div>`).join('');
  for (const leg of LEGS) {
    m.insertAdjacentHTML('beforeend', `<div class="leg">${LEG_TITLE[leg]}<br><span class="mono">${leg}</span></div>`);
    for (const p of PARTS) {
      const name = `${leg}_${p}_joint`;
      const card = document.createElement('div');
      card.className = 'mcard';
      card.innerHTML = `<div class="row" style="justify-content:space-between"><span class="id">${jinfo(name).id}</span>
        <span><button class="small info" title="EEPROM / control table">info</button> <button class="small rb" title="Reboot (clears hardware errors)">reboot</button></span></div>
        <div class="sub st"></div><div class="sub md"></div>`;
      card.onclick = (e) => {
        if (e.target.tagName === 'BUTTON') return;
        selectJoint(name);
        if (connected()) api('led', { id: jinfo(name).id, seconds: 3 }).then(() => toast(`LED of ID ${jinfo(name).id} (${name}) is on for 3 s`)).catch(() => {});
      };
      $('.info', card).onclick = guard(async () => {
        const r = await api('motor_info', { id: jinfo(name).id });
        $('#infoText').textContent = `${name} · ID ${r.id}\n` + Object.entries(r).map(([k, v]) => `${k.padEnd(22)} ${JSON.stringify(v)}`).join('\n');
        $('#infoDialog').showModal();
      });
      $('.rb', card).onclick = guard(() => api('reboot', { id: jinfo(name).id }).then(() => toast(`ID ${jinfo(name).id} rebooted`)));
      m.appendChild(card);
      refs.cards[name] = card;
    }
  }
  const bauds = [[57600, true], [1000000, true], [115200], [2000000], [3000000], [4000000], [9600], [500000]];
  $('#scanBauds').innerHTML = bauds.map(([b, on]) => `<label class="chk"><input type="checkbox" class="scanBaud" value="${b}" ${on ? 'checked' : ''}> ${b >= 1e6 ? b / 1e6 + 'M' : b}</label>`).join('');
  $('#scanBtn').onclick = guard(async () => {
    const protocols = $$('.scanProto:checked').map((c) => +c.value);
    const bs = $$('.scanBaud:checked').map((c) => +c.value);
    toast('Scanning…', 'ok', 2000);
    const r = await api('scan', { protocols, bauds: bs, max_id: +$('#scanMax').value });
    toast(`Scan found ${r.length} motor(s)`);
  });
  $('#setIdBtn').onclick = guard(async () => {
    const o = +$('#oldId').value, n = +$('#newId').value;
    if (!confirm(`Change motor ID ${o} to ${n}? (EEPROM write)`)) return;
    await api('set_id', { old: o, new: n });
    toast(`ID ${o} → ${n}`);
  });
  $('#assignJoint').innerHTML = info.joints.map((j) => `<option value="${j.name}">${j.name} → ID ${j.id}</option>`).join('');
  $('#assignFind').onclick = guard(assignFind);
  $('#setBaudBtn').onclick = guard(async () => {
    const b = +$('#newBaud').value;
    if (!confirm(`Set every online motor to ${b} bps and switch the bus? (EEPROM write)`)) return;
    const r = await api('set_baud', { baud: b });
    toast(`${r.ok.length} motor(s) answer at ${b} bps${r.missing.length ? '; missing ' + r.missing.join(', ') : ''}`, r.missing.length ? 'warn' : 'ok');
  });
  $('#setupBtn').onclick = guard(setupMotors);
}

async function setupMotors() {
  if (!confirm('Write EEPROM of every online motor: extended position (multi-turn) mode and the return delay. Torque goes off. Continue?')) return;
  const ids = await api('setup_motors', { multi_turn: true, return_delay_us: +$('#retDelay').value });
  toast(`Configured IDs ${ids.join(', ')}`);
}

async function assignFind() {
  const name = $('#assignJoint').value, target = jinfo(name).id;
  const out = $('#assignInfo');
  out.textContent = 'Searching all IDs (Protocol 2.0 and 1.0, 57600 and 1 Mbps). Protocol 1.0 pings each ID: up to ~30 s…';
  const bauds = [...new Set([57600, 1000000, state.connection.baud].filter(Boolean))];
  let found;
  try { found = await api('scan', { protocols: [2, 1], bauds, max_id: 252 }); }
  catch (e) { out.textContent = 'Search failed: ' + e.message; return; }
  const uniq = [...new Map(found.map((m) => [`${m.protocol}/${m.baud}/${m.id}`, m])).values()];
  if (uniq.length !== 1) {
    out.innerHTML = uniq.length ? `<span class="warn">Found ${uniq.length} motors. Connect only the new motor and try again.</span>`
      : '<span class="warn">No motor found. Check power and the RS-485 wiring.</span>';
    return;
  }
  const m = uniq[0];
  out.innerHTML = `Found ID <b>${m.id}</b> (${esc(m.model_name)}, Protocol ${m.protocol}.0, ${m.baud} bps). `;
  const b = document.createElement('button');
  b.className = 'warn small';
  b.textContent = `Make it ID ${target} (${name})`;
  b.onclick = guard(async () => {
    await api('assign_motor', { joint: name, protocol: m.protocol, baud: m.baud, old_id: m.id });
    out.innerHTML = `<span class="ok">Done: ${esc(name)} is ID ${target} at ${state.connection.baud} bps.</span>`;
  });
  out.appendChild(b);
}

function buildUrdf() {
  $('#urdfName').textContent = info.urdf_file;
  const links = info.links.length, joints = info.joints.length;
  $('#urdfTiles').innerHTML = [[info.robot, 'robot'], [info.urdf_file, 'file'], [links, 'links'], [joints + ' actuated', 'joints'],
    [info.total_mass.toFixed(3) + ' kg', 'total mass'], [(info.stand_height * 100).toFixed(1) + ' cm', 'stand height (hip axis)']]
    .map(([v, k]) => `<div class="tile"><div class="v" style="font-size:14px">${esc(v)}</div><div class="k">${k}</div></div>`).join('');
  $('#urdfTree').textContent = info.tree.join('\n');
  $('#urdfJoints').innerHTML = `<thead><tr><th>Joint</th><th class="num">ID</th><th>Parent → child</th><th>Axis</th><th>Origin xyz (m)</th>
    <th>rpy (rad)</th><th class="num">Lower°</th><th class="num">Upper°</th><th class="num">Effort</th><th class="num">Vel</th><th>+ direction</th></tr></thead><tbody>` +
    info.joints.map((j) => `<tr><td>${j.name}</td><td class="num mono">${j.id}</td><td>${j.parent} → ${j.child}</td>
      <td class="mono">${j.axis.map((a) => f(a, 0, true)).join(' ')}</td><td class="mono">${j.xyz.map((a) => f(a, 4)).join(' ')}</td>
      <td class="mono">${j.rpy.map((a) => f(a, 3)).join(' ')}</td><td class="num">${deg(j.lower)}</td><td class="num">${deg(j.upper)}</td>
      <td class="num">${f(j.effort)}</td><td class="num">${f(j.velocity)}</td><td class="muted">${esc(j.positive)}</td></tr>`).join('') + '</tbody>';
  $('#urdfLinks').innerHTML = `<thead><tr><th>Link</th><th class="num">Mass kg</th><th>COM (m)</th><th>Visual meshes</th></tr></thead><tbody>` +
    info.links.map((l) => `<tr><td>${l.name}</td><td class="num">${l.mass.toFixed(3)}</td><td class="mono">${l.com.map((a) => f(a, 4)).join(' ')}</td>
      <td class="muted">${l.meshes.map((m) => esc(m.split('/').pop())).join(', ')}</td></tr>`).join('') + '</tbody>';
  const calf = (r, a, b) => `${f(Math.abs(r.torque[a + '_calf_joint']), 2)} / ${f(Math.abs(r.torque[b + '_calf_joint']), 2)}`;
  $('#urdfLoads').innerHTML = `<thead><tr><th>Pose</th><th class="num">Centre of mass mm</th><th class="num">Front calves N·m</th>
    <th class="num">Back calves N·m</th><th class="num">Foot load front / back N</th><th>Largest joint torque</th></tr></thead><tbody>` +
    (info.loads || []).map((r) => `<tr><td>${esc(r.pose)}</td><td class="num">${f(r.com_offset_mm, 0, true)}</td>
      <td class="num">${calf(r, 'FL', 'FR')}</td><td class="num ${r.pose === 'stand (original)' ? 'warn' : ''}">${calf(r, 'BL', 'BR')}</td>
      <td class="num">${f((r.force.FL + r.force.FR) / 2, 1)} / ${f((r.force.BL + r.force.BR) / 2, 1)}</td>
      <td>${esc(r.max_joint.replace('_joint', ''))} ${f(r.max_torque, 2)} N·m</td></tr>`).join('') + '</tbody>';
}

// ------------------------------------------------------------------ connection
async function refreshPorts() {
  const { ports } = await (await fetch('/api/ports')).json();
  const sel = $('#port');
  const keep = sel.value || localStorage.getItem('rumi.port');
  sel.innerHTML = ports.length ? ports.map((p) => `<option value="${esc(p.device)}">${esc(p.device)} · ${esc(p.adapter || p.description)}${
    p.latency_ms > 2 ? ` · latency ${p.latency_ms} ms!` : ''}</option>`).join('') : '<option value="">no serial port found</option>';
  if (keep && ports.some((p) => p.device === keep)) sel.value = keep;
}

async function toggleConnect() {
  if (connected()) return api('disconnect');
  const body = { port: $('#port').value, baud: $('#baud').value, protocol: $('#protocol').value, sim: $('#sim').checked };
  if (body.sim) body.sim_options = { protocol: +(body.protocol || 2), baud: +(body.baud || 1000000), mode: 'single' };
  if (!body.sim && !body.port) { toast('No serial port selected', 'err'); return; }
  localStorage.setItem('rumi.port', body.port);
  connecting = true;
  render();
  try {
    const c = await api('connect', body);
    if (c.motors_found) toast(`Connected: ${c.port}, ${c.baud} bps, Protocol ${c.protocol}.0, ${c.motors_found}/12 motors`);
    else toast(`${c.port} is open, but no motor answered. Check the 12 V supply and the RS-485 wiring, or search with Motors & IDs → Scan.`, 'warn', 10000);
  } finally { connecting = false; render(); }
}

// ------------------------------------------------------------------ selection
function selectJoint(name) {
  selected = name;
  if (viewer) viewer.select(name);
  render();
}

function renderSelInfo() {
  const box = $('#selinfo');
  const j = selected && joint(selected);
  if (!j) { box.style.display = 'none'; return; }
  const ji = jinfo(selected);
  box.style.display = 'block';
  setHTML(box, `<h3>${esc(selected)} <span class="muted">ID ${j.id}</span></h3><table>
    <tr><td class="muted">state</td><td>${j.online ? (j.torque ? '<span class="on">torque ON</span>' : '<span class="ok">online</span>') : '<span class="err">offline</span>'}${j.errors.length ? ' <span class="err">' + esc(j.errors.join(', ')) + '</span>' : ''}</td></tr>
    <tr><td class="muted">angle</td><td>${deg(j.q, 2)}° ${num(j.cmd) ? `(cmd ${deg(j.cmd, 1)}°)` : ''}</td></tr>
    <tr><td class="muted">raw</td><td class="mono">${j.raw ?? '–'}</td></tr>
    <tr><td class="muted">zero / dir</td><td class="mono">${j.cal.zero_deg.toFixed(2)}° / ${j.cal.direction > 0 ? '+1' : '−1'}</td></tr>
    <tr><td class="muted">range</td><td>${deg(j.range[0])}° … ${deg(j.range[1])}°</td></tr>
    <tr><td class="muted">motor</td><td>${esc(j.model || '–')} ${esc(j.mode || '')}</td></tr>
    <tr><td class="muted">+ move</td><td>${esc(ji.positive)}</td></tr></table>
    <div class="muted" style="font-size:11px;margin-top:4px">yellow arrow = joint axis (+ is counter-clockwise seen from its tip)</div>`);
}

// ------------------------------------------------------------------ render
function render() {
  if (renderQueued) return;
  renderQueued = true;
  requestAnimationFrame(() => { renderQueued = false; if (state) renderAll(); });
}

function renderAll() {
  const s = state, c = s.connection;
  // header
  $('#connChip').className = 'chip ' + (c.connected ? 'ok' : '');
  $('#connChip').textContent = c.connected ? `${c.port} · ${c.baud >= 1e6 ? c.baud / 1e6 + ' Mbps' : c.baud + ' bps'} · P${c.protocol}.0 · ${Math.round(s.hz)} Hz${c.sim ? ' · simulated' : ''}${c.echo ? ' · echo-cancel' : ''}` : 'not connected';
  $('#connectBtn').textContent = connecting ? 'Connecting…' : c.connected ? 'Disconnect' : 'Connect';
  $('#connectBtn').className = c.connected ? '' : 'primary';
  $('#connectBtn').disabled = connecting;
  $('#busy').textContent = s.busy || '';
  for (const id of ['#torqueOn', '#torqueOff']) $(id).disabled = !c.connected;
  $('#simPlace').style.display = c.sim ? '' : 'none';

  renderViewer();
  renderSelInfo();
  if (activeTab === 'status') renderStatus();
  if (activeTab === 'control') renderControl();
  if (activeTab === 'calib') renderCalib();
  if (activeTab === 'motors') renderMotors();
  renderAlerts();
}

function measuredPose() {
  const q = {};
  for (const j of state.joints) q[j.name] = num(j.q) ? j.q : 0;
  return q;
}

function renderViewer() {
  if (!viewer) return;
  const q = measuredPose();
  viewer.setPose(q);
  let ghost = null, what = 'command';
  const dt = state.calib.dir_test;
  if (activeTab === 'calib' && dt && dt.result === null) {
    ghost = { ...q, [dt.joint]: q[dt.joint] + 0.35 };
    what = `${dt.joint} +20°`;
  } else if (activeTab === 'calib' && $('#showRef').checked) {
    ghost = info.poses.zero;
    what = 'zero pose';
  } else if (state.joints.some((j) => j.torque && num(j.cmd))) {
    ghost = {};
    for (const j of state.joints) ghost[j.name] = num(j.cmd) ? j.cmd : q[j.name];
  }
  viewer.setGhost($('#optGhost').checked ? ghost : null);
  $('#ghostWhat').textContent = what;
  const labels = {};
  for (const j of state.joints) {
    const cls = !j.online || j.errors.length ? 'err' : j.torque ? 'on' : 'ok';
    labels[j.name] = { text: String(j.id), cls: state.connection.connected ? cls : '' };
  }
  viewer.setLabels(labels);
}

function renderStatus() {
  const js = state.joints;
  const online = js.filter((j) => j.online), temps = online.map((j) => j.temperature).filter(num), volts = online.map((j) => j.voltage).filter(num);
  const st = state.bus_stats, set = state.settings;
  const loads = online.filter((j) => j.torque && num(j.effort)).map((j) => j.effort);
  const loadCls = (e) => (e >= set.effort_stop ? 'err' : e >= set.effort_warn ? 'warn' : '');
  setHTML($('#tiles'), [[`${online.length}/12`, 'motors online', online.length === 12 ? 'ok' : online.length ? 'warn' : ''],
    [`${js.filter((j) => j.torque).length}/12`, 'torque on', ''], [temps.length ? Math.max(...temps) + ' °C' : '–', 'max temperature', temps.some((t) => t >= 65) ? 'warn' : ''],
    [volts.length ? Math.min(...volts).toFixed(1) + ' V' : '–', 'min supply', volts.some((v) => v < 10.8) ? 'warn' : ''],
    [loads.length ? Math.max(...loads).toFixed(0) + ' %' : '–', 'max load', loads.length ? loadCls(Math.max(...loads)) : ''],
    [state.connection.connected ? Math.round(state.hz) + ' Hz' : '–', 'control loop', state.hz && state.hz < 25 ? 'warn' : ''],
    [st ? (st.reads ? (100 * st.missed / st.reads).toFixed(1) + ' %' : '0 %') : '–', 'missed replies', st && st.missed / Math.max(1, st.reads) > 0.01 ? 'warn' : '']]
    .map(([v, k, cls]) => `<div class="tile"><div class="v ${cls}">${v}</div><div class="k">${k}</div></div>`).join(''));
  for (const j of js) {
    const tr = refs.status[j.name];
    tr.classList.toggle('sel', j.name === selected);
    $('.dot', tr).className = 'dot ' + (!j.online ? (state.connection.connected ? 'err' : '') : j.errors.length ? 'err' : j.torque ? 'on' : 'ok');
    setHTML($('.tq', tr), j.online ? (j.torque ? '<span class="badge on">ON</span>' : '<span class="badge">off</span>') : '<span class="muted">–</span>');
    $('.q', tr).textContent = deg(j.q, 2);
    $('.cmd', tr).textContent = deg(j.cmd, 1);
    $('.raw', tr).textContent = j.raw ?? '–';
    $('.dq', tr).textContent = f(j.dq, 2, true);
    $('.eff', tr).textContent = f(j.current_a, 2, true);
    $('.effort', tr).textContent = j.online && num(j.effort) ? j.effort.toFixed(0) : '–';
    $('.effort', tr).className = 'num effort ' + (j.torque && num(j.effort) ? loadCls(j.effort) : '');
    $('.v', tr).textContent = f(j.voltage, 1);
    $('.temp', tr).textContent = j.temperature ?? '–';
    $('.temp', tr).className = 'num temp ' + (j.temperature >= 65 ? 'warn' : '');
    $('.mode', tr).textContent = j.mode || '';
    setHTML($('.errs', tr), j.errors.map((e) => `<span class="badge err">${esc(e)}</span>`).join(' ') + (j.wrap_warning ? ' <span class="badge warn" title="' + esc(j.wrap_warning) + '">0/360 limit</span>' : ''));
  }
}

function renderControl() {
  for (const j of state.joints) {
    const s = refs.sliders[j.name];
    s.input.disabled = !j.torque;
    if (!dragging.has(j.name)) {
      const v = num(j.cmd) ? j.cmd : j.q;
      if (num(v)) { s.input.value = (v * DEG).toFixed(1); s.show(); }
    }
  }
  const m = state.motion;
  $('#gaitInfo').textContent = m && m.kind === 'gait' ? `running · v ${(m.vx * 100).toFixed(1)} cm/s · amp ${m.amp}${m.stopping ? ' · stopping' : ''}` : m ? `moving: ${m.name}` : '';
  const st = state.settings;
  showSetting('#maxSpeed', st.max_speed);
  showSetting('#profileSpeed', st.profile_speed);
  showSetting('#faultAction', st.fault_action);
  showSetting('#effortStop', st.effort_stop);
  showSetting('#effortTime', st.effort_time);
  showSetting('#effortWarn', st.effort_warn);
  $('#lieDown').disabled = !state.joints.some((j) => j.torque) || !!(m && m.release) || !info.poses.rest;
  const rep = state.report;
  setHTML($('#motionReport'), rep && rep.text ? `Last move: <b>${esc(rep.name)}</b>${rep.interrupted ? ' (interrupted)' : ''} · ${esc(rep.text)}` : '');
}

function renderCalib() {
  const dt = state.calib.dir_test;
  const banner = $('#dirBanner');
  if (dt) {
    const done = dt.result !== null;
    const txt = !done ? `Move <b>${esc(dt.joint)}</b> by hand in the <b>+</b> direction: ${esc(dt.hint)}. The ghost shows +20°.`
      : dt.result === 'timeout' ? `No movement of ${esc(dt.joint)} detected.`
        : `Direction of <b>${esc(dt.joint)}</b>: ${dt.result > 0 ? '+1' : '−1'}${dt.changed ? ' (changed, save to keep it)' : ' (unchanged)'}.`;
    const nudge = !done && state.connection.sim ? ' <button class="small" id="dirNudge">Sim: turn it +10° by hand</button>' : '';
    if (setHTML(banner, `<div class="callout ${done ? 'info' : ''}">${txt}${nudge} <button class="small" id="dirCancel">${done ? 'OK' : 'Cancel'}</button></div>`)) {
      $('#dirCancel').onclick = guard(() => api('calib_dir_cancel'));
      if (nudge) $('#dirNudge').onclick = guard(() => api('sim_hand_move', { joint: dt.joint, deg: 10 }));
    }
  } else setHTML(banner, '');
  const warns = state.joints.filter((j) => j.wrap_warning);
  const fresh = setHTML($('#wrapBox'), warns.length ? `<div class="callout err"><b>Motor 0/360° limit.</b> These joints use single-turn position mode and
    their range crosses the encoder's 0/360° point, so they cannot reach their full URDF range:<br>${warns.map((j) =>
      `• ${esc(j.name)} (ID ${j.id}): only ${deg(j.range[0])}° … ${deg(j.range[1])}°`).join('<br>')}<br>
    <button class="small warn" id="wrapFix" style="margin-top:5px">Switch all motors to extended position mode</button></div>` : '');
  if (fresh && warns.length) $('#wrapFix').onclick = guard(setupMotors);
  setHTML($('#calDirty'), state.calib.dirty ? '<span class="warn">Unsaved calibration changes.</span>' : 'Saved.');
  for (const j of state.joints) {
    const tr = refs.calib[j.name];
    tr.classList.toggle('sel', j.name === selected);
    $('.q', tr).textContent = deg(j.q, 2);
    $('.raw', tr).textContent = j.raw ?? '–';
    $('.zero', tr).textContent = j.cal.zero_deg.toFixed(2);
    $('.dir', tr).textContent = j.cal.direction > 0 ? '+1' : '−1';
    setHTML($('.st', tr), !j.online ? '<span class="badge err">offline</span>' : j.torque ? '<span class="badge on">torque on</span>'
      : j.cal.calibrated ? '<span class="badge">calibrated</span>' : '<span class="badge warn">not calibrated</span>');
    for (const b of $$('button', tr)) b.disabled = !j.online || j.torque;
  }
}

function renderMotors() {
  const c = state.connection;
  for (const j of state.joints) {
    const card = refs.cards[j.name];
    card.classList.toggle('sel', j.name === selected);
    card.classList.toggle('off', c.connected && !j.online);
    setHTML($('.st', card), `<span class="dot ${!c.connected ? '' : !j.online || j.errors.length ? 'err' : j.torque ? 'on' : 'ok'}"></span>${j.name.replace('_joint', '')} · ${
      !c.connected ? 'not connected' : j.online ? esc(j.model) + (j.errors.length ? ' · <span class="err">' + esc(j.errors.join(', ')) + '</span>' : '') : '<span class="err">not answering</span>'}`);
    $('.md', card).textContent = j.online ? `${j.mode} · ${j.baud ? (j.baud >= 1e6 ? j.baud / 1e6 + 'M' : j.baud) : '?'} · delay ${j.return_delay_us ?? '?'} µs` : '';
    $('.rb', card).style.display = c.protocol === 2 && j.online ? '' : 'none';
    $('.info', card).disabled = !j.online;
  }
  const nb = $('#newBaud');
  const opts = c.protocol === 1 ? [9600, 19200, 57600, 115200, 500000, 1000000, 2500000, 3000000] : [9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000];
  const key = opts.join(',');
  if (nb.dataset.key !== key) { nb.innerHTML = opts.map((b) => `<option>${b}</option>`).join(''); nb.value = 1000000; nb.dataset.key = key; }
  const sc = state.scan;
  const out = $('#scanResults');
  const sig = sc ? sc.t : 0;
  if (out.dataset.sig !== String(sig) && sc) {
    out.dataset.sig = String(sig);
    out.innerHTML = sc.results.length ? `<table class="t"><thead><tr><th>Protocol</th><th class="num">Baud</th><th class="num">ID</th><th>Model</th>
      <th class="num">FW</th><th>Joint (assign_motor.yaml)</th></tr></thead><tbody>${sc.results.map((r) => `<tr><td>${r.protocol}.0</td>
      <td class="num">${r.baud}</td><td class="num mono">${r.id}</td><td>${esc(r.model_name)}</td><td class="num">${r.firmware ?? '–'}</td>
      <td>${r.joint ? esc(r.joint) : '<span class="warn">not in assign_motor.yaml</span>'}</td></tr>`).join('')}</tbody></table>
      <p class="note">${sc.results.length} motor(s) in ${sc.seconds} s.</p>` : `<span class="warn">Nothing found in ${sc.seconds} s.</span>`;
  }
}

function renderAlerts() {
  const a = state.alerts;
  $('#clearErrors').style.display = state.joints.some((j) => j.alarm) ? '' : 'none';
  setHTML($('#alerts'), a.length ? a.map(([lvl, msg]) => `<div class="${lvl === 'error' ? 'err' : 'warn'}">${lvl === 'error' ? '⛔' : '⚠'} ${esc(msg)}</div>`).join('')
    : `<div class="muted">${state.connection.connected ? 'No alerts.' : 'Not connected. Choose the USB-RS485 port (or Simulate) and press Connect.'}</div>`);
  const log = $('#log');
  const atBottom = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
  const newest = state.log.length ? state.log[state.log.length - 1].seq : 0;
  if (newest < lastLogSeq) { log.innerHTML = ''; lastLogSeq = 0; }        // the server was restarted
  for (const e of state.log) {
    if (e.seq <= lastLogSeq) continue;
    lastLogSeq = e.seq;
    const d = document.createElement('div');
    d.className = e.level === 'error' ? 'err' : e.level === 'warn' ? 'warn' : '';
    d.innerHTML = `<span class="t">${new Date(e.t * 1000).toLocaleTimeString()}</span>${esc(e.msg)}`;
    log.appendChild(d);
  }
  while (log.children.length > 300) log.firstChild.remove();
  if (atBottom) log.scrollTop = log.scrollHeight;
}

// ------------------------------------------------------------------ boot
function serverLost() { $('#connChip').textContent = 'dashboard server not reachable'; $('#connChip').className = 'chip err'; }

function startStream() {
  if (new URLSearchParams(location.search).has('poll')) {   // ?poll: plain requests instead of a stream (proxies, tests)
    const tick = () => fetch('/api/state').then((r) => r.json()).then((s) => { state = s; render(); })
      .catch(serverLost).finally(() => setTimeout(tick, 250));
    tick();
    return;
  }
  const es = new EventSource('/api/stream');
  es.onmessage = (e) => { state = JSON.parse(e.data); render(); };
  es.onerror = serverLost;
}

async function initViewer() {
  try {
    const { createViewer } = await import('./viewer.js');
    viewer = await createViewer($('#viewer'), info.urdf_url, {
      footPoint: info.foot_point, onSelect: (name) => selectJoint(name),
      onLoaded: () => { $('#viewerMsg').remove(); render(); },
    });
    viewer.setPose(info.poses.zero);
    render();
  } catch (e) {
    console.error(e);
    $('#viewerMsg').innerHTML = `3-D view unavailable (${esc(e.message)}).<br>It loads three.js from cdn.jsdelivr.net, or from rumi_control/web/vendor/three/ for offline use (see README).
      Everything else works without it.`;
  }
}

function bindEvents() {
  $('#connectBtn').onclick = guard(toggleConnect);
  $('#refreshPorts').onclick = guard(refreshPorts);
  $('#torqueOn').onclick = guard(async () => { await api('torque', { on: true }); toast('Torque ON'); });
  $('#torqueOff').onclick = guard(async () => {
    if (state.joints.some((j) => j.torque) && !confirm('Torque OFF: the robot goes limp. Is it supported?')) return;
    await api('torque', { on: false });
  });
  $('#clearErrors').onclick = guard(async () => {
    const done = await api('clear_errors');
    toast(done.length ? `Cleared: ${done.map((n) => n.replace('_joint', '')).join(', ')}` : 'No motor reports an error');
  });
  $('#estop').onclick = () => api('estop').then(() => toast('EMERGENCY STOP: torque off', 'err')).catch(() => {});
  document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && connected()) $('#estop').click(); });
  for (const b of $$('#tabs button')) {
    b.onclick = () => {
      activeTab = b.dataset.tab;
      for (const x of $$('#tabs button')) x.classList.toggle('active', x === b);
      for (const t of $$('.tab')) t.classList.toggle('active', t.id === 'tab-' + activeTab);
      history.replaceState(null, '', '#' + activeTab);
      render();
    };
  }
  const first = $$('#tabs button').find((b) => b.dataset.tab === location.hash.slice(1));   // /#calib opens Calibrate
  if (first) first.click();
  $('#optLabels').onchange = () => viewer && viewer.showLabels($('#optLabels').checked);
  $('#optGhost').onchange = render;
  $('#showRef').onchange = render;
  $('#resetView').onclick = () => viewer && viewer.resetView();
}

async function init() {
  info = await (await fetch('/api/info')).json();
  buildStatus();
  buildControl();
  buildCalib();
  buildMotors();
  buildUrdf();
  bindEvents();
  await refreshPorts().catch(() => {});
  startStream();
  initViewer();
}
init();
