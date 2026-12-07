// Guided LeRobot calibration. The server (calibrator/server.py) runs LeRobot's own calibrate() steps; this page
// shows the live arm in Studio's 3D twin and turns LeRobot's two "press Enter" moments into buttons.
import { Robot3DViewer } from '/js/robot_3d.js';
import { JOINTS, DEG_PER_TICK, jointById } from '/js/joints.js';

const MIDDLE_TOLERANCE_DEG = 8;
const RANGE_COVERED_FRACTION = 0.7;   // of the joint's previous Min/Max_Position_Limit span
const TICKS_PER_TURN = 4096;
const CENTRED_TICKS = 2047;           // what set_half_turn_homings makes the middle pose read
const RECONNECT_WS_MS = 1000;
const ACTIVE_PHASES = ['opening', 'middle', 'range', 'review'];
// The live arm is drawn on Studio's pair-A leader slot and the middle-pose ghost on its follower slot, overlaid.
const LIVE = 'leader';
const TARGET = 'follower';
const CAMERA_PULLBACK = 1.3;          // Studio's view presets frame folded arms; the upright middle pose is taller

const ICON = {
  check: '<path d="M20 6 9 17l-5-5"/>',
  x: '<path d="M18 6 6 18"/><path d="m6 6 12 12"/>',
  hand: '<path d="M18 11V6a2 2 0 0 0-2-2a2 2 0 0 0-2 2"/><path d="M14 10V4a2 2 0 0 0-2-2a2 2 0 0 0-2 2v2"/><path d="M10 10.5V6a2 2 0 0 0-2-2a2 2 0 0 0-2 2v8"/><path d="M18 8a2 2 0 1 1 4 0v6a8 8 0 0 1-8 8h-2c-2.8 0-4.5-.86-5.99-2.34l-3.6-3.6a2 2 0 0 1 2.83-2.82L7 15"/>',
  alert: '<path d="m21.73 18-8-14a2 2 0 0 0-3.48 0l-8 14A2 2 0 0 0 4 21h16a2 2 0 0 0 1.73-3"/><path d="M12 9v4"/><path d="M12 17h.01"/>',
  crosshair: '<circle cx="12" cy="12" r="10"/><path d="M22 12h-4"/><path d="M6 12H2"/><path d="M12 6V2"/><path d="M12 22v-4"/>',
  flag: '<path d="M4 15s1-1 4-1 5 2 8 2 4-1 4-1V3s-1 1-4 1-5-2-8-2-4 1-4 1z"/><path d="M4 22v-7"/>',
  save: '<path d="M15.2 3a2 2 0 0 1 1.4.6l3.8 3.8a2 2 0 0 1 .6 1.4V19a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V5a2 2 0 0 1 2-2z"/><path d="M17 21v-7a1 1 0 0 0-1-1H8a1 1 0 0 0-1 1v7"/><path d="M7 3v4a1 1 0 0 0 1 1h7"/>',
  plug: '<path d="M12 22v-5"/><path d="M9 8V2"/><path d="M15 8V2"/><path d="M18 8v5a4 4 0 0 1-4 4h-4a4 4 0 0 1-4-4V8Z"/>',
  back: '<path d="m12 19-7-7 7-7"/><path d="M19 12H5"/>',
  loader: '<path d="M21 12a9 9 0 1 1-6.219-8.56"/>',
  done: '<circle cx="12" cy="12" r="10"/><path d="m9 12 2 2 4-4"/>',
};
const icon = (name, cls = '') => `<svg class="icon ${cls}" viewBox="0 0 24 24" aria-hidden="true">${ICON[name]}</svg>`;

const STEPS = ['Pick the arm', 'Safety', 'Middle pose', 'Range of motion', 'Review and save'];
// How a person moves a joint, from Robot3DViewer.leaderTurnWord (same wording as Studio's align guide).
const TURN_PHRASES = {
  pan: (joint, word) => `turn the base to its ${word}`,
  pitch: (joint, word) => `move the ${joint.link} ${word}`,
  roll: (joint, word) => `twist the gripper ${word} (seen from the wrist)`,
  grip: (joint, word) => `${word} the gripper`,
};
const MOTOR_ORDER = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'];
const MOTOR_IDS = Object.fromEntries(MOTOR_ORDER.map((motor, i) => [motor, i + 1]));   // SOFollower / SOLeader ids
const FIELDS = [['homing_offset', 'Homing'], ['range_min', 'Min'], ['range_max', 'Max']];

const ui = {
  arms: [],
  middleTicks: {},
  middleTransforms: null,
  control: false,
  fake: false,
  state: { phase: 'idle' },
  picked: null,        // role chosen on step 1, shown on step 2 until confirmed
  showResult: false,   // keep step 5's saved result up until "Done"
  busy: false,
  notice: null,
};

const $ = (id) => document.getElementById(id);
const escapeHtml = (s) => String(s ?? '').replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);
const jointLabel = (joint) => `J${joint.id} ${joint.short}`;

// ---------- 3D ----------

function setupViewer() {
  const viewer = new Robot3DViewer($('canvas3d'));
  const live = viewer.arms[LIVE];
  const target = viewer.arms[TARGET];
  if (!live.solid) viewer.toggleArmLook(LIVE);
  if (target.solid) viewer.toggleArmLook(TARGET);
  viewer.setArmsHidden([LIVE, TARGET], false);
  viewer.restoreLayout({
    [LIVE]: { x: 0, z: 0 },
    [TARGET]: { x: live.home.x - target.home.x, z: live.home.z - target.home.z },
  });
  live.label.visible = false;     // an upright arm reaches through its tag; the sidebar names the arm
  target.label.visible = false;
  // The ghost's riser would sit inside the live arm's: hide it (link meshes are the ones with a solid material).
  for (const part of target.group.children) if (part.isMesh && !part.userData.solidMat) part.visible = false;
  const frame = viewer.setView.bind(viewer);
  viewer.setView = (name) => {
    frame(name);
    const offset = viewer.camera.position.clone().sub(viewer.controls.target);
    viewer.camera.position.copy(viewer.controls.target).add(offset.multiplyScalar(CAMERA_PULLBACK));
    viewer.saveView();
  };
  viewer.showPairArm(LIVE, false, null);
  return viewer;
}

const viewer = setupViewer();

function updateScene(view) {
  const s = ui.state;
  const showGhost = view.step <= 3;
  viewer.showPairArm(TARGET, showGhost, ui.middleTransforms);
  const live = ACTIVE_PHASES.includes(s.phase);
  viewer.showPairArm(LIVE, Boolean(s.transforms) && view.step >= 3, s.transforms);

  const misaligned = view.step === 3 ? middleRows().filter(row => !row.ok) : [];
  viewer.setAlignHints('A', misaligned.map(row => ({ jointId: row.joint.id, sign: Math.sign(row.offsetTicks) })));
  const next = view.step === 4 ? rangeRows().find(row => !row.fullTurn && !row.covered) : null;
  const hover = next ? { jointId: next.joint.id, armKeys: [LIVE] } : null;
  if (JSON.stringify(hover) !== JSON.stringify(viewer.hoverHint)) viewer.setJointHover(hover);

  const legend = [];
  if (viewer.arms[LIVE].group.visible) legend.push(live ? '<strong>Live</strong>Solid: the arm as it is now' : '<strong>Last read</strong>Solid: the arm when the port closed');
  if (showGhost) legend.push('<strong>Target</strong>Ghost: the middle of every range');
  setHtml($('scene-legend'), legend.join('<br>'));
  $('scene-legend').hidden = !legend.length;
}

// ---------- derived rows ----------

function armByRole(role) {
  return ui.arms.find(arm => arm.role === role) ?? null;
}

function motorIds() {
  return ui.state.motor_ids ?? MOTOR_IDS;
}

function middleRows() {
  const positions = ui.state.positions ?? {};
  return MOTOR_ORDER.filter(motor => motor in positions).map(motor => {
    const joint = jointById(motorIds()[motor]);
    const offsetTicks = ui.middleTicks[joint.id] - positions[motor];
    return { motor, joint, offsetTicks, ok: Math.abs(offsetTicks * DEG_PER_TICK) <= MIDDLE_TOLERANCE_DEG };
  });
}

function middleLine({ joint, offsetTicks, ok }) {
  if (ok) return `${jointLabel(joint)}: in place`;
  const deg = Math.round(Math.abs(offsetTicks * DEG_PER_TICK));
  const word = viewer.leaderTurnWord('A', joint.id, Math.sign(offsetTicks));
  if (!word) return `${jointLabel(joint)}: move it ${offsetTicks > 0 ? '+' : '-'}${deg}°`;
  return `${jointLabel(joint)}: ${TURN_PHRASES[joint.motion](joint, word)} about ${deg}°`;
}

// Expected window in the new homing frame: the server shifts the joint's previous servo limits; a joint that had
// none gets joints.js's span, centred where the middle pose now reads.
function expectedWindow(motor, joint) {
  const shifted = ui.state.expected?.[motor];
  if (shifted) return shifted;
  const half = (joint.maxDeg - joint.minDeg) / DEG_PER_TICK / 2;
  return [CENTRED_TICKS - half, CENTRED_TICKS + half];
}

function rangeRows() {
  const s = ui.state;
  return MOTOR_ORDER.map(motor => {
    const joint = jointById(motorIds()[motor]);
    if (motor === s.full_turn_motor) return { motor, joint, fullTurn: true, covered: true };
    const [low, high] = expectedWindow(motor, joint);
    const seen = s.seen?.[motor] ?? null;
    const coverage = seen ? (seen[1] - seen[0]) / (high - low) : 0;
    return { motor, joint, low, high, seen, now: s.positions?.[motor], coverage, moved: Boolean(seen && seen[1] > seen[0]),
      covered: coverage >= RANGE_COVERED_FRACTION };
  });
}

// ---------- step views ----------

function currentView() {
  const phase = ui.state.phase;
  if (phase === 'opening') return { step: 2 };
  if (phase === 'middle') return { step: 3 };
  if (phase === 'range') return { step: 4 };
  if (phase === 'review') return { step: 5 };
  if (phase === 'saved' && ui.showResult) return { step: 5 };
  if (ui.picked) return { step: 2 };
  return { step: 1 };
}

function renderStepper(step) {
  $('step-count').textContent = `Step ${step} of ${STEPS.length}`;
  setHtml($('stepper'), STEPS.map((name, i) => {
    const n = i + 1;
    const cls = n < step ? 'is-done' : n === step ? 'is-current' : '';
    return `<li class="${cls}"><span class="step-num">${n < step ? icon('check') : n}</span><span>${name}</span></li>`;
  }).join(''));
}

function button(action, label, { kind = 'btn-outline', iconName = null, disabled = false, title = '' } = {}) {
  const off = disabled || ui.busy || !ui.control;
  return `<button class="btn-small ${kind}" data-action="${action}" ${off ? 'disabled' : ''} title="${escapeHtml(title)}">${iconName ? icon(iconName) : ''}${escapeHtml(label)}</button>`;
}

function servoNow() {
  const text = ui.state.servo_state;
  return text ? `<p class="servo-now">${icon('alert')}<span><b>Servos now.</b> ${escapeHtml(text)}</span></p>` : '';
}

function renderPick() {
  const cards = ui.arms.map(arm => {
    const file = arm.calibration_modified
      ? `<span class="num-good">${icon('check')}Calibrated ${escapeHtml(arm.calibration_modified.replace('T', ' '))}</span>`
      : `<span class="muted">${icon('x')}No calibration file</span>`;
    const disabled = !arm.port || !ui.control;
    return `<button class="arm-card" data-action="pick" data-role="${arm.role}" ${disabled ? 'disabled' : ''}>
      <span class="arm-card-title">${escapeHtml(arm.label)}</span>
      <span class="arm-card-line">Board <b>${escapeHtml(arm.board)}</b></span>
      <span class="arm-card-line">LeRobot id <b>${escapeHtml(arm.lerobot_id)}</b></span>
      <span class="arm-card-line">${file}</span>
    </button>`;
  }).join('');
  return `<p class="card-text">Pick the arm to calibrate. This replaces <code>lerobot-calibrate</code> and writes the same file the lab recorder reads.</p>
    <div class="arm-grid">${cards}</div>`;
}

function renderSafety() {
  const arm = armByRole(ui.picked) ?? ui.state.arm;
  if (!arm) return '';
  const opening = ui.state.phase === 'opening';
  const follower = arm.kind === 'follower';
  const studio = ui.fake ? 'Fake mode: no real port is opened and Studio is not contacted.'
    : `Studio lets go of the ${escapeHtml(arm.label.toLowerCase())} (its pair stops mirroring), then LeRobot opens board ${escapeHtml(arm.board)}.`;
  const title = follower ? 'Hold the follower; its motors turn off' : 'The leader\'s motors turn off';
  const body = follower
    ? 'LeRobot briefly stiffens the follower while it writes its settings, then turns torque off on every servo. Without your hand the arm drops.'
    : 'LeRobot turns torque off on every servo of the leader; it stays as limp as it is in Studio.';
  return `<div class="safety-card">
      <div class="card-title">${icon('hand')}${title}</div>
      <p class="card-text">${body}</p>
      <p class="card-text">${studio}</p>
    </div>
    <div class="row row-wrap">
      ${button('confirm', opening ? 'Releasing and opening…' : follower ? 'I am holding it: continue' : 'Continue',
        { kind: 'btn-amber btn-tall', iconName: opening ? 'loader' : 'hand', disabled: opening })}
      ${button('back', 'Back', { iconName: 'back', disabled: opening })}
    </div>`;
}

function neverCalibrated() {
  const before = ui.state.servo_before;
  if (!before) return false;
  return Object.values(before).every(c => c.homing_offset === 0 && c.range_min === 0 && c.range_max === TICKS_PER_TURN - 1);
}

function renderMiddle() {
  const rows = middleRows();
  const allClose = rows.length > 0 && rows.every(row => row.ok);
  const lines = rows.map(row => `<li class="${row.ok ? 'is-ok' : 'is-bad'}">${icon(row.ok ? 'check' : 'x')}<span>${escapeHtml(middleLine(row))}</span></li>`);
  const warn = neverCalibrated()
    ? `<p class="servo-now">${icon('alert')}<span>These servos hold no calibration yet, so the live pose may be off: match the ghost by eye.</span></p>` : '';
  return `<p class="card-text">Move the arm by hand to the middle of its range, like the ghost: base forward, upper arm upright, forearm level, wrist straight, roll centred, gripper about half open.</p>
    ${warn}
    <div class="guide-list"><ul>${lines.join('')}</ul></div>
    <p class="card-text muted">Set middle is LeRobot's first Enter: it writes each servo's homing offset so this pose reads ${CENTRED_TICKS}.</p>
    <div class="row row-wrap">
      ${button('set_middle', 'Set middle', { kind: allClose ? 'btn-amber btn-tall' : 'btn-outline btn-tall', iconName: 'crosshair' })}
      ${button('cancel', 'Cancel', { iconName: 'x' })}
    </div>
    ${servoNow()}`;
}

function rangeBar(row) {
  const pct = (ticks) => `${Math.max(0, Math.min(100, (ticks / (TICKS_PER_TURN - 1)) * 100)).toFixed(2)}%`;
  const width = (a, b) => `${Math.max(0, ((b - a) / (TICKS_PER_TURN - 1)) * 100).toFixed(2)}%`;
  const seen = row.seen ? `<span class="range-seen" style="left:${pct(row.seen[0])};width:${width(row.seen[0], row.seen[1])}"></span>` : '';
  const now = Number.isFinite(row.now) ? `<span class="range-now" style="left:${pct(row.now)}"></span>` : '';
  return `<span class="range-track"><span class="range-expected" style="left:${pct(row.low)};width:${width(row.low, row.high)}"></span>${seen}${now}</span>`;
}

function renderRange() {
  const rows = rangeRows();
  const recorded = rows.filter(row => !row.fullTurn);
  const allCovered = recorded.every(row => row.covered);
  const allMoved = recorded.every(row => row.moved);
  const next = recorded.find(row => !row.covered);
  const items = rows.map(row => {
    if (row.fullTurn) {
      return `<li class="range-row is-ok"><div class="range-head">${icon('check')}<span>${escapeHtml(jointLabel(row.joint))}</span><span class="range-num">0 to 4095</span></div>
        <div class="range-note">Full turn: LeRobot sets 0-4095 without recording it. Leave it centred.</div></li>`;
    }
    const cls = row.covered ? 'is-ok' : row === next ? 'is-next' : 'is-bad';
    const nums = row.seen ? `${row.seen[0]} to ${row.seen[1]} · ${Math.round(row.coverage * 100)}%` : 'waiting';
    return `<li class="range-row ${cls}"><div class="range-head">${icon(row.covered ? 'check' : 'x')}<span>${escapeHtml(jointLabel(row.joint))}</span><span class="range-num">${nums}</span></div>${rangeBar(row)}</li>`;
  });
  const hint = next ? `Next: move ${jointLabel(next.joint)} all the way both ways (the highlighted joint).` : 'Every joint covered its range.';
  return `<p class="card-text">Move each joint except wrist roll slowly through its whole range, one at a time. Bars fill as LeRobot records min and max; the faint band is the range the servo had before.</p>
    <p class="card-text"><b>${escapeHtml(hint)}</b></p>
    <ul class="range-list">${items.join('')}</ul>
    <p class="card-text muted">Finish is LeRobot's second Enter: recording stops and the calibration is computed. Nothing is saved yet.</p>
    <div class="row row-wrap">
      ${button('finish', 'Finish', { kind: allCovered ? 'btn-amber btn-tall' : 'btn-outline btn-tall', iconName: 'flag', disabled: !allMoved,
        title: allMoved ? '' : 'Every joint must move at least a little: LeRobot rejects a joint whose min equals its max.' })}
      ${button('cancel', 'Cancel', { iconName: 'x' })}
    </div>
    ${servoNow()}`;
}

function reviewTable(newCal, oldCal, oldLabel) {
  const head = FIELDS.map(([, name]) => `<th>${name}</th>`).join('');
  const rows = MOTOR_ORDER.filter(motor => newCal[motor]).map(motor => {
    const joint = jointById(motorIds()[motor]);
    const cells = FIELDS.map(([field]) => {
      const now = newCal[motor][field];
      const before = oldCal?.[motor]?.[field];
      const changed = before !== undefined && before !== now;
      return `<td class="${changed ? 'is-changed' : ''}"><span class="num">${now}</span>${before !== undefined ? `<span class="was">${before}</span>` : ''}</td>`;
    }).join('');
    return `<tr><th scope="row">${escapeHtml(jointLabel(joint))}</th>${cells}</tr>`;
  }).join('');
  return `<table class="review-table"><thead><tr><th>Joint</th>${head}</tr></thead><tbody>${rows}</tbody></table>
    <p class="card-text muted">Big number: new. Small number: ${escapeHtml(oldLabel)}. Highlighted: changed.</p>`;
}

function comparison() {
  const s = ui.state;
  if (s.file_before) {
    return { cal: s.file_before, label: 'the previous calibration file' };
  }
  return { cal: s.servo_before, label: 'what the servos held before (no calibration file yet)' };
}

function renderReview() {
  const s = ui.state;
  const { cal, label } = comparison();
  if (s.phase === 'saved') {
    const ok = s.readback_ok;
    return `<div class="saved-card">
        <div class="card-title">${icon('done')}${escapeHtml(s.message ?? 'Saved')}</div>
        <p class="card-text">Written to the servos and to <code>${escapeHtml(s.saved_path)}</code>.</p>
        <p class="card-text ${ok ? 'num-good' : 'bad'}">${icon(ok ? 'check' : 'alert')}${ok ? 'Read back from the servos: matches.' : 'Read back from the servos: differs (small numbers below).'}</p>
      </div>
      ${reviewTable(s.calibration, ok ? cal : s.readback, ok ? label : 'what the servos read back')}
      <div class="row row-wrap">
        ${button('done', 'Done', { kind: 'btn-amber btn-tall', iconName: 'check' })}
      </div>
      ${studioControls()}
      ${servoNow()}`;
  }
  return `<p class="card-text">LeRobot computed this calibration. Save writes it to the servos and the file exactly as <code>lerobot-calibrate</code> does, then reads the servos back.</p>
    ${reviewTable(s.calibration, cal, label)}
    <div class="row row-wrap">
      ${button('save', 'Save', { kind: 'btn-amber btn-tall', iconName: 'save' })}
      ${button('cancel', 'Cancel', { iconName: 'x' })}
    </div>
    ${servoNow()}`;
}

// After Studio released the arm: offer to give it back, then show Studio's answer (and the button again if it refused).
function studioControls() {
  const studio = ui.state.studio;
  if (!studio?.released) return '';
  const offer = studio.reconnected ? '' : `<div class="row">${button('reconnect', 'Reconnect in Studio', { iconName: 'plug' })}</div>`;
  if (!('reconnected' in studio)) return offer;
  const answer = `<p class="card-text ${studio.reconnected ? 'num-good' : 'bad'}">${icon(studio.reconnected ? 'check' : 'alert')}Studio: ${escapeHtml(studio.message)}</p>`;
  return answer + offer;
}

// Cancelled or failed calibrations, shown above the arm picker until the next start.
function renderOutcome(step) {
  const s = ui.state;
  const show = step === 1 && ['cancelled', 'error'].includes(s.phase);
  const el = $('outcome');
  el.hidden = !show;
  if (!show) return;
  const studioNote = s.studio && !s.studio.released ? s.studio.message : null;   // e.g. Studio wasn't running
  const lines = [s.error, s.servo_state, studioNote].filter(Boolean).map(escapeHtml);
  setHtml(el, `<div class="card-title">${icon('alert')}${s.phase === 'error' ? 'Calibration stopped' : 'Calibration cancelled'}${s.arm ? `: ${escapeHtml(s.arm.label)}` : ''}</div>
    ${lines.map(line => `<p class="card-text">${line}</p>`).join('')}
    ${studioControls()}`);
  el.classList.toggle('is-error', s.phase === 'error');
}

function render() {
  const view = currentView();
  renderStepper(view.step);
  renderOutcome(view.step);
  const body = { 1: renderPick, 2: renderSafety, 3: renderMiddle, 4: renderRange, 5: renderReview }[view.step]();
  setHtml($('step-body'), body);
  const notice = $('notice');
  notice.hidden = !ui.notice;
  notice.textContent = ui.notice ?? '';
  $('view-pill').hidden = ui.control;
  updateScene(view);
}

// Rebuilt only on change: state arrives 15 times a second.
function setHtml(el, html) {
  if (el.dataset.html === html) return;
  el.dataset.html = html;
  el.innerHTML = html;
}

// ---------- actions ----------

async function post(path, body = {}) {
  ui.busy = true;
  ui.notice = null;
  render();
  try {
    const resp = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    const reply = await resp.json().catch(() => ({ success: false, message: `HTTP ${resp.status}` }));
    if (!reply.success) ui.notice = reply.message ?? 'Refused.';
    return reply;
  } catch (e) {
    ui.notice = `The calibrator server didn't answer: ${e.message}`;
    return { success: false };
  } finally {
    ui.busy = false;
    render();
  }
}

async function refreshArms() {
  const resp = await fetch('/api/arms');
  const data = await resp.json();
  Object.assign(ui, { arms: data.arms, middleTicks: data.middle_ticks, middleTransforms: data.middle_transforms,
    control: data.control, fake: data.fake });
  const pill = $('mode-pill');
  pill.hidden = !ui.fake;
  pill.textContent = 'Fake arms';
  render();
}

const ACTIONS = {
  pick: (el) => { ui.picked = el.dataset.role; ui.notice = null; render(); },
  back: () => { ui.picked = null; render(); },
  confirm: async () => {
    const role = ui.picked;
    const reply = await post('/api/start', { role });
    if (reply.success) ui.picked = null;
  },
  set_middle: () => post('/api/set_middle'),
  finish: () => post('/api/finish'),
  save: async () => {
    const reply = await post('/api/save');
    if (reply.success) {
      ui.showResult = true;
      await refreshArms();
    }
  },
  cancel: async () => {
    await post('/api/cancel');
    await refreshArms();
  },
  reconnect: () => post('/api/studio/reconnect'),
  done: () => { ui.showResult = false; render(); },
};

document.addEventListener('click', (event) => {
  const el = event.target.closest('[data-action]');
  if (!el || el.disabled) return;
  ACTIONS[el.dataset.action]?.(el);
});

function connectState() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onmessage = (event) => {
    const previous = ui.state.phase;
    ui.state = JSON.parse(event.data);
    if (previous !== ui.state.phase && ['saved', 'cancelled', 'error'].includes(ui.state.phase)) refreshArms();
    render();
  };
  ws.onclose = () => setTimeout(connectState, RECONNECT_WS_MS);
}

await refreshArms();
connectState();
