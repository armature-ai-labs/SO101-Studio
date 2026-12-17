// Feature flags and the Settings panel. Adding a flag is one line in FLAGS.
// Flags persist in localStorage["studio.flags"] as {key: boolean}; a missing key means the default.

import { getTheme, setTheme, THEME_CHANGED_EVENT } from './theme.js';
import { ROLES, fetchAssignment, saveAssignment, roleHolding, sameBoard, shortBoard } from './assignment.js';

export const FLAGS = [
  { key: 'explainOnHover', label: 'Explain on hover', description: 'Hover or tab to any control to see what it does and any risk.', default: true },
];

export const FLAGS_CHANGED_EVENT = 'studio:flags-changed';
const STORAGE_KEY = 'studio.flags';
const IDENTIFY_SECONDS = 8;
const COUNTDOWN_TICK_MS = 1000;
const HAND_ICON = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M18 11V6a2 2 0 0 0-2-2a2 2 0 0 0-2 2"/><path d="M14 10V4a2 2 0 0 0-2-2a2 2 0 0 0-2 2v2"/><path d="M10 10.5V6a2 2 0 0 0-2-2a2 2 0 0 0-2 2v8"/><path d="M18 8a2 2 0 1 1 4 0v6a8 8 0 0 1-8 8h-2c-2.8 0-4.5-.86-5.99-2.34l-3.6-3.6a2 2 0 0 1 2.83-2.82L7 15"/></svg>';
const PLUG_ICON = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M12 22v-5"/><path d="M9 8V2"/><path d="M15 8V2"/><path d="M18 8v5a4 4 0 0 1-4 4h-4a4 4 0 0 1-4-4V8Z"/></svg>';
const THEME_OPTIONS = [
  { value: 'dark', label: 'Dark' },
  { value: 'light', label: 'Light' },
  { value: 'system', label: 'System' },
];

function readStored() {
  try {
    const stored = JSON.parse(localStorage.getItem(STORAGE_KEY));
    return stored && typeof stored === 'object' ? stored : {};
  } catch {
    return {};
  }
}

export function getFlag(key) {
  const stored = readStored()[key];
  if (typeof stored === 'boolean') return stored;
  return FLAGS.find((flag) => flag.key === key)?.default ?? false;
}

export function setFlag(key, value) {
  const flags = { ...readStored(), [key]: value };
  localStorage.setItem(STORAGE_KEY, JSON.stringify(flags));
  window.dispatchEvent(new CustomEvent(FLAGS_CHANGED_EVENT, { detail: { key, value, flags } }));
}

function el(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

function buildFlagRow(flag) {
  const id = `flag-${flag.key}`;
  const row = el('div', 'settings-flag');
  const text = el('div', 'settings-flag-text');
  const label = el('label', 'settings-flag-label', flag.label);
  label.htmlFor = id;
  const description = el('p', 'settings-flag-desc', flag.description);
  description.id = `${id}-desc`;
  text.append(label, description);

  const toggle = el('input', 'settings-switch');
  Object.assign(toggle, { type: 'checkbox', id, checked: getFlag(flag.key) });
  toggle.setAttribute('role', 'switch');
  toggle.setAttribute('aria-describedby', description.id);
  toggle.addEventListener('change', () => setFlag(flag.key, toggle.checked));

  row.append(text, toggle);
  return row;
}

function buildThemeSection() {
  const section = el('section', 'settings-section');
  section.setAttribute('aria-labelledby', 'settings-theme-title');
  const title = el('h3', 'settings-section-title', 'Theme');
  title.id = 'settings-theme-title';
  const group = el('fieldset', 'settings-theme');
  group.append(el('legend', '', 'Theme'));
  for (const option of THEME_OPTIONS) {
    const label = el('label', '', option.label);
    const radio = el('input');
    Object.assign(radio, { type: 'radio', name: 'studio-theme', value: option.value });
    radio.addEventListener('change', () => setTheme(option.value));
    label.prepend(radio);
    group.append(label);
  }
  const description = el('p', 'settings-theme-desc', 'System follows your computer\'s light or dark setting.');
  section.append(title, group, description);
  return section;
}

async function postJson(url, body) {
  const res = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  return res.json();
}

function iconButton(className, icon, label) {
  const button = el('button', `btn-small btn-outline ${className}`);
  button.type = 'button';
  button.innerHTML = icon;
  button.append(label);
  return button;
}

// Arm assignment: which USB board is which arm. Edits are a draft until Save; Connect all uses the saved one.
function buildAssignmentSection() {
  const state = { ports: [], saved: {}, draft: {}, control: false, identifying: false };
  const section = el('section', 'settings-section settings-assign');
  section.setAttribute('aria-labelledby', 'settings-assign-title');
  const title = el('h3', 'settings-section-title', 'Arm assignment');
  title.id = 'settings-assign-title';
  const description = el('p', 'settings-assign-desc', 'Which USB board is which arm. Saved on this computer for every browser; each connection row starts on its board.');
  const viewOnly = el('p', 'settings-assign-viewonly', 'View only: change the assignment on the computer the arms are plugged into.');
  viewOnly.hidden = true;

  const rows = ROLES.map((role) => {
    const row = el('div', 'assign-row');
    row.dataset.role = role.key;
    const label = el('label', 'assign-label', role.label);
    const select = el('select', 'port-select assign-select');
    select.id = `assign-${role.key}`;
    label.htmlFor = select.id;
    const missing = el('span', 'assign-missing', 'missing');
    missing.hidden = true;
    const identify = iconButton('assign-identify', HAND_ICON, 'Identify');
    identify.setAttribute('aria-label', `Identify the ${role.label} board`);
    const result = el('div', 'assign-result');
    result.setAttribute('role', 'status');
    result.hidden = true;
    select.addEventListener('change', () => {
      setDraft(role.key, select.value || null);
    });
    identify.addEventListener('click', () => runIdentify(role, result));
    row.append(label, select, missing, identify, result);
    return { role, row, select, missing, identify, result };
  });

  const actions = el('div', 'assign-actions');
  const save = el('button', 'btn-small btn-amber assign-save', 'Save');
  save.type = 'button';
  const connectAll = iconButton('assign-connect-all', PLUG_ICON, 'Connect all');
  const status = el('span', 'assign-status');
  status.setAttribute('role', 'status');
  actions.append(save, connectAll, status);
  const connectResults = el('ul', 'assign-connect-results');
  connectResults.hidden = true;
  section.append(title, description, viewOnly, ...rows.map(({ row }) => row), actions, connectResults);

  const isDirty = () => ROLES.some((role) => (state.draft[role.key] || null) !== (state.saved[role.key] || null));
  const detected = (port) => state.ports.some((device) => sameBoard(device, port));

  function render() {
    for (const { role, select, missing, identify } of rows) {
      const board = state.draft[role.key];
      select.replaceChildren(new Option('Unassigned', ''));
      for (const port of state.ports) {
        const holder = roleHolding(state.draft, port);
        const note = holder && holder.key !== role.key ? ` · ${holder.label}` : '';
        select.append(new Option(`${shortBoard(port)}${note}`, port));
      }
      const boardMissing = Boolean(board) && !detected(board);
      if (boardMissing) select.append(new Option(`${shortBoard(board)} (missing)`, board));
      select.value = state.ports.find((port) => sameBoard(port, board)) ?? board ?? '';
      missing.hidden = !boardMissing;
      select.disabled = !state.control;
      identify.disabled = !state.control || state.identifying;
    }
    viewOnly.hidden = state.control;
    save.disabled = !state.control || !isDirty();
    connectAll.disabled = !state.control || isDirty();
    connectAll.title = isDirty() ? 'Save the assignment first' : '';
  }

  function setDraft(roleKey, port) {
    // A board holds at most one role: taking it here frees it from its old row.
    for (const role of ROLES) {
      if (role.key !== roleKey && sameBoard(state.draft[role.key], port)) state.draft[role.key] = null;
    }
    state.draft[roleKey] = port;
    status.textContent = isDirty() ? 'Not saved yet.' : '';
    render();
  }

  async function runIdentify(role, result) {
    state.identifying = true;
    for (const other of rows) other.select.classList.remove('is-identified');
    render();
    result.hidden = false;
    let secondsLeft = IDENTIFY_SECONDS;
    const countdown = () => { result.textContent = `Move the ${role.label} by hand now… ${secondsLeft} s`; };
    countdown();
    const timer = setInterval(() => { secondsLeft = Math.max(0, secondsLeft - 1); countdown(); }, COUNTDOWN_TICK_MS);
    try {
      const data = await postJson('/api/identify', { seconds: IDENTIFY_SECONDS });
      showIdentifyResult(role, result, data);
    } catch (error) {
      result.textContent = `Identify failed: ${error.message}`;
    } finally {
      clearInterval(timer);
      state.identifying = false;
      render();
    }
  }

  function showIdentifyResult(role, result, data) {
    if (!data.success) {
      result.textContent = data.message || 'Identify failed.';
      return;
    }
    const movedBoards = data.ports.filter((entry) => entry.moved_joints.length);
    const [top] = movedBoards;
    if (!top) {
      result.textContent = `No board moved more than ${data.moved_threshold_ticks} ticks. Move the arm further and try again.`;
      return;
    }
    const board = el('strong', 'assign-moved', shortBoard(top.port));
    const savedAs = top.assigned_role ? ` Saved as the ${ROLES.find((r) => r.key === top.assigned_role).label}.` : ' Not assigned yet.';
    const others = movedBoards.length > 1 ? ` Also moved: ${movedBoards.slice(1).map((e) => shortBoard(e.port)).join(', ')}; move only one arm for a clear answer.` : '';
    result.replaceChildren(board, ` moved (joints ${top.moved_joints.join(', ')}; ${top.max_delta_ticks} ticks).${savedAs}${others} `);
    rows.find((r) => r.role.key === role.key).select.classList.add('is-identified');
    if (top.assigned_role === role.key) return;
    const assign = el('button', 'btn-small btn-amber assign-to', `Assign to ${role.label}`);
    assign.type = 'button';
    assign.addEventListener('click', () => {
      setDraft(role.key, top.port);
      assign.remove();
    });
    result.append(assign);
  }

  save.addEventListener('click', async () => {
    save.disabled = true;
    try {
      state.saved = await saveAssignment(state.draft);
      state.draft = { ...state.saved };
      status.textContent = 'Saved.';
    } catch (error) {
      status.textContent = error.message;
    }
    render();
  });

  connectAll.addEventListener('click', async () => {
    connectAll.disabled = true;
    connectResults.hidden = false;
    connectResults.replaceChildren();
    for (const role of ROLES) {
      const board = state.saved[role.key];
      const line = el('li', '', `${role.label}: `);
      connectResults.append(line);
      if (!board) {
        line.append('no board assigned');
        continue;
      }
      if (!detected(board)) {
        line.append(`${shortBoard(board)} is not plugged in`);
        line.className = 'is-bad';
        continue;
      }
      try {
        const data = await postJson('/api/connect', { pair: role.pair, arm: role.arm, port: board });
        line.append(data.success ? `connected (${shortBoard(board)})` : data.message);
        line.className = data.success ? 'is-ok' : 'is-bad';
      } catch (error) {
        line.append(error.message);
        line.className = 'is-bad';
      }
    }
    render();
  });

  async function refresh() {
    status.textContent = '';
    try {
      const [ports, assignment, session] = await Promise.all([
        fetch('/api/ports').then((res) => res.json()),
        fetchAssignment(),
        fetch('/api/session').then((res) => res.json()),
      ]);
      state.ports = (ports.ports ?? []).map((port) => port.device);
      state.saved = assignment;
      state.draft = { ...assignment };
      state.control = Boolean(session.control);
    } catch (error) {
      status.textContent = `Could not load the assignment: ${error.message}`;
    }
    render();
  }

  return { section, refresh };
}

function buildProfileSection() {
  const section = el('section', 'settings-section');
  section.setAttribute('aria-labelledby', 'settings-profile-title');
  const title = el('h3', 'settings-section-title', 'Hardware profile');
  title.id = 'settings-profile-title';
  const group = el('fieldset', 'settings-theme');
  group.append(el('legend', '', 'Hardware profile'));
  for (const [value, labelText] of [['so101', 'SO-ARM101 (Dual Pair)'], ['piper_7dof', 'AgileX Piper + 7-DOF']]) {
    const label = el('label', '', labelText);
    const radio = el('input');
    Object.assign(radio, { type: 'radio', name: 'studio-profile', value });
    radio.addEventListener('change', () => {
      window.dispatchEvent(new CustomEvent('studio:profile-requested', { detail: { profile: value } }));
    });
    label.prepend(radio);
    group.append(label);
  }
  const description = el('p', 'settings-theme-desc', 'Switch between dual SO-ARM101 pairs and AgileX Piper (CAN) + 7-DOF Feetech Leader.');
  section.append(title, group, description);
  return section;
}

function syncThemeChoice(dialog) {
  const radio = dialog.querySelector(`input[name="studio-theme"][value="${getTheme()}"]`);
  if (radio) radio.checked = true;
}

function syncProfileChoice(dialog) {
  const current = document.getElementById('hardware-profile-select')?.value || 'so101';
  const radio = dialog.querySelector(`input[name="studio-profile"][value="${current}"]`);
  if (radio) radio.checked = true;
}

function buildDialog() {
  const dialog = el('dialog', 'settings-dialog');
  dialog.setAttribute('aria-labelledby', 'settings-title');
  const inner = el('div', 'settings-inner');

  const head = el('div', 'settings-head');
  const title = el('h2', 'settings-title', 'Settings');
  title.id = 'settings-title';
  const close = el('button', 'settings-close');
  close.type = 'button';
  close.setAttribute('aria-label', 'Close settings');
  close.innerHTML = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M18 6 6 18"/><path d="m6 6 12 12"/></svg>';
  close.addEventListener('click', () => dialog.close());
  head.append(title, close);

  const section = el('section', 'settings-section');
  section.setAttribute('aria-labelledby', 'settings-flags-title');
  const sectionTitle = el('h3', 'settings-section-title', 'Feature flags');
  sectionTitle.id = 'settings-flags-title';
  section.append(sectionTitle, ...FLAGS.map(buildFlagRow));

  const assignment = buildAssignmentSection();
  inner.append(head, buildProfileSection(), buildThemeSection(), assignment.section, section);
  dialog.append(inner);
  dialog.refreshAssignment = assignment.refresh;
  // The inner wrapper fills the panel, so a click whose target is the dialog itself landed on the backdrop.
  dialog.addEventListener('click', (event) => {
    if (event.target === dialog) dialog.close();
  });
  // A modal dialog still lets Tab leave for the browser's own controls; wrap it between the first and last control.
  dialog.addEventListener('keydown', (event) => {
    if (event.key !== 'Tab') return;
    const last = [...dialog.querySelectorAll('.settings-switch')].at(-1) ?? close;
    const wrapTo = event.shiftKey ? (document.activeElement === close && last) : (document.activeElement === last && close);
    if (!wrapTo) return;
    event.preventDefault();
    wrapTo.focus();
  });
  return dialog;
}

function init() {
  const button = document.getElementById('btn-settings');
  if (!button) return;
  const dialog = buildDialog();
  document.body.append(dialog);

  button.addEventListener('click', () => {
    for (const toggle of dialog.querySelectorAll('.settings-switch')) {
      toggle.checked = getFlag(toggle.id.replace(/^flag-/, ''));
    }
    syncThemeChoice(dialog);
    syncProfileChoice(dialog);
    dialog.refreshAssignment();
    dialog.showModal();
    button.setAttribute('aria-expanded', 'true');
  });
  window.addEventListener('studio:profile-changed', () => syncProfileChoice(dialog));
  window.addEventListener(THEME_CHANGED_EVENT, () => syncThemeChoice(dialog));
  dialog.addEventListener('close', () => {
    button.setAttribute('aria-expanded', 'false');
    button.focus();
  });
}

init();
