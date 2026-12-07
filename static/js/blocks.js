// Lab block control, for the operator on this computer only: run a hand-driven block from the lab plan on the
// pair the tabs control, score it with the lab recorder's keys, and send the cameras into it while it runs.
// Server side: studio_blocks.py. The panel stays hidden when Studio runs without Brewric streaming.

import { PAIR_LABELS, pairName } from './pairs.js';
import { setCameraUpload } from './block_cameras.js';

const POLL_MS = 1000;
const TOAST_MS = 2400;
const MARK_KEYS = { u: 'undo', f: 'fault', n: 'unscripted', s: 'sync', ' ': 'space restart clock' };
const TYPING = 'input, select, textarea, [contenteditable]';

let state = null;
let toastTimer = 0;
const seenEnds = {};
const ui = {};

function el(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

function button(text, className, onClick) {
  const node = el('button', className, text);
  node.type = 'button';
  node.addEventListener('click', onClick);
  return node;
}

// The pair the existing Left | Right selector points at (app.js marks it aria-pressed).
function activePair() {
  return document.getElementById('btn-select-pair-b')?.getAttribute('aria-pressed') === 'true' ? 'B' : 'A';
}

function clock(ms) {
  const s = Math.max(0, Math.floor(ms / 1000));
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

async function post(path, body) {
  const res = await fetch(path, { method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify(body) });
  return res.json().catch(() => ({ success: false, message: `${path} failed (${res.status})` }));
}

function toast(message, tone = '') {
  ui.toast.textContent = message;
  ui.toast.dataset.tone = tone;
  ui.toast.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { ui.toast.hidden = true; }, TOAST_MS);
}

function build() {
  const panel = el('section', 'panel block-panel');
  panel.id = 'block-panel';
  panel.setAttribute('aria-label', 'Lab block');
  const head = el('header', 'blk-head');
  ui.title = el('h2', 'blk-title');
  ui.other = el('span', 'blk-other');
  head.append(ui.title, ui.other);

  ui.idle = el('div', 'blk-row');
  ui.select = el('select', 'blk-select');
  ui.select.setAttribute('aria-label', 'Block from the lab plan');
  ui.operator = el('input', 'blk-operator');
  Object.assign(ui.operator, { maxLength: 32, placeholder: 'operator', value: state.operator });
  ui.operator.setAttribute('aria-label', 'Operator');
  ui.start = button('Start block', 'blk-btn blk-btn-primary', startBlock);
  ui.idle.append(ui.select, ui.operator, ui.start);
  for (const b of state.plan) {
    const note = b.teach ? ' (no skill capture)' : '';
    ui.select.append(new Option(`${b.block} · ${b.title}${note}`, b.block));
  }

  ui.live = el('div', 'blk-row');
  ui.name = el('span', 'blk-live');
  ui.elapsed = el('span', 'blk-stat num');
  ui.attempts = el('span', 'blk-stat');
  ui.last = el('span', 'blk-stat');
  ui.fault = el('span', 'blk-fault', 'Fault on');
  ui.end = button('End block', 'blk-btn', endBlock);
  ui.live.append(ui.name, ui.elapsed, ui.attempts, ui.last, ui.fault, ui.end);

  ui.keys = el('p', 'blk-keys');
  ui.toast = el('div', 'blk-toast');
  ui.toast.setAttribute('role', 'status');
  ui.toast.hidden = true;
  panel.append(head, ui.idle, ui.live, ui.keys);

  const cameras = document.getElementById('camera-panel');
  if (cameras) cameras.before(panel);
  else document.querySelector('.viewport-column')?.append(panel);
  document.body.append(ui.toast);
}

function render() {
  const pair = activePair();
  const block = state.running[pair];
  ui.title.textContent = `Block · ${PAIR_LABELS[pair].long} pair`;
  const otherPair = pair === 'A' ? 'B' : 'A';
  const other = state.running[otherPair];
  ui.other.textContent = other ? `${PAIR_LABELS[otherPair].long}: ${other.block} · ${clock(Date.now() - other.started_ms)} · ${other.attempts}` : '';
  ui.idle.hidden = Boolean(block);
  ui.live.hidden = !block;
  ui.keys.hidden = !block;
  if (!block) return;
  ui.name.textContent = block.block;
  ui.elapsed.textContent = clock(Date.now() - block.started_ms);
  ui.attempts.textContent = `${block.attempts} attempt${block.attempts === 1 ? '' : 's'}`;
  ui.last.textContent = block.last ? `last ${block.last}` : 'no label yet';
  ui.fault.hidden = !block.fault_on;
  const labels = Object.entries(block.keys).sort(([a], [b]) => (a === '0') - (b === '0') || a.localeCompare(b));
  ui.keys.textContent = [...labels, ...Object.entries(MARK_KEYS)].map(([k, v]) => (k === ' ' ? v : `${k} ${v}`)).join(' · ');
}

function reportEnds() {
  for (const [pair, end] of Object.entries(state.ended)) {
    const fresh = seenEnds[pair] !== undefined && end.at_ms !== seenEnds[pair];
    if (fresh && end.reason !== 'ended') toast(`${end.block} ${end.reason}`, 'warn');
    seenEnds[pair] = end.at_ms;
  }
  for (const pair of Object.keys(PAIR_LABELS)) seenEnds[pair] ??= null;
}

async function poll() {
  const res = await fetch('/api/blocks').catch(() => null);
  if (!res?.ok) return false;
  state = await res.json();
  if (!ui.title) build();
  reportEnds();
  setCameraUpload(Object.keys(state.running).length > 0);
  render();
  return true;
}

async function startBlock() {
  const pair = activePair();
  const res = await post('/api/blocks/start', { pair, block: ui.select.value, operator: ui.operator.value });
  ui.start.blur();   // keys are ignored while focus is on a form field
  toast(res.success ? `${res.block.block} started on the ${pairName(pair)}` : res.message, res.success ? 'good' : 'bad');
  await poll();
}

async function endBlock() {
  const pair = activePair();
  const block = state.running[pair];
  if (!block || !confirm(`End ${block.block} on the ${pairName(pair)}?`)) return;
  const res = await post('/api/blocks/end', { pair });
  toast(res.message, res.success ? '' : 'bad');
  await poll();
}

// Capture phase on window: while a block runs, its keys win over page shortcuts (fullscreen.js also uses f).
function onKey(event) {
  if (!state || event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
  if (event.target.closest?.(TYPING)) return;
  const pair = activePair();
  const block = state.running[pair];
  const key = event.key.toLowerCase();
  if (!block || !(key in block.keys || key in MARK_KEYS)) return;
  if (key === ' ' && event.target.closest?.('button')) return;
  event.preventDefault();
  event.stopImmediatePropagation();
  post('/api/blocks/key', { pair, key }).then((res) => {
    toast(res.message, res.success ? res.tone : 'bad');
    poll();
  });
}

async function init() {
  const session = await fetch('/api/session').then((r) => r.json()).catch(() => ({ control: false }));
  if (!session.control) return;
  window.addEventListener('keydown', onKey, true);
  document.addEventListener('click', (event) => {
    if (state && ui.title && event.target.closest?.('[id^="btn-select-pair-"]')) render();
  });
  if (await poll()) setInterval(poll, POLL_MS);
}

init();
