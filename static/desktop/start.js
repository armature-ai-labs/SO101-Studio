// Start window: pick a setup, see what's plugged in, open Studio. Server side: desktop/routes.py.
import { api, post } from './common.js';

const STATUS_TEXT = { ok: 'Found', todo: 'To do', missing: 'Missing', fix: 'Fix' };
const $ = (id) => document.getElementById(id);
let profile = 'piper_7dof';
let scanning = 0;

function cell(tag, text, cls) {
  const el = document.createElement(tag);
  el.textContent = text;
  if (cls) el.className = cls;
  return el;
}

function statusCell(check) {
  const td = cell('td', '', `status st-${check.status}`);
  if (check.status === 'fix') {
    const a = document.createElement('a');
    a.href = `setup.html?profile=${encodeURIComponent(profile)}&check=${encodeURIComponent(check.id)}`;
    a.textContent = 'Fix it';
    td.append(a);
  } else {
    td.textContent = check.status === 'ok' && check.id === 'serial_permission' ? 'OK' : STATUS_TEXT[check.status];
  }
  return td;
}

function listOf(checks) {
  const names = checks.map((c) => c.label);
  return names.length > 1 ? `${names.slice(0, -1).join(', ')} and ${names.at(-1)}` : names[0];
}

function renderNotice(checks) {
  const notice = $('notice');
  const text = $('notice-text');
  const fixes = checks.filter((c) => c.status === 'fix');
  const missing = checks.filter((c) => c.status === 'missing');
  const todo = checks.filter((c) => c.status === 'todo');
  notice.classList.remove('good');
  if (fixes.length) {
    text.textContent = `${listOf(fixes)} ${fixes.length > 1 ? 'need' : 'needs'} fixing before ${fixes.length > 1 ? 'they work' : 'it works'}. Use “Fix it”, or open Studio and come back to it.`;
  } else if (missing.length) {
    text.textContent = `${listOf(missing)} ${missing.length > 1 ? "aren't" : "isn't"} plugged in. Plug ${missing.length > 1 ? 'them' : 'it'} in and scan again, or open in simulation.`;
  } else if (todo.length) {
    const calib = todo.find((c) => c.id.includes('calibration'));
    text.textContent = calib
      ? 'You can open Studio now. Mirroring stays locked until the arm is calibrated under Calibration & Range.'
      : `You can open Studio now. Still to do inside it: ${todo.map((c) => c.label.toLowerCase()).join(', ')}.`;
  } else {
    text.textContent = 'Everything this setup needs is here.';
    notice.classList.add('good');
  }
  notice.hidden = false;
}

async function scan() {
  const mine = ++scanning;
  $('checks').replaceChildren(rowOf({ label: 'Checking…', detail: '', status: 'todo' }, true));
  const data = await api(`/api/desktop/hardware?profile=${encodeURIComponent(profile)}`);
  if (mine !== scanning) return;   // a newer pick or scan has started
  if (!data?.success) {
    $('checks').replaceChildren(rowOf({ label: 'Hardware check', detail: data?.message || 'Could not run.', status: 'missing' }));
    return;
  }
  $('checks').replaceChildren(...data.checks.map((c) => rowOf(c)));
  renderNotice(data.checks);
}

function rowOf(check, pending = false) {
  const tr = document.createElement('tr');
  const th = cell('th', check.label);
  th.scope = 'row';
  tr.append(th, cell('td', check.detail, 'found'), pending ? cell('td', '', 'status') : statusCell(check));
  return tr;
}

function select(next) {
  profile = next;
  for (const card of document.querySelectorAll('.card')) {
    card.setAttribute('aria-checked', String(card.dataset.profile === profile));
    card.tabIndex = card.dataset.profile === profile ? 0 : -1;
  }
  $('open-sim').hidden = profile === 'simulation';
  $('notice').hidden = true;
  scan();
}

async function open(simulate) {
  for (const b of [$('open'), $('open-sim')]) b.disabled = true;
  const res = await post('/api/desktop/open', { profile, simulate, remember: $('remember').checked });
  if (res?.success) {
    window.location.href = res.url;
    return;
  }
  $('notice-text').textContent = res?.message || 'Studio could not open this setup.';
  $('notice').hidden = false;
  for (const b of [$('open'), $('open-sim')]) b.disabled = false;
}

function bind() {
  const cards = [...document.querySelectorAll('.card')];
  cards.forEach((card, i) => {
    card.addEventListener('click', () => select(card.dataset.profile));
    card.addEventListener('keydown', (e) => {   // radio group: arrows move the choice
      const step = { ArrowDown: 1, ArrowRight: 1, ArrowUp: -1, ArrowLeft: -1 }[e.key];
      if (!step) return;
      e.preventDefault();
      const next = cards[(i + step + cards.length) % cards.length];
      select(next.dataset.profile);
      next.focus();
    });
  });
  $('rescan').addEventListener('click', scan);
  $('open').addEventListener('click', () => open(false));
  $('open-sim').addEventListener('click', () => open(true));
  $('open-settings').addEventListener('click', () => post('/api/desktop/window', { name: 'settings' }));
}

async function init() {
  bind();
  const info = await api('/api/desktop/info');
  if (info?.settings) {
    profile = info.settings.last_profile;
    $('remember').checked = info.settings.open_last_profile;
  }
  if (info?.lan_url) {
    $('lan-dot').classList.add('warn');
    $('lan-text').textContent = `Other computers can watch, view only, at ${info.lan_url}`;
  }
  select(profile);
}

init();
