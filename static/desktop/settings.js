// Settings window: every control saves on change through /api/desktop/settings (desktop/settings.py checks it).
import { api, post } from './common.js';

const $ = (id) => document.getElementById(id);

function show(section) {
  for (const btn of document.querySelectorAll('.nav button')) {
    if (btn.dataset.section === section) btn.setAttribute('aria-current', 'page');
    else btn.removeAttribute('aria-current');
  }
  for (const pane of document.querySelectorAll('.pane section')) pane.hidden = pane.id !== section;
  $('saved').textContent = '';
}

function fill(settings) {
  for (const input of document.querySelectorAll('[data-setting]')) {
    const value = settings[input.dataset.setting];
    if (input.type === 'checkbox') input.checked = Boolean(value);
    else input.value = value;
  }
}

async function save(input) {
  const key = input.dataset.setting;
  const value = input.type === 'checkbox' ? input.checked : Number(input.value);
  const res = await post('/api/desktop/settings', { changes: { [key]: value } });
  if (res.settings) fill(res.settings);
  $('saved').className = `result ${res.success ? 'good' : 'bad'}`;
  $('saved').textContent = res.success ? 'Saved.' : Object.values(res.refused || {})[0] || res.message || 'Not saved.';
}

async function init() {
  for (const btn of document.querySelectorAll('.nav button')) btn.addEventListener('click', () => show(btn.dataset.section));
  for (const input of document.querySelectorAll('[data-setting]')) input.addEventListener('change', () => save(input));
  $('reveal').addEventListener('click', () => post('/api/desktop/reveal'));
  const info = await api('/api/desktop/info');
  if (!info?.settings) return;
  fill(info.settings);
  $('data-dir').textContent = info.data_dir || 'Only shown on this computer.';
  $('version').textContent = `SO101 Studio ${info.version} · ${info.platform}`;
  $('lan-now').textContent = info.lan_url ? `Watchers can open ${info.lan_url} now.` : 'No other computer can watch this session.';
  if (!info.control) {
    for (const input of document.querySelectorAll('input, button.btn')) input.disabled = true;
  }
}

init();
