// Fix-it screen for one hardware check: what's wrong, the exact command, and a button where Studio can run it.
import { api, post } from './common.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(window.location.search);
const profile = params.get('profile') || 'piper_7dof';
const checkId = params.get('check');

const COPY = {
  can: {
    title: (c) => 'The CAN link to the Piper is switched off',
    lead: (c) => `Studio found the adapter as ${c.fix.iface}, but Linux hasn't brought it up yet. This needs administrator rights once per boot, so Studio asks rather than doing it silently.`,
    run: (c) => `Bring ${c.fix.iface} up (asks for your password)`,
  },
  serial_permission: {
    title: () => "This user can't open the arm boards",
    lead: (c) => `${c.detail} On Linux, serial boards belong to the dialout group: add yourself once, then log in again.`,
  },
  sdk: {
    title: () => "The Piper SDK isn't installed",
    lead: () => 'Studio talks to the Piper through piper_sdk. The desktop app bundles it; this only happens when running Studio from source.',
  },
};

function others(checks) {
  $('others').replaceChildren(...checks.filter((c) => c.id !== checkId).map((c) => {
    const item = document.createElement('div');
    item.className = 'item';
    const dot = document.createElement('span');
    dot.className = c.status === 'ok' ? 'dot' : 'dot warn';
    const label = document.createElement('span');
    label.className = 'label';
    label.textContent = `${c.label} · ${c.detail}`;
    const st = document.createElement('span');
    st.className = `st-${c.status}`;
    st.textContent = { ok: 'OK', todo: 'To do', missing: 'Missing', fix: 'Fix' }[c.status];
    item.append(dot, label, st);
    return item;
  }));
}

async function load() {
  const data = await api(`/api/desktop/hardware?profile=${encodeURIComponent(profile)}`);
  const checks = data?.checks || [];
  const check = checks.find((c) => c.id === checkId);
  const fixes = checks.filter((c) => c.status === 'fix').length;
  others(checks);
  if (!check || check.status !== 'fix') {
    $('kicker').textContent = 'Hardware check';
    $('title').textContent = check ? `${check.label}: sorted` : 'Nothing to fix here';
    $('lead').textContent = 'Go back to the start window to open Studio.';
    $('box').hidden = true;
    return;
  }
  const copy = COPY[check.id] || { title: () => check.label, lead: () => check.detail };
  $('kicker').textContent = `${fixes} thing${fixes === 1 ? '' : 's'} to fix before this setup can connect`;
  $('title').textContent = copy.title(check);
  $('lead').textContent = copy.lead(check);
  $('command').textContent = check.fix.command;
  $('after').textContent = check.fix.after || '';
  const canRun = check.fix.kind === 'can_up';
  $('box-kicker').textContent = canRun ? 'Run this, or let Studio run it for you' : 'Run this in a terminal';
  $('run').hidden = !canRun;
  if (canRun) $('run').textContent = copy.run(check);
  $('run').onclick = async () => {
    $('run').disabled = true;
    $('result').className = 'result';
    $('result').textContent = 'Waiting for the password prompt…';
    const res = await post('/api/desktop/fix', { kind: 'can_up', iface: check.fix.iface });
    $('result').className = `result ${res.success ? 'good' : 'bad'}`;
    $('result').textContent = res.message;
    $('run').disabled = false;
    if (res.success) setTimeout(load, 600);
  };
  $('box').hidden = false;
}

$('copy').addEventListener('click', async () => {
  try {
    await navigator.clipboard.writeText($('command').textContent);
    $('result').className = 'result good';
    $('result').textContent = 'Copied.';
  } catch {
    $('result').className = 'result bad';
    $('result').textContent = 'Copy failed: select the command and copy it by hand.';
  }
});
$('again').addEventListener('click', load);

api('/api/desktop/info').then((info) => {
  $('platform-note').textContent = info?.platform === 'Darwin'
    ? 'On macOS the USB driver for the candleLight adapter is bundled with the app.'
    : '';
});
load();
