// Full screen for the 3D / physics view (button in its corner, or F) and for each camera tile (double-click).
// Esc leaves full screen; the 3D canvas re-fits on every change.

const VIEWPORT = '.viewport-container';
const MAXIMIZE = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M8 3H5a2 2 0 0 0-2 2v3m18 0V5a2 2 0 0 0-2-2h-3m0 18h3a2 2 0 0 0 2-2v-3M3 16v3a2 2 0 0 0 2 2h3"/></svg>';
const MINIMIZE = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M8 3v3a2 2 0 0 1-2 2H3m18 0h-3a2 2 0 0 1-2-2V3m0 18v-3a2 2 0 0 1 2-2h3M3 16h3a2 2 0 0 1 2 2v3"/></svg>';

function toggle(el) {
  if (document.fullscreenElement) return document.exitFullscreen();
  return el.requestFullscreen?.().catch(err => console.warn('Full screen refused:', err.message));
}

function mountViewportButton() {
  const view = document.querySelector(VIEWPORT);
  if (!view) return;
  const btn = document.createElement('button');
  btn.type = 'button';
  btn.className = 'btn-small btn-outline btn-fullscreen';
  btn.setAttribute('aria-label', 'Full screen 3D view (F)');
  btn.title = 'Full screen 3D view (F). Esc to leave.';
  btn.innerHTML = MAXIMIZE;
  btn.addEventListener('click', () => toggle(view));
  view.append(btn);

  document.addEventListener('fullscreenchange', () => {
    const on = document.fullscreenElement === view;
    btn.innerHTML = on ? MINIMIZE : MAXIMIZE;
    btn.setAttribute('aria-label', on ? 'Leave full screen' : 'Full screen 3D view (F)');
    btn.title = on ? '' : 'Full screen 3D view (F). Esc to leave.';   // no hover text in full screen
  });

  document.addEventListener('keydown', e => {
    const typing = e.target.closest?.('input, select, textarea, [contenteditable]');
    if (e.key.toLowerCase() === 'f' && !typing && !e.metaKey && !e.ctrlKey && !e.altKey) toggle(view);
  });
}

// Full-screen mirror bar: start or stop mirroring on every ready pair at once, with its own E-STOP
// (the header's is hidden in full screen). Pair "A" is the operator's right pair, "B" the left.
const PAIR_SIDES = [['B', 'L'], ['A', 'R']];
const MESSAGE_SHOW_MS = 4000;
const CHECK_PROBLEMS = { leader: 'leader not answering', follower: 'follower not answering or servo error', estop_clear: 'E-stop latched' };

function pairStatus(p) {
  if (!p || !p.leader?.connected || !p.follower?.connected) return { text: 'not connected', usable: false };
  if (p.mirroring) return { text: 'mirroring', usable: true, mirroring: true };
  const r = p.readiness;
  if (r?.ready) return { text: 'ready', usable: true, ready: true };
  const off = Object.keys(r?.aligned ?? {}).filter(j => !r.aligned[j]);
  const failed = Object.keys(r?.checks ?? {}).filter(k => !r.checks[k]);
  if (failed.length) return { text: failed.map(k => CHECK_PROBLEMS[k] ?? k).join(', '), usable: true };
  return { text: `${off.map(j => 'J' + j).join(' ')} off`, usable: true };
}

async function post(url, body) {
  const res = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body ?? {}) });
  return res.json();
}

function mountMirrorBar() {
  const view = document.querySelector(VIEWPORT);
  if (!view) return;
  const bar = document.createElement('div');
  bar.className = 'fs-mirror-bar';
  bar.innerHTML = `
    <span class="fs-pair" data-pair="B"></span>
    <span class="fs-pair" data-pair="A"></span>
    <button type="button" class="btn-small btn-outline fs-mirror-btn" disabled>Mirror both</button>
    <button type="button" class="btn-small btn-red fs-estop-btn">E-STOP</button>
    <span class="fs-msg" role="status"></span>`;
  view.append(bar);

  const btn = bar.querySelector('.fs-mirror-btn');
  const msg = bar.querySelector('.fs-msg');
  let latest = {};
  let flashTimer = 0;
  // Only refusals and unconfirmed stops get words; success shows in the chips.
  const flash = (text) => {
    msg.textContent = text;
    clearTimeout(flashTimer);
    if (text) flashTimer = setTimeout(() => { msg.textContent = ''; }, MESSAGE_SHOW_MS);
  };
  let socket = null;

  const render = () => {
    const statuses = Object.fromEntries(PAIR_SIDES.map(([id]) => [id, pairStatus(latest[id])]));
    for (const [id, side] of PAIR_SIDES) {
      const el = bar.querySelector(`.fs-pair[data-pair="${id}"]`);
      el.textContent = side;
      el.setAttribute('aria-label', `${side === 'L' ? 'Left' : 'Right'} pair: ${statuses[id].text}`);
      el.dataset.state = statuses[id].mirroring ? 'on' : statuses[id].ready ? 'ready' : 'off';
    }
    const anyMirroring = Object.values(statuses).some(s => s.mirroring);
    const anyReady = Object.values(statuses).some(s => s.ready);
    btn.textContent = anyMirroring ? 'Stop mirroring' : 'Mirror both';
    btn.disabled = !anyMirroring && !anyReady;
  };

  btn.addEventListener('click', async () => {
    const stopping = btn.textContent === 'Stop mirroring';
    const targets = PAIR_SIDES.filter(([id]) => stopping ? latest[id]?.mirroring : pairStatus(latest[id]).ready);
    const results = await Promise.all(targets.map(([id, side]) =>
      post('/api/teleoperation/toggle', { pair: id, enable: !stopping }).then(r => ({ ok: r.success, text: `${side}: ${r.message}` }))));
    flash(results.filter(r => !r.ok).map(r => r.text).join('  '));
  });

  bar.querySelector('.fs-estop-btn').addEventListener('click', async () => {
    const r = await post('/api/estop');
    if (!r.success) flash('E-stop sent, but not every arm confirmed: pull the 12 V lead.');
  });

  // Telemetry only while full screen: the main page keeps its own socket the rest of the time.
  document.addEventListener('fullscreenchange', () => {
    const on = document.fullscreenElement === view;
    if (!on) { socket?.close(); socket = null; msg.textContent = ''; return; }
    socket = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws/telemetry`);
    socket.addEventListener('message', e => {
      const data = JSON.parse(e.data);
      if (data.type !== 'telemetry' || !data.pairs) return;
      latest = data.pairs;
      render();
    });
  });
}

// Camera tiles are built by cameras.js at any time, so listen on the document.
document.addEventListener('dblclick', e => {
  const frame = e.target.closest?.('.cam-frame');
  if (frame) toggle(frame);
});

mountViewportButton();
mountMirrorBar();
