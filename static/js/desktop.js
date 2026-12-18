// Desktop app only (a plain browser gets 404 from /api/desktop/info and nothing here runs).
// Esc presses the E-STOP button, so the press reports every arm's release exactly like a click,
// unless a dialog is open, where Esc keeps its usual job of closing it.
async function initDesktop() {
  let info;
  try {
    const res = await fetch('/api/desktop/info');
    if (!res.ok) return;
    info = await res.json();
  } catch {
    return;
  }
  if (!info?.desktop || !info.control) return;
  document.documentElement.dataset.desktop = 'true';
  let escOn = Boolean(info.settings?.esc_estop);

  document.addEventListener('keydown', (e) => {
    if (e.key !== 'Escape' || !escOn || e.repeat) return;
    if (document.querySelector('dialog[open], [aria-modal="true"]:not([hidden])')) return;
    const button = document.getElementById('btn-estop');
    if (!button) return;
    e.preventDefault();
    button.click();
  }, true);

  // The Settings window may change the Esc setting while this window is open.
  document.addEventListener('visibilitychange', async () => {
    if (document.visibilityState !== 'visible') return;
    try {
      const fresh = await (await fetch('/api/desktop/info')).json();
      escOn = Boolean(fresh.settings?.esc_estop);
    } catch { /* keep the last known value */ }
  });
}

initDesktop();
