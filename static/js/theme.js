// Light/dark theme. index.html's head snippet sets html[data-theme] before first paint; this module
// keeps it in sync, wires the header toggle and announces changes so the 3D view can recolour.
const STORAGE_KEY = 'studio.theme';
const THEME_CHOICES = ['dark', 'light', 'system'];
const DEFAULT_THEME = 'dark';
export const THEME_CHANGED_EVENT = 'studio:theme-changed';

const systemPrefersLight = window.matchMedia('(prefers-color-scheme: light)');

function isThemeChoice(value) {
  return THEME_CHOICES.includes(value);
}

export function getTheme() {
  const stored = localStorage.getItem(STORAGE_KEY);
  return isThemeChoice(stored) ? stored : DEFAULT_THEME;
}

function resolveTheme(choice) {
  if (choice !== 'system') return choice;
  return systemPrefersLight.matches ? 'light' : 'dark';
}

function syncToggle(resolved) {
  const toggle = document.getElementById('btn-theme');
  if (!toggle) return;
  const next = resolved === 'dark' ? 'light' : 'dark';
  toggle.setAttribute('aria-label', `Switch to ${next} theme`);
  toggle.title = `Switch to ${next} theme`;
}

function applyTheme(choice) {
  const resolved = resolveTheme(choice);
  document.documentElement.dataset.theme = resolved;
  syncToggle(resolved);
  window.dispatchEvent(new CustomEvent(THEME_CHANGED_EVENT, { detail: { theme: choice, resolved } }));
}

export function setTheme(choice) {
  if (!isThemeChoice(choice)) {
    throw new RangeError(`Unknown theme "${choice}"; expected one of ${THEME_CHOICES.join(', ')}`);
  }
  localStorage.setItem(STORAGE_KEY, choice);
  applyTheme(choice);
}

systemPrefersLight.addEventListener('change', () => {
  if (getTheme() === 'system') applyTheme('system');
});

document.getElementById('btn-theme')?.addEventListener('click', () => {
  const current = document.documentElement.dataset.theme;
  setTheme(current === 'light' ? 'dark' : 'light');
});

applyTheme(getTheme());
