// Live camera tiles, captured in the browser (macOS blocks camera access for the server process).
// Snapshots are local PNG downloads. Frames leave the page only while a lab block runs (block_cameras.js).

const TILES = [
  { key: 'scene', label: 'Scene' },
  { key: 'wrist', label: 'Wrist' },
];
const STORAGE_PREFIX = 'so101.camera.';
const PREFERRED_LABEL = /icspring/i;
const STALL_MS = 2000;
const OVERLAY_TICK_MS = 1000;
const VIDEO_CONSTRAINTS = { width: { ideal: 640 }, height: { ideal: 480 }, frameRate: { ideal: 30 } };
const DENIED_HELP =
  'Camera access is blocked. In Chrome, click the camera icon at the right of the address bar ' +
  '(or the site icon > Site settings > Camera), choose Allow, then reload.';
const ERROR_TEXT = {
  NotAllowedError: DENIED_HELP,
  NotFoundError: 'Camera not found.',
  OverconstrainedError: 'Camera not found.',
  NotReadableError: 'Camera is busy in another app.',
};
const URL_REVOKE_DELAY_MS = 1000;

const panel = document.getElementById('camera-panel');
const tiles = [];
let enableButton;
let statusLine;
let devices = [];
let lastError = '';

function el(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}

function loadChoice(key) {
  try {
    return JSON.parse(localStorage.getItem(STORAGE_PREFIX + key)) ?? {};
  } catch {
    return {};
  }
}

function saveChoice(tile) {
  const choice = { deviceId: tile.select.value, on: Boolean(tile.stream) };
  localStorage.setItem(STORAGE_PREFIX + tile.key, JSON.stringify(choice));
}

// One line, most urgent first: the last capture error, the shared-camera warning, then the camera count.
function renderStatus() {
  const [scene, wrist] = tiles;
  const shared = Boolean(scene.select.value) && scene.select.value === wrist.select.value;
  let message = hasPermission() ? `${devices.length} camera(s) found.` : 'Allow camera access to see the robot.';
  let tone = '';
  if (!devices.length) message = 'No camera found.';
  if (shared) [message, tone] = ['Scene and Wrist use the same camera.', 'warn'];
  if (lastError) [message, tone] = [lastError, 'bad'];
  statusLine.textContent = message;
  statusLine.dataset.tone = tone;
}

function setOverlay(tile, text, bad = false) {
  tile.overlay.textContent = text;
  tile.overlay.classList.toggle('is-bad', bad);
}

async function init() {
  panel.replaceChildren();
  const head = el('header', 'cam-head');
  head.append(el('h2', 'cam-title', 'Cameras'));
  enableButton = el('button', 'cam-btn cam-btn-primary', 'Enable cameras');
  enableButton.type = 'button';
  enableButton.addEventListener('click', enableCameras);
  head.append(enableButton);
  statusLine = el('p', 'cam-status');
  statusLine.setAttribute('role', 'status');
  const grid = el('div', 'cam-grid');
  for (const spec of TILES) grid.append(buildTile(spec));
  panel.append(head, statusLine, grid);

  if (!navigator.mediaDevices?.getUserMedia) {
    enableButton.disabled = true;
    statusLine.textContent = 'This browser cannot capture cameras here. Open the app in Chrome on localhost.';
    statusLine.dataset.tone = 'bad';
    return;
  }
  navigator.mediaDevices.addEventListener('devicechange', refreshDevices);
  await refreshDevices();
  if (!hasPermission()) return;
  for (const tile of tiles) if (loadChoice(tile.key).on !== false) startTile(tile);
}

function buildTile({ key, label }) {
  const root = el('article', 'cam-tile');
  const frame = el('div', 'cam-frame');
  const video = el('video', 'cam-video');
  Object.assign(video, { autoplay: true, muted: true, playsInline: true });
  const overlay = el('span', 'cam-overlay', 'off');
  frame.append(video, overlay);

  const bar = el('div', 'cam-bar');
  const name = el('span', 'cam-name', label);
  const select = el('select', 'cam-select');
  select.setAttribute('aria-label', `${label} camera`);
  const toggle = el('button', 'cam-btn', 'Start');
  const snap = el('button', 'cam-btn', 'Snapshot');
  toggle.type = snap.type = 'button';
  bar.append(name, select, toggle, snap);
  root.append(frame, bar);

  const tile = { key, label, root, video, overlay, select, toggle, snap, stream: null, timer: 0, attempt: 0 };
  select.addEventListener('change', () => {
    saveChoice(tile);
    if (tile.stream) startTile(tile);
    renderStatus();
  });
  toggle.addEventListener('click', () => (tile.stream ? stopTile(tile, true) : startTile(tile)));
  snap.addEventListener('click', () => snapshot(tile));
  tiles.push(tile);
  updateButtons(tile);
  return root;
}

// The tiles showing a stream right now, for block_cameras.js.
export function liveCameras() {
  return tiles.filter((tile) => tile.stream).map(({ key, video }) => ({ key, video }));
}

function hasPermission() {
  return devices.some((device) => device.label);
}

async function enableCameras() {
  try {
    const probe = await navigator.mediaDevices.getUserMedia({ video: true });
    probe.getTracks().forEach((track) => track.stop());
  } catch (error) {
    reportError(error);
    return;
  }
  lastError = '';
  await refreshDevices();
  for (const tile of tiles) startTile(tile);
}

async function refreshDevices() {
  const all = await navigator.mediaDevices.enumerateDevices();
  devices = all.filter((device) => device.kind === 'videoinput');
  const granted = hasPermission();
  enableButton.hidden = granted;

  const taken = new Set();
  for (const tile of tiles) {
    const chosen = pickDevice(tile, taken);
    taken.add(chosen);
    fillSelect(tile, chosen);
    markUnplugged(tile, granted);
  }
  renderStatus();
}

function pickDevice(tile, taken) {
  const ids = devices.map((device) => device.deviceId);
  const current = tile.select.value || loadChoice(tile.key).deviceId;
  if (current && ids.includes(current)) return current;
  const isFree = (device) => !taken.has(device.deviceId);
  const preferred = devices.filter((device) => PREFERRED_LABEL.test(device.label));
  const free = preferred.find(isFree) ?? preferred[0] ?? devices.find(isFree) ?? devices[0];
  const wasLive = tile.stream || tile.unplugged;
  return current && wasLive ? current : free?.deviceId ?? '';
}

function fillSelect(tile, chosenId) {
  const options = devices.map((device, index) => new Option(device.label || `Camera ${index + 1}`, device.deviceId));
  const missing = chosenId && !devices.some((device) => device.deviceId === chosenId);
  if (missing) options.push(new Option('Disconnected camera', chosenId));
  tile.select.replaceChildren(...options);
  tile.select.value = chosenId;
}

function markUnplugged(tile, granted) {
  const present = devices.some((device) => device.deviceId === tile.select.value);
  if (!present && tile.select.value) {
    stopTile(tile, false);
    tile.unplugged = true;
    setOverlay(tile, 'disconnected', true);
  } else if (tile.unplugged && present && granted) {
    tile.unplugged = false;
    startTile(tile);
  }
  tile.root.classList.toggle('is-unplugged', Boolean(tile.unplugged));
  updateButtons(tile);
}

async function startTile(tile) {
  const deviceId = tile.select.value;
  if (!deviceId || tile.unplugged) return;
  stopTile(tile, false);
  setOverlay(tile, 'starting');
  const attempt = ++tile.attempt;
  let stream;
  try {
    stream = await navigator.mediaDevices.getUserMedia({ video: { ...VIDEO_CONSTRAINTS, deviceId: { exact: deviceId } } });
  } catch (error) {
    if (attempt !== tile.attempt) return;
    setOverlay(tile, 'no signal', true);
    reportError(error, tile);
    return;
  }
  if (attempt !== tile.attempt) {
    stream.getTracks().forEach((track) => track.stop());
    return;
  }
  tile.stream = stream;
  tile.video.srcObject = stream;
  lastError = '';
  renderStatus();
  const [track] = tile.stream.getVideoTracks();
  track.addEventListener('ended', () => setOverlay(tile, 'no signal', true));
  watchFrames(tile);
  saveChoice(tile);
  updateButtons(tile);
}

function stopTile(tile, remember) {
  if (remember) tile.attempt += 1;
  clearInterval(tile.timer);
  tile.stream?.getTracks().forEach((track) => track.stop());
  tile.stream = null;
  tile.video.srcObject = null;
  setOverlay(tile, 'off');
  if (remember) saveChoice(tile);
  updateButtons(tile);
}

// Counts presented frames per tick; without requestVideoFrameCallback only stalls are detected.
function watchFrames(tile) {
  const { video, stream } = tile;
  const countsFrames = 'requestVideoFrameCallback' in HTMLVideoElement.prototype;
  let frames = 0;
  let lastFrameAt = performance.now();
  let lastTime = -1;
  const onFrame = () => {
    if (tile.stream !== stream) return;
    frames += 1;
    lastFrameAt = performance.now();
    video.requestVideoFrameCallback(onFrame);
  };
  if (countsFrames) video.requestVideoFrameCallback(onFrame);

  tile.timer = setInterval(() => {
    const now = performance.now();
    if (!countsFrames && video.currentTime !== lastTime) {
      lastTime = video.currentTime;
      lastFrameAt = now;
    }
    const ended = stream.getVideoTracks().every((track) => track.readyState === 'ended');
    if (ended || now - lastFrameAt > STALL_MS) setOverlay(tile, 'no signal', true);
    else {
      const size = `${video.videoWidth}×${video.videoHeight}`;
      setOverlay(tile, countsFrames ? `${size} · ${frames} fps` : size);
    }
    frames = 0;
  }, OVERLAY_TICK_MS);
}

function updateButtons(tile) {
  tile.toggle.textContent = tile.stream ? 'Stop' : 'Start';
  tile.toggle.setAttribute('aria-pressed', String(Boolean(tile.stream)));
  tile.toggle.disabled = !hasPermission() || Boolean(tile.unplugged);
  tile.snap.disabled = !tile.stream;
  tile.select.disabled = !hasPermission();
}

function reportError(error, tile) {
  const text = ERROR_TEXT[error.name] ?? (error.message || error.name);
  lastError = tile && error.name !== 'NotAllowedError' ? `${tile.label}: ${text}` : text;
  renderStatus();
}

function snapshot(tile) {
  const { video } = tile;
  if (!video.videoWidth) return;
  const canvas = Object.assign(document.createElement('canvas'), { width: video.videoWidth, height: video.videoHeight });
  canvas.getContext('2d').drawImage(video, 0, 0);
  canvas.toBlob((blob) => {
    const url = URL.createObjectURL(blob);
    const stamp = new Date().toISOString().replace(/[:.]/g, '-');
    const link = Object.assign(document.createElement('a'), { href: url, download: `${tile.key}-${stamp}.png` });
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), URL_REVOKE_DELAY_MS);
  }, 'image/png');
}

if (!panel) {
  console.warn('cameras.js: #camera-panel not found; camera tiles not rendered.');
} else {
  init();
}
