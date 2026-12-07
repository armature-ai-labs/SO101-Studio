// While a lab block runs, sends each live camera tile's frames to this computer's server (studio_blocks.py),
// which writes them into the block's MCAP. A frame is dropped, never queued, while the socket is behind.

import { liveCameras } from './cameras.js';

const FRAME_INTERVAL_MS = 100;          // ~10 fps per camera
const FRAME_WIDTH_PX = 640;
const JPEG_QUALITY = 0.8;
const MAX_BUFFERED_BYTES = 512 * 1024;
const RECONNECT_DELAY_MS = 2000;
const HEADER_BYTES = 8;                 // capture time: float64 ms since the epoch, big-endian

const senders = new Map();              // camera key -> { ws, busy, retryAt, canvas }
let timer = 0;

export function setCameraUpload(on) {
  if (on && !timer) timer = setInterval(sendFrames, FRAME_INTERVAL_MS);
  if (on || !timer) return;
  clearInterval(timer);
  timer = 0;
  for (const sender of senders.values()) sender.ws?.close();
  senders.clear();
}

function sendFrames() {
  for (const { key, video } of liveCameras()) {
    const sender = senderFor(key);
    const ready = sender.ws.readyState === WebSocket.OPEN && video.videoWidth;
    if (!ready || sender.busy || sender.ws.bufferedAmount > MAX_BUFFERED_BYTES) continue;
    capture(sender, video);
  }
}

function senderFor(key) {
  let sender = senders.get(key);
  if (!sender) {
    sender = { ws: null, busy: false, retryAt: 0, canvas: document.createElement('canvas') };
    senders.set(key, sender);
  }
  const closed = !sender.ws || sender.ws.readyState === WebSocket.CLOSED;
  if (closed && performance.now() >= sender.retryAt) {
    sender.retryAt = performance.now() + RECONNECT_DELAY_MS;
    const scheme = location.protocol === 'https:' ? 'wss' : 'ws';
    sender.ws = new WebSocket(`${scheme}://${location.host}/ws/blocks/camera?camera=${encodeURIComponent(key)}`);
    sender.ws.binaryType = 'arraybuffer';
  }
  return sender;
}

function capture(sender, video) {
  const { canvas } = sender;
  const scale = Math.min(1, FRAME_WIDTH_PX / video.videoWidth);
  const width = Math.round(video.videoWidth * scale);
  const height = Math.round(video.videoHeight * scale);
  if (canvas.width !== width || canvas.height !== height) Object.assign(canvas, { width, height });
  canvas.getContext('2d').drawImage(video, 0, 0, width, height);
  const capturedMs = performance.timeOrigin + performance.now();
  sender.busy = true;
  canvas.toBlob(async (blob) => {
    try {
      if (!blob || sender.ws.readyState !== WebSocket.OPEN) return;
      const frame = new Uint8Array(HEADER_BYTES + blob.size);
      new DataView(frame.buffer).setFloat64(0, capturedMs);
      frame.set(new Uint8Array(await blob.arrayBuffer()), HEADER_BYTES);
      sender.ws.send(frame);
    } finally {
      sender.busy = false;
    }
  }, 'image/jpeg', JPEG_QUALITY);
}
