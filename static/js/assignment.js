// Which USB board plays which arm role, saved on the server (config/arm_assignment.json) so every browser
// and every restart agree. Role keys match the server: "right_leader" is pair A's leader, "left_*" pair B's.

import { PAIR_LABELS, PAIRS_LEFT_TO_RIGHT } from './pairs.js';

export const ASSIGNMENT_CHANGED_EVENT = 'studio:assignment-changed';
const SHORT_SERIAL_CHARS = 6;

export const ROLES = PAIRS_LEFT_TO_RIGHT.flatMap((pair) => ['leader', 'follower'].map((arm) => ({
  key: `${PAIR_LABELS[pair].long.toLowerCase()}_${arm}`,
  pair,
  arm,
  label: `${PAIR_LABELS[pair].long} ${arm}`,
})));

export function roleFor(pair, arm) {
  return ROLES.find((role) => role.pair === pair && role.arm === arm);
}

// macOS lists each adapter as /dev/cu.X and /dev/tty.X; both name the same board.
const deviceName = (port) => port.split('/').pop().replace(/^tty\./, 'cu.');
export const sameBoard = (a, b) => Boolean(a && b) && deviceName(a) === deviceName(b);
export const shortBoard = (port) => `…${port.slice(-SHORT_SERIAL_CHARS)}`;

export function roleHolding(assignment, port) {
  return ROLES.find((role) => sameBoard(assignment[role.key], port));
}

export async function fetchAssignment() {
  const res = await fetch('/api/assignment');
  const data = await res.json();
  if (!data.success) throw new Error(data.message || 'Could not read the arm assignment.');
  return data.assignment;
}

export async function saveAssignment(assignment) {
  const res = await fetch('/api/assignment', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ assignment }),
  });
  const data = await res.json();
  if (!data.success) throw new Error(data.message || `Saving failed (HTTP ${res.status}).`);
  window.dispatchEvent(new CustomEvent(ASSIGNMENT_CHANGED_EVENT, { detail: { assignment: data.assignment } }));
  return data.assignment;
}
