// Display names for the two arm pairs. Ids, API values and element ids stay "A"/"B"; from the operator's seat
// pair A is the right pair and pair B the left one.
export const PAIR_LABELS = {
  A: { short: 'R', long: 'Right' },
  B: { short: 'L', long: 'Left' },
};

// Left to right as seen from the operator's seat.
export const PAIRS_LEFT_TO_RIGHT = ['B', 'A'];

// Mid-sentence name, e.g. "right pair".
export function pairName(pair) {
  return `${PAIR_LABELS[pair].long.toLowerCase()} pair`;
}
