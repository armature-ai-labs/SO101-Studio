// Plain-language hover and focus explanations for every control, behind the explainOnHover flag.
// One tooltip element, positioned near the hovered element; event delegation on document, so
// elements app.js re-renders every frame (readiness chips) keep working.

import { getFlag, FLAGS_CHANGED_EVENT } from './settings.js';
import { PAIR_LABELS, pairName } from './pairs.js';
import { jointTitle } from './joints.js';

const FLAG_KEY = 'explainOnHover';
const SHOW_DELAY_MS = 250;
const REFRESH_MS = 200;
const GAP_PX = 6;
const EDGE_PX = 8;
// Elements this big (the 3D canvas, video tiles) get the tooltip at the pointer instead of below them.
const LARGE_ANCHOR_PX = 160;
// These carry a title app.js keeps live (for example "Joint 3 aligned (5° apart)"); it is kept as a "Now:" line.
const LIVE_TITLE_SELECTOR = '.ready-chip, .assign-chip, #btn-toggle-mirror, #btn-toggle-mirror-b';
// app.js clones pair A's connection row for pair B with every id suffixed '-b'.
const PAIR_B_ROW = `.connection-bar[aria-label="${PAIR_LABELS.B.long} pair"]`;

const TICKS = 'ticks (the servo\'s position units, 4096 per turn; 2048 is the middle)';
const COLUMN_HELP = {
  '#': 'Step number, in playback order.',
  Pan: 'Shoulder pan angle for this step, in degrees.',
  Lift: 'Shoulder lift angle for this step, in degrees.',
  Elbow: 'Elbow flex angle for this step, in degrees.',
  Wrist: 'Wrist flex angle for this step, in degrees.',
  Roll: 'Wrist roll angle for this step, in degrees.',
  Grip: 'Gripper angle for this step, in degrees.',
  Time: 'How long playback holds this step before the next, in milliseconds (ms).',
  Act: 'Delete a step.',
};
const VIEW_HELP = {
  Perspective: 'Resets the 3D camera to the default angled view.',
  Front: 'Looks at the arms from the front.',
  Top: 'Looks down at the arms from above.',
  Side: 'Looks at the arms from the side.',
};

const text = (node) => node.textContent.trim();
const jointOf = (node) => node.closest('[id^="servo-card-"], [id^="calib-card-"]')?.id.match(/(\d+)$/)?.[1];

// [selector, explanation]. The innermost hovered element that matches wins; within one element, the first rule.
// An explanation is a string or a function of the matched element.
const RULES = [
  // Header
  ['#hardware-profile-select', 'Hardware profile: switch between two SO-ARM101 pairs and AgileX Piper (CAN) + 7-DOF Feetech Leader. Nothing moves when switching.'],
  ['.brand-badge, .brand-title', 'SO-ARM101 Studio: drive a leader arm (moved by hand) and a follower arm (copies it), with a simulator alongside.'],
  ['.tab-btn[data-tab="tab-calib"]', 'Calibration & Range: record each joint\'s zero point and how far it can move. Start here with a new arm.'],
  ['.tab-btn[data-tab="tab-servos"]', 'Joint Control: move each follower joint yourself with sliders. The real arm moves as you drag.'],
  ['.tab-btn[data-tab="tab-teleop"]', 'Leader-Follower: start mirroring and record demonstrations you make with the leader.'],
  ['.tab-btn[data-tab="tab-ik"]', 'Coordinate (IK): send the follower\'s gripper to an X, Y, Z point. IK (inverse kinematics) works out the joint angles.'],
  ['.tab-btn[data-tab="tab-action"]', 'Action Group: save poses as steps and play them back in order on the follower.'],
  ['.tab-btn[data-tab="tab-mujoco"]', 'MuJoCo Training: let a controller practise in the MuJoCo physics simulator. Simulation only; the real arms never move.'],
  ['.tab-btn[data-tab="tab-tuning"]', 'Servo Tuning & PID: change how stiffly and how strongly each follower motor holds its target.'],
  ['#btn-home-all', 'Moves every follower joint to its folded rest pose. The arm moves at once, so clear the space around it.'],
  ['#btn-estop', 'Stops mirroring and releases both arms\' motors; the arm drops. Stays latched until Reset (in the red banner at the top).'],
  ['#btn-theme', 'Switches between the dark and light theme. Only the look changes.'],
  ['#btn-settings', 'Settings: theme and features you can turn on or off, such as these explanations.'],
  ['#safety-banner button', 'Clears the E-stop so the arms may move again. Motors stay off until you turn torque on or start mirroring.'],
  ['#safety-banner', 'Motion is blocked: the E-stop is latched or mirroring hit a fault. Fix the cause, then press Reset E-stop.'],

  // Connection bar
  ['.label-leader', 'Leader: the arm you move by hand. Its motors stay off while mirroring.'],
  ['.label-follower', 'Follower: the arm that copies the leader using its own motors.'],
  ['#leader-port-select, #leader-port-select-b', 'The USB port the leader arm is plugged into. Pick it before pressing Connect.'],
  ['#follower-port-select, #follower-port-select-b', 'The USB port the follower arm is plugged into. Pick it before pressing Connect.'],
  ['#btn-refresh-ports', 'Rescan: looks for USB ports again. Use it after plugging in an arm.'],
  ['#btn-connect-leader, #btn-connect-leader-b', (node) => text(node) === 'Disconnect'
    ? 'Disconnects the leader and stops mirroring if it is on. Its motors are switched off.'
    : 'Opens the selected port and starts reading the leader\'s six joints. Connecting never moves the arm.'],
  ['#btn-connect-follower, #btn-connect-follower-b', (node) => text(node) === 'Disconnect'
    ? 'Stops mirroring and switches the follower\'s motors off before closing the port; the arm drops, so hold it.'
    : 'Opens the selected port and starts reading the follower\'s six joints. Connecting never moves the arm; its motors stay off.'],
  ['#leader-status, #leader-status-b', 'Leader link: green when the app is talking to the leader over USB.'],
  ['#follower-status, #follower-status-b', 'Follower link: green when the app is talking to the follower over USB.'],
  ['#btn-toggle-mirror, #btn-toggle-mirror-b', (node) => text(node) === 'Disable Mirror'
    ? 'Stops mirroring. The follower keeps its motors on and holds its last pose.'
    : 'The follower copies the leader. Turns on the follower\'s motors. Disabled until every check beside it is green.'],
  ['.ready-chip', (node) => {
    const label = text(node);
    if (label === 'Ldr') return 'Leader answering on all six joints.';
    if (label === 'Flw') return 'Follower answering on all six joints with no servo error (error 32 = overload: a motor pushed too hard for too long).';
    if (label === 'Stop') return 'E-stop latched or a range sweep running. Mirroring stays blocked until it clears.';
    const joint = label.replace(/^J/, '');
    return `${jointTitle(joint)}. Green when leader and follower are within 18°, so the follower won't jump when mirroring starts. Hovering highlights it in the 3D view.`;
  }],
  ['#btn-align-guide, #btn-align-guide-b', 'Opens a live list of how to move this pair\'s leader by hand to match its follower, worst joint first, with arrows on the leader in the 3D view. Nothing moves from here.'],
  ['.align-panel li', 'One joint: which way to move the leader and roughly how far. Within 18° counts as aligned.'],
  ['#mirror-readiness, #mirror-readiness-b', 'Pre-flight checks for mirroring. All must be green before Enable Mirror works.'],
  ['#btn-add-pair-b', `Shows a second row for the ${pairName('B')} of leader and follower arms. Nothing connects until you press its Connect.`],
  ['#btn-hide-pair-b', `Hides the ${pairName('B')}'s row. It does not disconnect its arms.`],
  ['#btn-select-pair-a, #btn-select-pair-b', (node) => `Makes the tabs below control the ${text(node).toLowerCase()} pair: sliders, mirroring, recording and tuning act on its arms. Nothing moves.`],
  ['.sidebar-panel > .row:has(#btn-select-pair-a) > .field-label', 'Which arm pair the tabs below control.'],
  ['.assign-chip', 'This port is not the board saved for this arm in Settings > Arm assignment, or that board is unplugged. Connect asks first before opening a board saved as another arm.'],
  ['#latency-badge, #latency-badge-b', 'Latency: how long one read-the-leader, move-the-follower cycle takes, in milliseconds (ms). Lower means closer tracking.'],

  // Settings > Arm assignment
  ['.assign-select', (node) => `Which USB board is the ${text(node.closest('.assign-row').querySelector('.assign-label')).toLowerCase()}. Each connection row starts on its saved board. Changes count only after Save.`],
  ['.assign-missing', 'The saved board is not plugged in right now. Plug it in, or pick another board.'],
  ['.assign-identify', 'Reads every USB board for 8 seconds while you move one arm by hand, then shows which board moved. Read only: no motor moves or stiffens.'],
  ['.assign-to', 'Puts the board that moved in this row and takes it off any other row. Press Save to keep it.'],
  ['.assign-save', 'Saves the assignment on this computer, for every browser and restart. Rows that are not connected switch to their saved boards; nothing connects.'],
  ['.assign-connect-all', 'Connects all four saved boards one after another and lists each result. Connecting only reads the arms; nothing moves.'],

  // 3D view and HUD
  ['.overlay-card:has(#ee-x) > strong', 'End-effector pose (FK): where the gripper tip is, in metres from the base. FK (forward kinematics) computes it from the joint angles.'],
  ['#ee-x, .overlay-card > div:has(#ee-x)', 'X: how far the gripper tip is left (−) or right (+) of the base, in metres.'],
  ['#ee-y, .overlay-card > div:has(#ee-y)', 'Y: how far the gripper tip is in front of the base, in metres.'],
  ['#ee-z, .overlay-card > div:has(#ee-z)', 'Z: how high the gripper tip is, in metres.'],
  ['.overlay-card:has(#hud-task-name) > strong', 'Live numbers from the MuJoCo physics simulator. It runs beside the real arms and never moves them.'],
  ['#hud-task-name, .overlay-card > div:has(#hud-task-name)', 'The simulator task picked on the MuJoCo Training tab.'],
  ['#hud-tracking-mse, .overlay-card > div:has(#hud-tracking-mse)', 'Tracking MSE: average squared joint error between the simulated arm and its target, in degrees squared. Lower is better.'],
  ['#hud-dist, .overlay-card > div:has(#hud-dist)', 'Target Dist: how far the simulated gripper is from the target ball, in metres.'],
  ['.viewport-controls button', (node) => `${VIEW_HELP[text(node)] ?? 'Changes the 3D camera angle.'} Only the view changes; the arms don't move.`],
  ['.btn-fullscreen', 'Shows the 3D view full screen (shortcut: F). Esc leaves full screen.'],
  ['#canvas3d', `3D view. Drag empty space to rotate, scroll to zoom. Drag an arm to place it in the view (5 cm grid, Shift for free); click it to switch solid / see-through. ${PAIR_LABELS.B.long} pair arms appear once connected; the tag above each arm says its side (${PAIR_LABELS.B.short} or ${PAIR_LABELS.A.short}). Right-click an arm to hide it; drag a board edge or corner to resize the board. The real arms never move from here.`],

  // Cameras
  ['.cam-title', 'Cameras: live video from USB cameras, shown only in this browser. Nothing is uploaded.'],
  ['.cam-btn-primary', 'Asks the browser for camera permission, then starts both tiles.'],
  ['.cam-status', 'Camera status: how many cameras were found, or what went wrong.'],
  ['.cam-name', (node) => text(node) === 'Wrist'
    ? 'Wrist camera: usually mounted near the gripper, to see what it grabs.'
    : 'Scene camera: a view of the whole workspace.'],
  ['.cam-select', 'Which camera feeds this tile. Your choice is remembered in this browser.'],
  ['.cam-bar .cam-btn', (node) => text(node) === 'Snapshot'
    ? 'Saves the current frame as a PNG to your Downloads. It stays on this computer.'
    : 'Starts or stops this camera\'s video.'],
  ['.cam-overlay', 'Video size and frames per second (fps). "no signal" means frames stopped arriving.'],
  ['.cam-frame', 'Live video from this camera. Double-click for full screen; Esc leaves.'],

  // Joint cards (Calibration and Joint Control)
  ['.servo-id-badge', 'Servo ID: the address of this joint\'s motor on the arm\'s shared cable (1 = base, 6 = gripper).'],
  ['.servo-name', (node) => `${jointTitle(jointOf(node))}.`],

  // Tab: Calibration & Range
  ['#tab-calib .pane-title', 'Calibration: teach the app each joint\'s zero point and how far it can move.'],
  ['#tab-calib .pane-header .status-pill', 'Do this step first on a new or rebuilt arm.'],
  ['.servo-card:has(#btn-zero-calib) .card-title, .servo-card:has(#btn-zero-calib) .card-text', 'Zero point: the pose the app treats as 0° for every joint. Pose the follower upright first.'],
  ['#btn-zero-calib', 'Records the current pose as each joint\'s zero (software only). Nothing moves and nothing is written to the servos.'],
  ['.servo-card:has(#btn-start-range-sweep) .card-title, .servo-card:has(#btn-start-range-sweep) .card-text', 'Range sweep: you move each joint by hand to both ends so the app learns its limits.'],
  ['#btn-start-range-sweep', 'Both arms go limp so you can move each joint to its limits; hold them first.'],
  ['#btn-stop-range-sweep', 'Ends the sweep and keeps the limits. The follower\'s motors switch back on and hold its current pose.'],
  ['.row:has(> .row > #btn-calib-arm-follower) > .field-label', 'Which arm\'s live readings the six cards below show.'],
  ['#btn-calib-arm-follower', 'Shows the follower\'s readings in the cards below. Display only; nothing moves.'],
  ['#btn-calib-arm-leader', 'Shows the leader\'s readings in the cards below. Display only; nothing moves.'],
  ['.metric-item:has([id^="calib-pos-"])', `Current: this joint's live position in ${TICKS}.`],
  ['.metric-item:has([id^="calib-off-"])', 'Offset: ticks added so this joint reads 2048 (0°) at the recorded zero pose.'],
  ['span:has(> [id^="calib-min-"])', 'Min limit: the lowest position seen during the range sweep, in ticks.'],
  ['span:has(> [id^="calib-max-"])', 'Max limit: the highest position seen during the range sweep, in ticks.'],
  ['span:has(> [id^="calib-span-"])', 'Span: max minus min, in ticks (4096 ticks = one full turn).'],
  ['div:has(> [id^="calib-bar-"])', 'Where this joint sits between its min and max limits right now.'],
  ['#btn-save-calib', 'Saves the zero points and limits to a file on this computer so they survive a restart. Nothing moves; the servos\' own memory (EEPROM) is not changed.'],

  // Tab: Joint Control
  ['#tab-servos .pane-title', 'Direct servo control: move each follower joint yourself. STS3215 is the motor model inside the SO-101.'],
  ['#btn-torque-all-on', 'Switches on all six follower motors so the arm holds stiffly. A joint whose last target differs from its pose can snap to it.'],
  ['#btn-torque-all-off', 'Switches off all six follower motors; the arm goes limp and drops, so hold it.'],
  ['.metric-item:has([id^="servo-pos-"])', `Pos: this joint's position in ${TICKS}.`],
  ['.metric-item:has([id^="servo-ang-"])', 'Ang: the same position in degrees from the middle (0°).'],
  ['#servo-container .servo-metrics .metric-item:nth-child(3)', 'Spd: joint speed. Not reported in this version, so it reads 0.'],
  ['#servo-container .servo-metrics .metric-item:nth-child(4)', 'Acc: joint acceleration. Not reported in this version, so it reads 0.'],
  ['.servo-slider[id^="servo-slider-"]', (node) => `${jointTitle(jointOf(node))}. Drag to move this follower joint. The real arm moves as you drag; refused while the E-stop is latched.`],
  ['.nudge-btn', (node) => `Moves this follower joint by ${node.dataset.delta}°. The real arm moves.`],
  ['.servo-footer > span', 'Range: the angles this slider allows for the joint, in degrees.'],
  ['.torque-btn', 'Switches this one follower motor on (holds) or off (goes limp). Off lets the joint drop under gravity.'],

  // Tab: Leader-Follower
  ['#tab-teleop .pane-title, #tab-teleop .card-title, #tab-teleop .card-text', 'Leader-follower: you move the leader by hand and the follower copies it in real time.'],
  ['#btn-big-mirror', (node) => text(node).startsWith('Stop')
    ? 'Stops mirroring. The follower keeps its motors on and holds its last pose.'
    : 'Same as Enable Mirror: the follower copies the leader. Refused unless every readiness check is green.'],
  ['#btn-record-trajectory', (node) => text(node).includes('Stop')
    ? 'Stops recording and hands the demonstration to the simulator for imitation training.'
    : 'Records joint positions while mirroring, so you can export them as a demonstration. Records nothing unless mirroring is on.'],
  ['.metric-box:has(#teleop-latency-val)', 'Sync latency: how long one read-the-leader, move-the-follower cycle takes, in milliseconds (ms).'],
  ['.metric-box:has(#teleop-recorded-count)', 'Recorded steps: how many position samples the current recording holds.'],
  ['.metric-box:has(#leader-torque-status)', 'Leader torque: while mirroring, the leader\'s motors are off so you can move it by hand. A reminder, not a live reading.'],
  ['.metric-box:has(#follower-torque-status)', 'Follower torque: while mirroring, the follower\'s motors are on so it can copy the leader. A reminder, not a live reading.'],
  ['#btn-export-lerobot', 'Downloads the recorded demonstration as a JSON file, for training with tools such as Hugging Face LeRobot.'],

  // Tab: Coordinate (IK)
  ['#tab-ik .pane-title', 'Coordinate control: give a point in space and the app works out the joint angles (inverse kinematics, IK).'],
  ['.servo-card:has(#ik-in-x) .card-title', 'Target point for the gripper tip, in metres from the arm\'s base.'],
  ['#ik-in-x, label:has(#ik-in-x) .field-label', 'Target X: left (−) or right (+) of the base, in metres.'],
  ['#ik-in-y, label:has(#ik-in-y) .field-label', 'Target Y: distance in front of the base, in metres.'],
  ['#ik-in-z, label:has(#ik-in-z) .field-label', 'Target Z: height of the gripper tip, in metres.'],
  ['#btn-send-ik-coord', 'Moves the follower so its gripper reaches the target point. The real arm moves at once, so check the path is clear.'],
  ['.servo-card:has(.ik-jog-btn) > .card-title', 'Jogging: nudge the gripper one small step in a direction.'],
  ['.ik-jog-btn', (node) => `Nudges the follower's gripper ${text(node)} by the step size. The real arm moves; the step is approximate.`],
  ['.step-size-btn, .row:has(> .row > .step-size-btn) > .field-label', 'Step size: how far each jog button moves the gripper (mm = millimetres).'],
  ['#ik-gripper-slider, #ik-gripper-val, .servo-card:has(#ik-gripper-slider) .card-title', 'Gripper: drag to open or close the follower\'s gripper, in degrees. The real gripper moves.'],

  // Tab: Action Group
  ['#tab-action .pane-title', 'Action group: a list of saved poses the follower plays back in order.'],
  ['#btn-add-action-step', 'Saves the follower\'s current joint angles as a new step, held for 1 second on playback.'],
  ['.action-table th', (node) => COLUMN_HELP[text(node)] ?? 'Column of the step list.'],
  ['.del-step-btn', 'Deletes this step from the list. Nothing moves.'],
  ['#action-steps-body tr', 'A saved pose. Clicking the row moves the follower to it at once.'],
  ['#btn-play-action-group', 'Moves the follower through every step in order. The real arm moves; keep clear and keep E-STOP in reach.'],
  ['#btn-stop-action-group', 'Not wired up yet: it does not stop playback. Use E-STOP to halt the arm.'],
  ['#btn-clear-action-group', 'Deletes every step in the list. Save JSON first to keep them.'],
  ['label:has(#input-load-action)', 'Loads a step list from a JSON file, replacing the current one. Nothing moves until you run it.'],
  ['#btn-save-action-group', 'Downloads the step list as a JSON file you can load later.'],

  // Tab: MuJoCo Training
  ['#tab-mujoco .pane-title', 'MuJoCo training: a physics simulator where a policy (the learned controller) practises. The real arms never move here.'],
  ['#training-badge', 'Training status: IDLE (not started), TRAINING, or paused.'],
  ['#rl-task-select, .servo-card:has(#rl-task-select) .card-title', 'Which task the simulated arm learns: follow your recorded demonstration, reach a point, or pick and place a cube.'],
  ['.metric-box:has(#m-episode)', 'Episode: how many practice attempts the simulator has run.'],
  ['.metric-box:has(#m-success-rate)', 'Success rate: share of recent episodes that reached the goal.'],
  ['.metric-box:has(#m-mse)', 'Tracking MSE: average squared joint error against the target motion, in degrees squared. Lower is better.'],
  ['.metric-box:has(#m-reward)', 'Episode reward: the score for the latest attempt. Higher means closer to the goal.'],
  ['.chart-box', 'Reward for each of the last 25 episodes. A rising line means the policy is learning.'],
  ['#btn-start-train', 'Starts or resumes training in the simulator. Uses this computer\'s processor; the real arms don\'t move.'],
  ['#btn-stop-train', 'Pauses training and keeps its progress.'],
  ['#btn-reset-train', 'Throws away training progress and starts again from scratch.'],

  // Tab: Servo Tuning & PID
  ['#tab-tuning .pane-title', 'Servo tuning: change how one follower motor responds. Writes go to the follower only.'],
  ['#tuning-servo-select, .servo-card:has(#tuning-servo-select) .card-title', 'Which follower joint the settings below apply to. The fields show this page\'s last values, not a reading from the servo.'],
  ['.servo-card:has(#tune-p) > .card-title', 'PID: the loop that drives a motor to its target. P pushes toward it, D damps overshoot, I removes leftover error.'],
  ['#tune-p, #tune-p-val, .row:has(> .row > #tune-p) > .field-label', 'P (proportional gain): how hard the motor pushes toward its target. Higher is stiffer and faster but can shake. Default 32.'],
  ['#tune-d, #tune-d-val, .row:has(> .row > #tune-d) > .field-label', 'D (derivative gain): damping that slows the motor near its target to stop overshoot. Too much makes it sluggish or buzzy.'],
  ['#tune-i, #tune-i-val, .row:has(> .row > #tune-i) > .field-label', 'I (integral gain): slowly removes a small steady error, such as sag under gravity. Too much causes slow swinging. Usually 0.'],
  ['.servo-card:has(#tune-max-torque) > .card-title', 'Limits that stop a motor pushing too hard and overheating.'],
  ['#tune-overload-limit, .row:has(> #tune-overload-limit) > .field-label', 'Overload limit: torque, as a percent of full, that counts as overload. Saved in the app only; not sent to the servo in this version.'],
  ['#tune-trigger-time, .row:has(> #tune-trigger-time) > .field-label', 'Trigger time: how long an overload must last before protection trips, in steps of 10 ms. Not sent to the servo in this version.'],
  ['#tune-max-torque, .row:has(> #tune-max-torque) > .field-label', 'Max torque: the strongest this motor may push, 0 to 1000 (1000 = full strength). Lower is gentler on hands and gears but may not lift loads.'],
  ['.servo-card:has(#tune-offset) > .card-title', 'Zero offset: shifts where this joint reads its middle (2048 ticks).'],
  ['#tune-offset, .row:has(> #tune-offset) > .field-label', `Zero offset, in ${TICKS}. Saved in the app only; not written to the servo in this version.`],
  ['#btn-apply-tuning', 'Sends P, I, D and max torque to the selected follower servo (and the simulator). Takes effect at once and changes how that joint moves.'],
  ['#btn-read-tuning', 'Not wired up yet: it does nothing.'],

  // Footer
  ['#ws-status', 'Live link between this page and the Studio server. "Reconnecting" means readings are stale and buttons may not reach the arms.'],
  ['.footer-items > span:first-child', 'The physics simulator running beside the real arms.'],
  ['.footer-items > span:last-child', 'Arm model and its motors: Feetech STS3215 servos on a 1 Mbps serial cable.'],

  // AgileX Piper + 7-DOF Leader
  ['#piper-can-badge', 'Live CAN bus frequency, controller mode, and error code from AgileX Piper.'],
  ['#btn-piper-view-follower', 'Shows live AgileX Piper joint degrees, radians, and zero-alignment bars below. Display only; nothing moves.'],
  ['#btn-piper-view-leader', 'Shows the 7-DOF Feetech leader ticks, normalized range, and sweep calibration below. Display only; nothing moves.'],
  ['#btn-piper-clear-err', 'Sends JointConfig(clear_err=0xAE) to clear Piper joint fault codes.'],
  ['#btn-piper-zero-all', 'Writes permanent mechanical zero offsets (0xAE) to Piper flash for joints 1–6. Only run when joints are aligned to zero marks (<= 5°).'],
  ['#btn-piper-zero-one', 'Writes permanent mechanical zero offset (0xAE) to Piper flash for the selected joint only.'],
  ['#btn-piper-ldr-neutral', 'Records the current 7-DOF leader pose as its software neutral tick reference. Nothing is written to servo EEPROM.'],
  ['#btn-piper-ldr-sweep-start', 'Starts recording min/max tick limits while you move all 7 leader joints by hand.'],
  ['#btn-piper-ldr-sweep-stop', 'Stops recording the 7-DOF leader range sweep and applies the measured min/max bounds.'],
  ['#btn-piper-ldr-save', 'Saves the 7-DOF leader neutral pose and min/max ranges to config/piper_leader_calibration.json.'],
  ['#btn-piper-enable', 'Enables AgileX Piper motors and switches into CAN MOVE_J position mode at the selected speed.'],
  ['#btn-piper-disable', 'Disables AgileX Piper motors; the arm drops under gravity, so support it first.'],
  ['#btn-piper-teleop-toggle', 'Starts or stops live 7-DOF Leader -> AgileX Piper teleoperation with a 2.0s soft-start ramp and EMA smoothing.'],
  ['.piper-zero-track', 'Live joint offset from 0° (-180° to +180°). Green means within ±2° of mechanical zero; amber means within ±10°.'],
];

const tip = document.createElement('div');
tip.id = 'explain-tip';
tip.className = 'explain-tip';
tip.setAttribute('role', 'tooltip');
tip.hidden = true;
const tipMain = document.createElement('span');
const tipLive = document.createElement('span');
tipLive.className = 'explain-live';
tip.append(tipMain, tipLive);
document.body.append(tip);

let anchor = null;        // element the tooltip is showing for
let pending = null;       // element waiting out SHOW_DELAY_MS
let showTimer = 0;
let refreshTimer = 0;
let viaPointer = false;
let pointer = { x: 0, y: 0 };

function findAnchor(target) {
  for (let node = target instanceof Element ? target : null; node && node !== document.body; node = node.parentElement) {
    if (node === tip) return null;
    if (RULES.some(([selector]) => node.matches(selector))) return node;
  }
  return null;
}

function explanationFor(node) {
  const [, explain] = RULES.find(([selector]) => node.matches(selector));
  const explanation = typeof explain === 'function' ? explain(node) : explain;
  return node.closest(PAIR_B_ROW) ? `${PAIR_LABELS.B.long} pair. ${explanation}` : explanation;
}

// Native titles would double up with the tooltip: park them while shown, give them back on hide.
function takeNativeTitle(node) {
  if (!node.hasAttribute('title')) return node.dataset.explainTitle ?? '';
  node.dataset.explainTitle = node.getAttribute('title');
  node.removeAttribute('title');
  return node.dataset.explainTitle;
}

function restoreNativeTitle(node) {
  if (!('explainTitle' in node.dataset)) return;
  if (!node.hasAttribute('title')) node.setAttribute('title', node.dataset.explainTitle);
  delete node.dataset.explainTitle;
}

function render() {
  const liveTitle = takeNativeTitle(anchor);
  tipMain.textContent = explanationFor(anchor);
  const showLive = anchor.matches(LIVE_TITLE_SELECTOR) && liveTitle;
  tipLive.textContent = showLive ? `Now: ${liveTitle}` : '';
  tipLive.hidden = !showLive;
  place();
}

function place() {
  const rect = anchor.getBoundingClientRect();
  const large = rect.height > LARGE_ANCHOR_PX || rect.width > window.innerWidth / 2;
  const box = viaPointer && large
    ? { left: pointer.x, right: pointer.x, top: pointer.y, bottom: pointer.y + 16, width: 0 }
    : rect;
  const { width, height } = tip.getBoundingClientRect();
  const maxLeft = window.innerWidth - width - EDGE_PX;
  const maxTop = window.innerHeight - height - EDGE_PX;
  let top = box.bottom + GAP_PX;
  if (top > maxTop) top = box.top - GAP_PX - height;
  const left = box.left + box.width / 2 - width / 2;
  tip.style.left = `${Math.max(EDGE_PX, Math.min(left, maxLeft))}px`;
  tip.style.top = `${Math.max(EDGE_PX, Math.min(top, maxTop))}px`;
}

// app.js replaces some elements every frame; follow the replacement under the pointer or focus.
function refresh() {
  if (!anchor.isConnected) {
    const replacement = viaPointer
      ? findAnchor(document.elementFromPoint(pointer.x, pointer.y))
      : findAnchor(document.activeElement);
    if (!replacement) return hide();
    anchor = replacement;
  }
  render();
}

function show(node) {
  if (anchor && anchor !== node) release();
  anchor = node;
  // A modal dialog sits in the top layer: the tip must live inside it to be seen above the backdrop.
  const host = node.closest('dialog[open]') ?? document.body;
  if (tip.parentElement !== host) {
    host.append(tip);
    if (host !== document.body) host.addEventListener('close', hide, { once: true });
  }
  const describedBy = (node.getAttribute('aria-describedby') ?? '').split(' ').filter(Boolean);
  if (!describedBy.includes(tip.id)) node.setAttribute('aria-describedby', [...describedBy, tip.id].join(' '));
  tip.hidden = false;
  render();
  clearInterval(refreshTimer);
  refreshTimer = setInterval(refresh, REFRESH_MS);
}

function release() {
  restoreNativeTitle(anchor);
  const describedBy = (anchor.getAttribute('aria-describedby') ?? '').split(' ').filter((id) => id && id !== tip.id);
  if (describedBy.length) anchor.setAttribute('aria-describedby', describedBy.join(' '));
  else anchor.removeAttribute('aria-describedby');
}

function hide() {
  clearTimeout(showTimer);
  clearInterval(refreshTimer);
  pending = null;
  if (anchor) release();
  anchor = null;
  tip.hidden = true;
}

// No tips in full screen (the 3D view's own, or the browser's): a resting cursor kept one up over the view.
const browserFullscreen = window.matchMedia('(display-mode: fullscreen)');
const inFullscreen = () => Boolean(document.fullscreenElement) || browserFullscreen.matches;

function request(node, fromPointer) {
  if (!getFlag(FLAG_KEY) || inFullscreen()) return hide();
  if (!node) return hide();
  viaPointer = fromPointer;
  if (node === anchor || node === pending) return;
  // A re-render replaced the pending element: keep the running delay, or chips redrawn every frame never show.
  if (pending && !pending.isConnected) {
    pending = node;
    return;
  }
  clearTimeout(showTimer);
  // Moving between explained elements swaps at once; the delay only guards the first appearance.
  if (anchor) return show(node);
  pending = node;
  showTimer = setTimeout(() => {
    const replacement = viaPointer ? findAnchor(document.elementFromPoint(pointer.x, pointer.y)) : null;
    const current = pending.isConnected ? pending : replacement;
    pending = null;
    if (current) show(current);
  }, SHOW_DELAY_MS);
}

document.addEventListener('mouseover', (event) => {
  pointer = { x: event.clientX, y: event.clientY };
  request(findAnchor(event.target), true);
});
document.addEventListener('mousemove', (event) => {
  pointer = { x: event.clientX, y: event.clientY };
});
document.addEventListener('mouseout', (event) => {
  if (!event.relatedTarget) hide();
});
document.addEventListener('focusin', (event) => request(findAnchor(event.target), false));
document.addEventListener('focusout', (event) => {
  if (!viaPointer && event.target === anchor) hide();
});
document.addEventListener('keydown', (event) => {
  if (event.key === 'Escape') hide();
});
document.addEventListener('scroll', hide, true);
window.addEventListener(FLAGS_CHANGED_EVENT, (event) => {
  if (event.detail.key === FLAG_KEY && !event.detail.value) hide();
});

document.addEventListener('fullscreenchange', hide);
browserFullscreen.addEventListener('change', hide);
