// The six SO-101 joints, shared by the controls, the hover help and the 3D view.
// Kinematics fields follow mujoco_env/models/so101/so101_new_calib.xml: `body` is the link the joint turns, `axis`
// its hinge axis in that body's frame, and `reach` the two bodies whose origins span the link it swings. Raising a
// joint's ticks turns `body` positively (right-hand rule) about `axis`: the model's hinge axis times JOINT_DIRECTION
// in mujoco_env/so100_env.py (tests/test_joint_direction.py keeps them in step).
export const JOINTS = [
  { id: 1, name: "Shoulder Pan (Base)", minDeg: -110, maxDeg: 110, defaultDeg: 0, defaultTicks: 2048,
    short: 'shoulder pan', motion: 'pan', axisHelp: 'base yaw: turns the whole arm around the vertical',
    body: 'shoulder', axis: [0, 0, 1], link: 'base' },
  { id: 2, name: "Shoulder Lift (Pitch)", minDeg: -110, maxDeg: 90, defaultDeg: -108, defaultTicks: 820,
    short: 'shoulder lift', motion: 'pitch', axisHelp: 'pitch: tilts the upper arm up and down at the shoulder',
    body: 'upper_arm', axis: [0, 0, 1], reach: ['upper_arm', 'lower_arm'], link: 'upper arm' },
  { id: 3, name: "Elbow Flex (Pitch)", minDeg: -20, maxDeg: 160, defaultDeg: 95, defaultTicks: 3130,
    short: 'elbow flex', motion: 'pitch', axisHelp: 'pitch: bends the forearm at the elbow',
    body: 'lower_arm', axis: [0, 0, 1], reach: ['lower_arm', 'wrist'], link: 'forearm' },
  { id: 4, name: "Wrist Flex (Pitch)", minDeg: -95, maxDeg: 95, defaultDeg: 70, defaultTicks: 2840,
    short: 'wrist flex', motion: 'pitch', axisHelp: 'pitch: tips the gripper up and down at the wrist',
    body: 'wrist', axis: [0, 0, 1], reach: ['wrist', 'gripper'], link: 'wrist' },
  { id: 5, name: "Wrist Roll", minDeg: -160, maxDeg: 160, defaultDeg: 0, defaultTicks: 2048,
    short: 'wrist roll', motion: 'roll', axisHelp: 'roll: twists the gripper around the forearm',
    body: 'gripper', axis: [0, 0, 1], reach: ['wrist', 'gripper'], link: 'gripper' },
  { id: 6, name: "Gripper Pinch", minDeg: 0, maxDeg: 100, defaultDeg: 0, defaultTicks: 1650,
    short: 'gripper', motion: 'grip', axisHelp: 'opens and closes the jaws',
    body: 'moving_jaw_so101_v1', axis: [0, 0, 1], link: 'gripper' },
];

export const DEG_PER_TICK = 360.0 / 4096.0;

export function jointById(id) {
  return JOINTS.find(joint => joint.id === Number(id));
}

// "J1 shoulder pan (base yaw: turns the whole arm around the vertical)"
export function jointTitle(id) {
  const joint = jointById(id);
  return joint ? `J${joint.id} ${joint.short} (${joint.axisHelp})` : `Joint ${id}`;
}
