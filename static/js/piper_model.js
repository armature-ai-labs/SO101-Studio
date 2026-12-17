import * as THREE from 'three';

export const PIPER_JOINTS = [
  { id: 1, name: 'Joint 1 · Base Yaw', short: 'J1 Base', minDeg: -150, maxDeg: 150, defaultDeg: 0 },
  { id: 2, name: 'Joint 2 · Shoulder Pitch', short: 'J2 Shoulder', minDeg: 0, maxDeg: 180, defaultDeg: 0 },
  { id: 3, name: 'Joint 3 · Elbow Pitch', short: 'J3 Elbow', minDeg: -170, maxDeg: 0, defaultDeg: 0 },
  { id: 4, name: 'Joint 4 · Forearm Roll', short: 'J4 Forearm', minDeg: -100, maxDeg: 100, defaultDeg: 0 },
  { id: 5, name: 'Joint 5 · Wrist Pitch', short: 'J5 Wrist Pitch', minDeg: -70, maxDeg: 70, defaultDeg: 0 },
  { id: 6, name: 'Joint 6 · Wrist Roll', short: 'J6 Wrist Roll', minDeg: -120, maxDeg: 120, defaultDeg: 0 },
];

export const LEADER_7DOF_JOINTS = [
  { id: 1, key: 'shoulder_pan', name: 'Shoulder Pan (ID 1)', norm: 'm100_100' },
  { id: 2, key: 'shoulder_lift', name: 'Shoulder Lift (ID 2)', norm: 'm100_100' },
  { id: 3, key: 'elbow_flex', name: 'Elbow Flex (ID 3)', norm: 'm100_100' },
  { id: 4, key: 'elbow_roll', name: 'Elbow Roll (ID 4)', norm: 'm100_100' },
  { id: 5, key: 'wrist_flex', name: 'Wrist Flex (ID 5)', norm: 'm100_100' },
  { id: 6, key: 'wrist_roll', name: 'Wrist Roll (ID 6)', norm: 'm100_100' },
  { id: 7, key: 'gripper', name: 'Gripper (ID 7)', norm: '0_100' },
];

// Procedural AgileX Piper articulated 6-DOF + parallel-jaw assembly using Studio materials.
export function buildProceduralPiperArm(primaryMat, accentMat, armKey) {
  const root = new THREE.Group();
  const tag = (mesh) => {
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.userData.armKey = armKey;
    return mesh;
  };

  // Base pedestal
  const base = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.052, 0.058, 0.055, 24), accentMat));
  base.position.y = 0.0275;
  root.add(base);

  // J1: Base Yaw around vertical Y
  const j1 = new THREE.Group();
  j1.position.y = 0.055;
  root.add(j1);
  const turret = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.044, 0.048, 0.068, 20), primaryMat));
  turret.position.y = 0.034;
  j1.add(turret);

  // J2: Shoulder Pitch around X
  const j2 = new THREE.Group();
  j2.position.y = 0.068;
  j1.add(j2);
  const j2Hub = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.034, 0.034, 0.072, 18), accentMat));
  j2Hub.rotation.z = Math.PI / 2;
  j2.add(j2Hub);

  // Upper arm link (0.20 m scaled for Studio viewport framing)
  const upperArm = tag(new THREE.Mesh(new THREE.BoxGeometry(0.036, 0.20, 0.038), primaryMat));
  upperArm.position.y = 0.10;
  j2.add(upperArm);

  // J3: Elbow Pitch around X
  const j3 = new THREE.Group();
  j3.position.y = 0.20;
  j2.add(j3);
  const j3Hub = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.024, 0.024, 0.054, 18), accentMat));
  j3Hub.rotation.z = Math.PI / 2;
  j3.add(j3Hub);

  // Forearm segment 1 -> J4 roll hub
  const forearmBase = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.025, 0.085, 18), primaryMat));
  forearmBase.position.y = 0.0425;
  j3.add(forearmBase);

  // J4: Forearm Roll around Y
  const j4 = new THREE.Group();
  j4.position.y = 0.085;
  j3.add(j4);
  const forearmDistal = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.019, 0.022, 0.10, 18), accentMat));
  forearmDistal.position.y = 0.05;
  j4.add(forearmDistal);

  // J5: Wrist Pitch around X
  const j5 = new THREE.Group();
  j5.position.y = 0.10;
  j4.add(j5);
  const j5Hub = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.048, 16), primaryMat));
  j5Hub.rotation.z = Math.PI / 2;
  j5.add(j5Hub);
  const wristStub = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.021, 0.055, 16), primaryMat));
  wristStub.position.y = 0.0275;
  j5.add(wristStub);

  // J6: Wrist Roll around Y
  const j6 = new THREE.Group();
  j6.position.y = 0.055;
  j5.add(j6);
  const flange = tag(new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.022, 0.022, 18), accentMat));
  flange.position.y = 0.011;
  j6.add(flange);
  const palm = tag(new THREE.Mesh(new THREE.BoxGeometry(0.068, 0.018, 0.028), primaryMat));
  palm.position.y = 0.030;
  j6.add(palm);

  const jawGeo = new THREE.BoxGeometry(0.010, 0.048, 0.020);
  const jawLeft = tag(new THREE.Mesh(jawGeo, accentMat));
  jawLeft.position.set(-0.010, 0.062, 0);
  const jawRight = tag(new THREE.Mesh(jawGeo, accentMat));
  jawRight.position.set(0.010, 0.062, 0);
  j6.add(jawLeft, jawRight);

  const setPose = (jointsRad, gripperM = 0) => {
    if (!jointsRad) return;
    j1.rotation.y = Number(jointsRad[1] ?? jointsRad.joint1 ?? 0);
    // AgileX Piper zero is folded upright/forward; map J2/J3 into intuitive world visualization
    j2.rotation.x = Number(jointsRad[2] ?? jointsRad.joint2 ?? 0) - 0.15;
    j3.rotation.x = Number(jointsRad[3] ?? jointsRad.joint3 ?? 0) + 1.45;
    j4.rotation.y = Number(jointsRad[4] ?? jointsRad.joint4 ?? 0);
    j5.rotation.x = Number(jointsRad[5] ?? jointsRad.joint5 ?? 0);
    j6.rotation.y = Number(jointsRad[6] ?? jointsRad.joint6 ?? 0);
    const halfGap = 0.008 + Math.max(0, Math.min(0.08, Number(gripperM || 0))) * 0.45;
    jawLeft.position.x = -halfGap;
    jawRight.position.x = halfGap;
  };

  setPose({ 1: 0, 2: 0, 3: 0, 4: 0, 5: 0, 6: 0 }, 0);
  return { root, setPose, setMaterials(p, a) {
    [turret, upperArm, forearmBase, j5Hub, wristStub, palm].forEach(m => { m.material = p; });
    [base, j2Hub, j3Hub, forearmDistal, flange, jawLeft, jawRight].forEach(m => { m.material = a; });
  } };
}
