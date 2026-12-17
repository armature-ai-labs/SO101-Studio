import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { STLLoader } from 'three/addons/STLLoader.js';
import { THEME_CHANGED_EVENT } from './theme.js';
import { PAIR_LABELS, pairName } from './pairs.js';
import { jointById } from './joints.js';
import { SO101_PARTS } from './so101_parts.js';
import { buildProceduralPiperArm } from './piper_model.js';
import { openSceneMenu } from './scene_menu.js';

const CLICK_SLOP_PX = 5;
const RENDER_FPS = 30;
const RENDER_INTERVAL_MS = 1000 / RENDER_FPS;
const SNAP_GRID_M = 0.05;
const MESH_DIR = '/assets/meshes/so101';
const ARM_BODIES = [...new Set(SO101_PARTS.map(part => part.body))];
const RISER_SIZE_M = 0.14;
// Everything the user sets in the 3D view: arm placements, solid/see-through, hidden arms, board size, camera, preset.
// v2: the default arm spots and board changed, so placements saved under the old 'studio.layout' would overlap.
const VIEW_STORAGE_KEY = 'studio.view.v2';
const CAMERA_SAVE_DELAY_MS = 300;
// Riser spots from the operator's seat, left to right: L follower, R follower, a gap, L leader, R leader.
// Pair A is the right pair (R), pair B the left (L).
const ARM_HOMES = {
  followerB: { x: -0.45, z: 0.0 },
  follower: { x: -0.15, z: 0.0 },
  leaderB: { x: 0.25, z: 0.0 },
  leader: { x: 0.55, z: 0.0 },
};
// The board (tabletop) spans 0.30 m beyond the outer risers' centres; its edges can be dragged on the snap grid.
const DEFAULT_BOARD = { minX: -0.75, maxX: 0.85, minZ: -0.15, maxZ: 0.55 };
const BOARD_LIMIT_M = 1.5;   // half the floor grid, so the board never leaves it
const BOARD_MIN_M = 0.30;
const GRID_EPSILON = 1e-9;   // float slack so 0.65 / 0.05 still rounds to 13 grid steps
const BOARD_EDGE_M = 0.02;   // aluminium rim around the board
const BOARD_HANDLE_LONG_M = 0.12;
const BOARD_HANDLE_SHORT_M = 0.025;
const BOARD_CORNER_M = 0.05;
const BOARD_HANDLE_OPACITY = 0.35;
const TABLE_GRID_TILE_M = 0.136;
// Side tags ("L leader") float this far above the riser top, at this width; the canvas is drawn at 4:1.
const LABEL_RISE_M = 0.22;
const LABEL_WIDTH_M = 0.13;
const LABEL_CANVAS_W_PX = 384;
const LABEL_CANVAS_H_PX = 96;
// Joint hints: a curved arrow around the joint's axis, swinging (hover) or sweeping the way to move (align).
const ARROW_RADIUS_M = 0.04;
const ARROW_TUBE_M = 0.004;
const ARROW_ARC_RAD = Math.PI * 1.2;
const ARROW_SWING_RAD = 0.6;
const HINT_PERIOD_MS = 1000;
const AXIS_ALIGNED_MIN = 0.5;   // pan axis this vertical, roll axis this close to the forearm, pitch motion this radial

// Tuned to frame pair A's two arms at PRESET_FRAMED_SPOTS; setView moves and scales them to fit what is shown.
const VIEW_PRESETS = {
  perspective: { position: [0.0, 0.5, 0.72], target: [-0.05, 0.14, 0.14] },
  front: { position: [-0.05, 0.28, 0.85], target: [-0.05, 0.16, 0.15] },
  top: { position: [-0.05, 0.95, 0.20], target: [-0.05, 0.10, 0.20] },
  side: { position: [0.75, 0.28, 0.20], target: [0.10, 0.16, 0.20] },
};
const PRESET_FRAMED_SPOTS = [{ x: -0.22, z: 0.0 }, { x: 0.12, z: 0.0 }];
// Framing ignores the meshes, which load late: each arm counts as this box (metres) around its riser centre.
const ARM_FRAME_BOX = { minX: -0.08, maxX: 0.08, minY: 0.0, maxY: 0.45, minZ: -0.30, maxZ: 0.08 };
const DEFAULT_VIEW = 'perspective';

const prefersReducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)');

// The hint arrow's arc: ARROW_ARC_RAD of a circle of ARROW_RADIUS_M around the z axis, starting on +x.
class HintArc extends THREE.Curve {
  getPoint(t, target = new THREE.Vector3()) {
    const angle = t * ARROW_ARC_RAD;
    return target.set(ARROW_RADIUS_M * Math.cos(angle), ARROW_RADIUS_M * Math.sin(angle), 0);
  }
}

// Resize cursor for a board handle; seen from the default camera +x is right and +z is toward the viewer.
function boardCursor({ x, z }) {
  if (x && z) return x * z > 0 ? 'nwse-resize' : 'nesw-resize';
  return x ? 'ew-resize' : 'ns-resize';
}

export function armKey(pair, kind) {
  return pair === 'A' ? kind : `${kind}${pair}`;
}

// A missing or unreadable saved view means defaults everywhere.
function readStoredView() {
  try {
    const stored = JSON.parse(localStorage.getItem(VIEW_STORAGE_KEY));
    return stored && typeof stored === 'object' ? stored : {};
  } catch {
    return {};
  }
}

function frameSphere(spots) {
  const box = new THREE.Box3();
  for (const { x, z } of spots) {
    box.expandByPoint(new THREE.Vector3(x + ARM_FRAME_BOX.minX, ARM_FRAME_BOX.minY, z + ARM_FRAME_BOX.minZ));
    box.expandByPoint(new THREE.Vector3(x + ARM_FRAME_BOX.maxX, ARM_FRAME_BOX.maxY, z + ARM_FRAME_BOX.maxZ));
  }
  return box.getBoundingSphere(new THREE.Sphere());
}

const PRESET_FRAMED = frameSphere(PRESET_FRAMED_SPOTS);

function isFiniteVector(value) {
  return Array.isArray(value) && value.length === 3 && value.every(Number.isFinite);
}

function readBoard(stored) {
  const sides = ['minX', 'maxX', 'minZ', 'maxZ'];
  const valid = stored && sides.every(side => Number.isFinite(stored[side]))
    && stored.maxX - stored.minX >= BOARD_MIN_M && stored.maxZ - stored.minZ >= BOARD_MIN_M;
  return { ...(valid ? stored : DEFAULT_BOARD) };
}

// Clamps an offset to [min, max]; when snapping, it lands on the nearest grid step still inside that range.
function fitOffset(value, min, max, snap) {
  const clamped = THREE.MathUtils.clamp(value, min, max);
  if (!snap) return clamped;
  const snapped = Math.round(clamped / SNAP_GRID_M) * SNAP_GRID_M;
  if (snapped > max) return snapped - SNAP_GRID_M;
  if (snapped < min) return snapped + SNAP_GRID_M;
  return snapped;
}

// Scene colours live in style.css as --scene-* per theme; this reads them so one place defines them.
function readSceneColors() {
  const css = getComputedStyle(document.documentElement);
  const read = (name) => css.getPropertyValue(name).trim();
  return {
    background: read('--scene-bg'),
    table: read('--scene-table'),
    tableLine: read('--scene-table-line'),
    tableDot: read('--scene-table-dot'),
    grid: read('--scene-grid'),
    gridMinor: read('--scene-grid-minor'),
    border: read('--scene-border'),
    riserLeader: read('--scene-riser-leader'),
    riserFollower: read('--scene-riser-follower'),
    follower: read('--scene-follower'),
    followerShade: read('--scene-follower-shade'),
    motor: read('--scene-motor'),
    leader: read('--scene-leader'),
    light: read('--scene-light'),
    accent: read('--scene-accent'),
    labelBg: read('--scene-label-bg'),
    labelBorder: read('--scene-label-border'),
    labelLeader: read('--scene-label-leader'),
    labelFollower: read('--scene-label-follower'),
  };
}

export class Robot3DViewer {
  constructor(canvasElement) {
    this.canvas = canvasElement;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color();

    this.renderer = new THREE.WebGLRenderer({
      canvas: this.canvas,
      antialias: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    const saved = readStoredView();
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 50);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.05;
    this.viewName = saved.view in VIEW_PRESETS ? saved.view : DEFAULT_VIEW;
    const preset = VIEW_PRESETS[this.viewName];
    const savedCamera = isFiniteVector(saved.camera?.position) && isFiniteVector(saved.camera?.target);
    this.camera.position.fromArray(savedCamera ? saved.camera.position : preset.position);
    this.controls.target.fromArray(savedCamera ? saved.camera.target : preset.target);
    // The first telemetry frame only syncs which arms are connected; it reframes only if no camera was saved.
    this.armsSynced = false;
    this.cameraRestored = savedCamera;

    this.stlLoader = new STLLoader();

    this.tableHeight = 0.035;
    this.pedestalHeight = 0.060; // 60mm elevated mounting riser prevents table penetration ("gone inside")
    this.board = readBoard(saved.board);

    this.setupLighting();
    this.setupMaterials();
    this.setupOpticalBreadboard();

    this.arms = {};
    this.piperArms = {};
    this.profile = 'so101';
    const savedSolid = saved.solid ?? {};
    for (const [key, kind, pair] of [['leader', 'leader', 'A'], ['follower', 'follower', 'A'], ['leaderB', 'leader', 'B'], ['followerB', 'follower', 'B']]) {
      const solid = typeof savedSolid[key] === 'boolean' ? savedSolid[key] : kind === 'follower';
      this.addArm(key, kind, ARM_HOMES[key], solid, pair);
    }
    // Pair A's arms are always drawn; pair B's only while connected (see showPairArm).
    this.arms.leaderB.available = false;
    this.arms.followerB.available = false;
    this.hiddenArms = new Set((Array.isArray(saved.hidden) ? saved.hidden : []).filter(key => this.arms[key]));
    this.hoverHint = null;
    this.alignHints = {};
    this.hintArrows = [];
    this.setupBoardHandles();
    this.applyTheme();
    window.addEventListener(THEME_CHANGED_EVENT, () => this.applyTheme());
    // The tags are drawn in the page's mono font, which may finish loading after the first draw.
    document.fonts?.ready.then(() => this.applyTheme());
    this.restoreLayout(saved.layout ?? {});
    for (const key of Object.keys(this.arms)) this.refreshArmVisibility(key);
    this.setupArmPicking();

    let cameraSaveTimer = 0;
    this.controls.addEventListener('change', () => {
      clearTimeout(cameraSaveTimer);
      cameraSaveTimer = setTimeout(() => this.saveView(), CAMERA_SAVE_DELAY_MS);
    });
    window.addEventListener('pagehide', () => this.saveView());   // a refresh inside the save delay keeps the last orbit

    this.loadArmMeshes();

    this.onResize();
    // The container resizes without the window too: panels appearing below it, a scrollbar, full screen.
    new ResizeObserver(() => this.onResize()).observe(this.canvas.parentElement);

    this.animate = this.animate.bind(this);
    requestAnimationFrame(this.animate);
  }

  // Recolours everything theme-dependent; safe to call repeatedly.
  applyTheme() {
    const colors = readSceneColors();
    this.scene.background.set(colors.background);
    for (const light of this.sceneLights) light.color.set(colors.light);

    this.matCharcoal.color.set(colors.followerShade);
    this.matFollowerAccent.color.set(colors.follower);
    this.matMotor.color.set(colors.motor);
    this.matLeaderGhost.color.set(colors.leader);
    this.matLeaderSolid.color.set(colors.leader);
    this.matFollowerGhost.color.set(colors.follower);

    this.tableMat.map?.dispose();
    this.tableMat.map = this.createGridTexture(colors);
    this.tableMat.needsUpdate = true;
    this.applyBoard();
    this.boardHandleMat.color.set(colors.grid);
    this.boardHandleHoverMat.color.set(colors.accent);
    this.matJointHighlight.color.set(colors.accent);
    this.matJointHighlight.emissive.set(colors.accent);
    this.arrowMat.color.set(colors.accent);
    this.borderMat.color.set(colors.border);
    this.plateLeaderMat.color.set(colors.riserLeader);
    this.plateFollowerMat.color.set(colors.riserFollower);
    for (const arm of Object.values(this.arms)) this.drawArmLabel(arm, colors);

    if (this.floorGrid) {
      this.scene.remove(this.floorGrid);
      this.floorGrid.dispose();
    }
    this.floorGrid = new THREE.GridHelper(3.0, 30, colors.grid, colors.gridMinor);
    this.floorGrid.position.y = -0.001;
    this.scene.add(this.floorGrid);
  }

  setupLighting() {
    const ambient = new THREE.AmbientLight(0xffffff, 1.1);
    this.scene.add(ambient);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.4);
    keyLight.position.set(1.5, 3.5, 2.0);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.width = 2048;
    keyLight.shadow.mapSize.height = 2048;
    keyLight.shadow.bias = -0.0005;
    this.scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xffffff, 0.5);
    fillLight.position.set(-2.0, 2.0, -1.0);
    this.scene.add(fillLight);

    const rimLight = new THREE.DirectionalLight(0xffffff, 0.25);
    rimLight.position.set(0.0, 1.0, -2.5);
    this.scene.add(rimLight);

    this.sceneLights = [ambient, keyLight, fillLight, rimLight];
  }

  setupMaterials() {
    this.matCharcoal = new THREE.MeshStandardMaterial({
      roughness: 0.7,
      metalness: 0.10,
    });

    // Leader is drawn as a ghost so the follower reads as the real arm.
    this.matLeaderGhost = new THREE.MeshStandardMaterial({
      roughness: 0.6,
      metalness: 0.0,
      transparent: true,
      opacity: 0.35,
      depthWrite: false,
    });

    this.matFollowerAccent = new THREE.MeshStandardMaterial({
      roughness: 0.55,
      metalness: 0.10,
    });

    // Click-to-toggle look: each arm switches between solid and ghost (see toggleArmLook).
    this.matLeaderSolid = new THREE.MeshStandardMaterial({ roughness: 0.55, metalness: 0.10 });
    this.matFollowerGhost = new THREE.MeshStandardMaterial({
      roughness: 0.6,
      metalness: 0.0,
      transparent: true,
      opacity: 0.35,
      depthWrite: false,
    });

    this.matMotor = new THREE.MeshStandardMaterial({
      roughness: 0.45,
      metalness: 0.30,
    });

    // Joint hints: the hovered joint's link pulses (emissive), and its arrow draws over everything.
    this.matJointHighlight = new THREE.MeshStandardMaterial({ roughness: 0.5, metalness: 0.0, emissiveIntensity: 0.6 });
    this.arrowMat = new THREE.MeshBasicMaterial({ depthTest: false, transparent: true });
  }

  createGridTexture(colors) {
    const size = 512;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = colors.table;
    ctx.fillRect(0, 0, size, size);

    // M6 Grid holes & laser crosshairs
    const step = size / 8;
    ctx.strokeStyle = colors.tableLine;
    ctx.lineWidth = 1;
    for (let i = 0; i <= size; i += step) {
      ctx.beginPath();
      ctx.moveTo(i, 0);
      ctx.lineTo(i, size);
      ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(0, i);
      ctx.lineTo(size, i);
      ctx.stroke();
    }

    // Grid dots (tapped holes)
    ctx.fillStyle = colors.tableDot;
    for (let x = 0; x < size; x += step) {
      for (let y = 0; y < size; y += step) {
        ctx.beginPath();
        ctx.arc(x, y, 3, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    const texture = new THREE.CanvasTexture(canvas);
    texture.wrapS = THREE.RepeatWrapping;
    texture.wrapT = THREE.RepeatWrapping;
    return texture;
  }

  // The board is a unit box scaled to this.board, so resizing it never rebuilds geometry (see applyBoard).
  setupOpticalBreadboard() {
    const tableH = this.tableHeight;
    this.tableMat = new THREE.MeshStandardMaterial({
      roughness: 0.85,
      metalness: 0.0,
    });
    this.table = new THREE.Mesh(new THREE.BoxGeometry(1, tableH, 1), this.tableMat);
    this.table.position.y = tableH / 2;
    this.table.receiveShadow = true;
    this.scene.add(this.table);

    // Aluminum Edge Chamfer Border
    this.borderMat = new THREE.MeshStandardMaterial({ metalness: 0.1, roughness: 0.6 });
    this.border = new THREE.Mesh(new THREE.BoxGeometry(1, tableH * 0.4, 1), this.borderMat);
    this.border.position.y = tableH * 0.2;
    this.scene.add(this.border);

    // Elevated Mounting Risers for Arms (60mm elevated anodized aluminum blocks); each arm's group owns one (see addArm).
    this.riserGeo = new THREE.BoxGeometry(RISER_SIZE_M, this.pedestalHeight, RISER_SIZE_M);
    this.plateLeaderMat = new THREE.MeshStandardMaterial({ metalness: 0.1, roughness: 0.6 });
    this.plateFollowerMat = new THREE.MeshStandardMaterial({ metalness: 0.1, roughness: 0.6 });
  }

  applyBoard() {
    const { minX, maxX, minZ, maxZ } = this.board;
    const width = maxX - minX;
    const depth = maxZ - minZ;
    const centerX = (minX + maxX) / 2;
    const centerZ = (minZ + maxZ) / 2;
    this.table.scale.set(width, 1, depth);
    this.table.position.set(centerX, this.table.position.y, centerZ);
    this.border.scale.set(width + BOARD_EDGE_M, 1, depth + BOARD_EDGE_M);
    this.border.position.set(centerX, this.border.position.y, centerZ);
    this.tableMat.map?.repeat.set(width / TABLE_GRID_TILE_M, depth / TABLE_GRID_TILE_M);
    for (const handle of this.boardHandles ?? []) {
      const { x, z } = handle.userData.boardEdge;
      handle.position.set(x ? (x < 0 ? minX : maxX) : centerX, this.tableHeight + 0.001, z ? (z < 0 ? minZ : maxZ) : centerZ);
    }
  }

  // Where a riser's centre may stand so the whole riser stays on the board.
  armArea() {
    const riserHalf = RISER_SIZE_M / 2;
    const { minX, maxX, minZ, maxZ } = this.board;
    return { minX: minX + riserHalf, maxX: maxX - riserHalf, minZ: minZ + riserHalf, maxZ: maxZ - riserHalf };
  }

  // Flat tabs on the board's corners and edge midpoints; dragging one resizes the board (see resizeBoard).
  setupBoardHandles() {
    this.boardHandleMat = new THREE.MeshBasicMaterial({ transparent: true, opacity: BOARD_HANDLE_OPACITY, depthWrite: false });
    this.boardHandleHoverMat = new THREE.MeshBasicMaterial();
    this.boardHandles = [];
    for (const x of [-1, 0, 1]) {
      for (const z of [-1, 0, 1]) {
        if (!x && !z) continue;
        // Corners are squares; an edge tab runs along its edge.
        const corner = x && z;
        const sizeX = corner ? BOARD_CORNER_M : x ? BOARD_HANDLE_SHORT_M : BOARD_HANDLE_LONG_M;
        const sizeZ = corner ? BOARD_CORNER_M : z ? BOARD_HANDLE_SHORT_M : BOARD_HANDLE_LONG_M;
        const handle = new THREE.Mesh(new THREE.PlaneGeometry(sizeX, sizeZ), this.boardHandleMat);
        handle.rotation.x = -Math.PI / 2;
        handle.userData.boardEdge = { x, z };
        this.boardHandles.push(handle);
        this.scene.add(handle);
      }
    }
  }

  // An arm is a group holding its links, its riser and its side tag, so dragging the group moves all three. `home`
  // is where the riser stands with the group at the origin; the group's position is the user's placement offset.
  addArm(key, kind, home, solid, pair) {
    const isLeader = kind === 'leader';
    const group = new THREE.Group();
    const plate = new THREE.Mesh(this.riserGeo, isLeader ? this.plateLeaderMat : this.plateFollowerMat);
    plate.position.set(home.x, this.tableHeight + this.pedestalHeight / 2, home.z);
    plate.receiveShadow = true;
    plate.castShadow = true;
    plate.userData.armKey = key;
    const label = this.createArmLabel(`${PAIR_LABELS[pair].short} ${kind}`, home);
    group.add(plate, label);
    this.scene.add(group);
    this.registerArm(key, group, isLeader ? this.matLeaderGhost : this.matFollowerGhost, solid);
    const bodies = {};
    for (const body of ARM_BODIES) {
      bodies[body] = new THREE.Group();
      bodies[body].matrixAutoUpdate = false;
      group.add(bodies[body]);
    }
    const parts = Object.fromEntries(ARM_BODIES.map(body => [body, []]));
    if (key === 'leader' || key === 'follower') {
      const piperRig = isLeader
        ? buildProceduralPiperArm(this.matLeaderGhost, this.matLeaderGhost, key)
        : buildProceduralPiperArm(this.matFollowerAccent, this.matCharcoal, key);
      piperRig.root.position.set(home.x, this.tableHeight + this.pedestalHeight, home.z);
      piperRig.root.visible = false;
      group.add(piperRig.root);
      this.piperArms[key] = piperRig;
    }
    Object.assign(this.arms[key], { kind, pair, home, label, available: true, transforms: null, bodies, parts });
  }

  // Drawn over everything so arms never hide it, and skipped by raycasts so clicks and drags reach the arm.
  createArmLabel(text, home) {
    const label = new THREE.Sprite(new THREE.SpriteMaterial({ depthTest: false, transparent: true }));
    label.userData.text = text;
    label.position.set(home.x, this.tableHeight + this.pedestalHeight + LABEL_RISE_M, home.z);
    label.scale.set(LABEL_WIDTH_M, LABEL_WIDTH_M * LABEL_CANVAS_H_PX / LABEL_CANVAS_W_PX, 1);
    label.renderOrder = 1;
    label.raycast = () => {};
    return label;
  }

  drawArmLabel(arm, colors) {
    const canvas = document.createElement('canvas');
    canvas.width = LABEL_CANVAS_W_PX;
    canvas.height = LABEL_CANVAS_H_PX;
    const ctx = canvas.getContext('2d');
    const inset = 4;
    ctx.beginPath();
    ctx.roundRect(inset, inset, canvas.width - 2 * inset, canvas.height - 2 * inset, 14);
    ctx.fillStyle = colors.labelBg;
    ctx.fill();
    ctx.lineWidth = 3;
    ctx.strokeStyle = colors.labelBorder;
    ctx.stroke();
    const font = getComputedStyle(document.documentElement).getPropertyValue('--mono');
    ctx.font = `700 54px ${font}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = arm.kind === 'leader' ? colors.labelLeader : colors.labelFollower;
    ctx.fillText(arm.label.userData.text, canvas.width / 2, canvas.height / 2);

    const material = arm.label.material;
    material.map?.dispose();
    material.map = new THREE.CanvasTexture(canvas);
    material.map.colorSpace = THREE.SRGBColorSpace;
    material.needsUpdate = true;
  }

  // Arms that can be clicked to switch between solid and ghost.
  registerArm(key, group, ghostMat, solid) {
    this.arms[key] = { group, ghostMat, solid };
  }

  armMesh(key, geometry, solidMat) {
    const arm = this.arms[key];
    const mesh = new THREE.Mesh(geometry, arm.solid ? solidMat : arm.ghostMat);
    mesh.userData.solidMat = solidMat;
    mesh.userData.armKey = key;
    return mesh;
  }

  // The material a link mesh shows when no joint hint is on it.
  restMaterial(arm, mesh) {
    return arm.solid ? mesh.userData.solidMat : arm.ghostMat;
  }

  toggleArmLook(key) {
    const arm = this.arms[key];
    arm.solid = !arm.solid;
    arm.group.traverse(o => {
      if (o.isMesh && o.userData.solidMat && !o.userData.hinted) o.material = this.restMaterial(arm, o);
    });
    this.saveView();
  }

  // An arm is drawn while available (pair B: connected) and not hidden from the right-click menu. Returns visibility.
  refreshArmVisibility(key) {
    const arm = this.arms[key];
    const visible = arm.available && !this.hiddenArms.has(key);
    const appearing = visible && !arm.group.visible;
    arm.group.visible = visible;
    if (appearing) this.growBoardToHold(key);
    return visible;
  }

  // The board may have shrunk while this arm was away: grow it (on the grid, within BOARD_LIMIT_M) to hold the
  // arm's riser again, so the arm keeps its spot.
  growBoardToHold(key) {
    const arm = this.arms[key];
    const riserHalf = RISER_SIZE_M / 2;
    const x = arm.home.x + arm.group.position.x;
    const z = arm.home.z + arm.group.position.z;
    const gridDown = v => Math.max(-BOARD_LIMIT_M, Math.floor(v / SNAP_GRID_M + GRID_EPSILON) * SNAP_GRID_M);
    const gridUp = v => Math.min(BOARD_LIMIT_M, Math.ceil(v / SNAP_GRID_M - GRID_EPSILON) * SNAP_GRID_M);
    const board = this.board;
    board.minX = Math.min(board.minX, gridDown(x - riserHalf));
    board.maxX = Math.max(board.maxX, gridUp(x + riserHalf));
    board.minZ = Math.min(board.minZ, gridDown(z - riserHalf));
    board.maxZ = Math.max(board.maxZ, gridUp(z + riserHalf));
    this.applyBoard();
    this.placeArm(key, arm.group.position.x, arm.group.position.z, false);
  }

  setArmsHidden(keys, hidden) {
    for (const key of keys) {
      if (hidden) this.hiddenArms.add(key);
      else this.hiddenArms.delete(key);
      this.refreshArmVisibility(key);
    }
    this.saveView();
  }

  // Right-click menu: hide this arm, every leader or follower, or its pair; or show everything again. View-only.
  openArmMenu(event, key) {
    const keysWhere = test => Object.keys(this.arms).filter(k => test(this.arms[k]));
    const items = [];
    const arm = this.arms[key];
    if (arm) {
      items.push(
        { label: `Hide ${arm.label.userData.text}`, action: () => this.setArmsHidden([key], true) },
        { label: 'Hide all leaders', action: () => this.setArmsHidden(keysWhere(a => a.kind === 'leader'), true) },
        { label: 'Hide all followers', action: () => this.setArmsHidden(keysWhere(a => a.kind === 'follower'), true) },
        { label: `Hide ${pairName(arm.pair)}`, action: () => this.setArmsHidden(keysWhere(a => a.pair === arm.pair), true) },
      );
    }
    if (this.hiddenArms.size) items.push({ label: 'Show all arms', action: () => this.setArmsHidden([...this.hiddenArms], false) });
    if (items.length) openSceneMenu(event.clientX, event.clientY, items);
  }

  // Left press on an arm: a release within CLICK_SLOP_PX toggles its look; dragging further slides the arm and its
  // riser across the board. Left press on a board handle drags that edge or corner. Both snap to SNAP_GRID_M unless
  // Shift is held. Right-click opens the hide menu. View-only: nothing reaches the server.
  setupArmPicking() {
    const raycaster = new THREE.Raycaster();
    const ndc = new THREE.Vector2();
    const el = this.renderer.domElement;
    const aim = e => {
      const r = el.getBoundingClientRect();
      ndc.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
      raycaster.setFromCamera(ndc, this.camera);
    };
    // The nearest visible arm or board handle under the pointer.
    const pick = e => {
      aim(e);
      const arms = Object.values(this.arms).map(a => a.group).filter(g => g.visible);
      return raycaster.intersectObjects([...arms, ...this.boardHandles], true)
        .find(h => h.object.userData.armKey || h.object.userData.boardEdge);
    };
    const hover = hit => {
      const edge = hit?.object.userData.boardEdge;
      for (const handle of this.boardHandles) handle.material = handle === hit?.object ? this.boardHandleHoverMat : this.boardHandleMat;
      el.style.cursor = edge ? boardCursor(edge) : hit ? 'pointer' : '';
    };
    let press = null;
    // Capture phase runs before OrbitControls' listener, so a press on an arm or handle never orbits, pans or zooms.
    el.addEventListener('pointerdown', e => {
      if (e.button !== 0) return;
      const hit = pick(e);
      if (!hit) return;
      const { armKey: key, boardEdge } = hit.object.userData;
      this.controls.enabled = false;
      el.setPointerCapture(e.pointerId);
      press = {
        key,
        boardEdge,
        x: e.clientX,
        y: e.clientY,
        dragging: false,
        // A horizontal plane through the grabbed point keeps that point under the pointer.
        plane: new THREE.Plane(new THREE.Vector3(0, 1, 0), -hit.point.y),
        grab: hit.point,
        start: key ? this.arms[key].group.position.clone() : null,
      };
    }, { capture: true });
    el.addEventListener('pointermove', e => {
      if (!press) {
        if (!e.buttons) hover(pick(e));
        return;
      }
      if (!press.dragging && Math.hypot(e.clientX - press.x, e.clientY - press.y) <= CLICK_SLOP_PX) return;
      press.dragging = true;
      el.style.cursor = press.boardEdge ? boardCursor(press.boardEdge) : 'grabbing';
      aim(e);
      const point = raycaster.ray.intersectPlane(press.plane, new THREE.Vector3());
      if (!point) return;
      if (press.boardEdge) {
        this.resizeBoard(press.boardEdge, point.x, point.z, !e.shiftKey);
        return;
      }
      const offset = point.sub(press.grab).add(press.start);
      this.placeArm(press.key, offset.x, offset.z, !e.shiftKey);
    });
    const finish = e => {
      if (!press) return;
      const { key, dragging } = press;
      press = null;
      this.controls.enabled = true;
      el.style.cursor = '';
      if (dragging) this.saveView();
      else if (e.type === 'pointerup' && key) this.toggleArmLook(key);
    };
    el.addEventListener('pointerup', finish);
    el.addEventListener('pointercancel', finish);

    // A right-drag pans the camera; only a right-click that stayed put opens the menu.
    let rightPress = null;
    el.addEventListener('pointerdown', e => {
      if (e.button === 2) rightPress = { x: e.clientX, y: e.clientY };
    }, { capture: true });
    el.addEventListener('contextmenu', e => {
      e.preventDefault();
      const moved = rightPress && Math.hypot(e.clientX - rightPress.x, e.clientY - rightPress.y) > CLICK_SLOP_PX;
      rightPress = null;
      if (!moved) this.openArmMenu(e, pick(e)?.object.userData.armKey);
    });
  }

  // Sets an arm's placement offset, keeping its riser on the board.
  placeArm(key, x, z, snap) {
    const arm = this.arms[key];
    const area = this.armArea();
    arm.group.position.x = fitOffset(x, area.minX - arm.home.x, area.maxX - arm.home.x, snap);
    arm.group.position.z = fitOffset(z, area.minZ - arm.home.z, area.maxZ - arm.home.z, snap);
  }

  // Moves the dragged edges to (x, z), keeping every visible riser on the board, at least BOARD_MIN_M across, and
  // within BOARD_LIMIT_M of the origin.
  resizeBoard(edge, x, z, snap) {
    const riserHalf = RISER_SIZE_M / 2;
    const risers = Object.values(this.arms).filter(a => a.group.visible)
      .map(a => ({ x: a.home.x + a.group.position.x, z: a.home.z + a.group.position.z }));
    const innermost = (axis, side) => (side < 0
      ? Math.min(...risers.map(r => r[axis] - riserHalf))
      : Math.max(...risers.map(r => r[axis] + riserHalf)));
    const board = this.board;
    if (edge.x < 0) board.minX = fitOffset(x, -BOARD_LIMIT_M, Math.min(innermost('x', -1), board.maxX - BOARD_MIN_M), snap);
    if (edge.x > 0) board.maxX = fitOffset(x, Math.max(innermost('x', 1), board.minX + BOARD_MIN_M), BOARD_LIMIT_M, snap);
    if (edge.z < 0) board.minZ = fitOffset(z, -BOARD_LIMIT_M, Math.min(innermost('z', -1), board.maxZ - BOARD_MIN_M), snap);
    if (edge.z > 0) board.maxZ = fitOffset(z, Math.max(innermost('z', 1), board.minZ + BOARD_MIN_M), BOARD_LIMIT_M, snap);
    this.applyBoard();
  }

  saveView() {
    const perArm = pick => Object.fromEntries(Object.entries(this.arms).map(([key, arm]) => [key, pick(arm)]));
    localStorage.setItem(VIEW_STORAGE_KEY, JSON.stringify({
      layout: perArm(arm => ({ x: arm.group.position.x, z: arm.group.position.z })),
      solid: perArm(arm => arm.solid),
      hidden: [...this.hiddenArms],
      board: this.board,
      view: this.viewName,
      camera: { position: this.camera.position.toArray(), target: this.controls.target.toArray() },
    }));
  }

  // Saved spots come back as they were, even off a board shrunk while the arm was hidden: growBoardToHold makes
  // room when the arm next appears.
  restoreLayout(layout) {
    for (const [key, spot] of Object.entries(layout)) {
      if (!this.arms[key] || !Number.isFinite(spot?.x) || !Number.isFinite(spot?.z)) continue;
      this.arms[key].group.position.set(spot.x, 0, spot.z);
    }
  }

  resetLayout() {
    for (const arm of Object.values(this.arms)) arm.group.position.set(0, 0, 0);
    this.saveView();
  }

  // Each mesh file loads once and is shared by every part and arm that uses it (the servo appears five times per arm).
  loadArmMeshes() {
    const files = new Set(SO101_PARTS.map(part => part.mesh));
    for (const file of files) {
      this.stlLoader.load(`${MESH_DIR}/${file}.stl`, (geometry) => {
        geometry.computeVertexNormals();
        for (const part of SO101_PARTS.filter(p => p.mesh === file)) this.addPart(part, geometry);
      });
    }
  }

  // Leaders are one colour; followers pick out the accent brackets and the servos.
  addPart(part, geometry) {
    const [w, x, y, z] = part.quat;
    const followerMat = { motor: this.matMotor, accent: this.matFollowerAccent, link: this.matCharcoal }[part.role];
    for (const [key, arm] of Object.entries(this.arms)) {
      const mesh = this.armMesh(key, geometry, arm.kind === 'leader' ? this.matLeaderSolid : followerMat);
      mesh.position.fromArray(part.pos);
      mesh.quaternion.set(x, y, z, w);
      mesh.updateMatrix();
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = true;
      mesh.receiveShadow = part.role !== 'motor';
      arm.bodies[part.body].add(mesh);
      arm.parts[part.body].push(mesh);
    }
  }

  // Places each link group by its MuJoCo body transform (already in three.js axes): M = [mat | pos + riser top].
  applyTransformsToArm(arm, bodyTransforms) {
    if (!bodyTransforms) return;
    const riserTop = this.tableHeight + this.pedestalHeight;
    for (const [name, { pos, mat }] of Object.entries(bodyTransforms)) {
      const body = arm.bodies[name];
      if (!body || !pos || !mat) continue;
      body.matrix.set(
        mat[0], mat[1], mat[2], pos[0] + arm.home.x,
        mat[3], mat[4], mat[5], pos[1] + riserTop,
        mat[6], mat[7], mat[8], pos[2] + arm.home.z,
        0, 0, 0, 1
      );
      body.matrixWorldNeedsUpdate = true;
    }
  }

  updateArmTransforms(key, bodyTransforms) {
    const arm = this.arms[key];
    arm.transforms = bodyTransforms;
    this.applyTransformsToArm(arm, bodyTransforms);
  }

  updateFollowerTransforms(bodyTransforms) {
    this.updateArmTransforms('follower', bodyTransforms);
  }

  updateLeaderTransforms(bodyTransforms) {
    this.updateArmTransforms('leader', bodyTransforms);
  }

  // Each arm of a pair shows only while connected and reporting transforms, independently of the other.
  updatePairTransforms(pair, leaderTransforms, followerTransforms, { leaderConnected, followerConnected } = {}) {
    this.showPairArm(armKey(pair, 'leader'), leaderConnected, leaderTransforms);
    this.showPairArm(armKey(pair, 'follower'), followerConnected, followerTransforms);
    this.armsSynced = true;
  }

  // An arm appearing or leaving reframes the current view preset, so a newly connected left pair is in shot. The
  // first telemetry frame is a page load, not a connect: it keeps a camera restored from the saved view.
  showPairArm(key, connected, bodyTransforms) {
    const arm = this.arms[key];
    if (!arm) return;
    arm.available = Boolean(connected && bodyTransforms);
    const wasVisible = arm.group.visible;
    const visible = this.refreshArmVisibility(key);
    if (visible) this.updateArmTransforms(key, bodyTransforms);
    if (visible !== wasVisible && (this.armsSynced || !this.cameraRestored)) this.setView(this.viewName);
  }

  setProfile(profile) {
    const isPiper = profile === 'piper_7dof';
    this.profile = isPiper ? 'piper_7dof' : 'so101';
    const colors = readSceneColors();
    for (const [key, arm] of Object.entries(this.arms)) {
      for (const body of Object.values(arm.bodies)) body.visible = !isPiper;
      if (this.piperArms[key]) this.piperArms[key].root.visible = isPiper;
      if (key === 'leader' || key === 'follower') {
        arm.available = true;
        arm.label.userData.text = isPiper
          ? (key === 'leader' ? '7-DOF' : 'Piper')
          : `${PAIR_LABELS[arm.pair].short} ${arm.kind}`;
        this.drawArmLabel(arm, colors);
      }
      if (key === 'leaderB' || key === 'followerB') {
        arm.available = isPiper ? false : arm.available;
      }
      this.refreshArmVisibility(key);
    }
    this.setView(this.viewName);
  }

  updatePiperPose(followerState, leaderTargetRad) {
    if (this.profile !== 'piper_7dof') return;
    if (this.piperArms.follower && followerState) {
      this.piperArms.follower.setPose(followerState.joints_rad, followerState.gripper_m);
    }
    if (this.piperArms.leader && leaderTargetRad) {
      this.piperArms.leader.setPose(leaderTargetRad, leaderTargetRad.gripper);
    }
  }

  // Legacy fallback
  updatePhysicsBodyTransforms(bodyTransforms) {
    this.updateFollowerTransforms(bodyTransforms);
  }

  // Moves and scales a preset from the arms it was tuned on to the arms shown now (all of them if none is shown).
  setView(viewName) {
    this.viewName = viewName in VIEW_PRESETS ? viewName : DEFAULT_VIEW;
    const preset = VIEW_PRESETS[this.viewName];
    const shownArms = Object.values(this.arms).filter(arm => arm.group.visible);
    const spots = (shownArms.length ? shownArms : Object.values(this.arms))
      .map(arm => ({ x: arm.home.x + arm.group.position.x, z: arm.home.z + arm.group.position.z }));
    const shown = frameSphere(spots);
    const presetTarget = new THREE.Vector3(...preset.target);
    const viewOffset = new THREE.Vector3(...preset.position).sub(presetTarget);
    const target = presetTarget.sub(PRESET_FRAMED.center).add(shown.center);
    const scale = (shown.radius / PRESET_FRAMED.radius) * (this.profile === 'piper_7dof' ? 1.55 : 1.0);
    this.controls.target.copy(target);
    this.camera.position.copy(target).add(viewOffset.multiplyScalar(scale));
    this.saveView();
  }

  // Hover help: pulse a joint's link on the given arms and swing an arrow around its axis. null clears it.
  // hint: { jointId, armKeys }
  setJointHover(hint) {
    this.hoverHint = hint;
    this.rebuildHints();
  }

  // Align guide: an arrow on each listed joint of the pair's leader, sweeping the way a person should turn it.
  // hints: [{ jointId, sign }], sign +1 when the leader's ticks must rise.
  setAlignHints(pair, hints) {
    if (JSON.stringify(this.alignHints[pair] ?? []) === JSON.stringify(hints)) return;
    this.alignHints[pair] = hints;
    this.rebuildHints();
  }

  rebuildHints() {
    for (const mesh of this.hintedMeshes ?? []) {
      mesh.userData.hinted = false;
      mesh.material = this.restMaterial(this.arms[mesh.userData.armKey], mesh);
    }
    for (const hint of this.hintArrows) this.scene.remove(hint.object);
    this.hintedMeshes = [];
    this.hintArrows = [];

    const hovered = this.hoverHint && jointById(this.hoverHint.jointId);
    for (const key of hovered ? this.hoverHint.armKeys : []) {
      const arm = this.arms[key];
      for (const mesh of arm.parts[hovered.body]) {
        mesh.userData.hinted = true;
        mesh.material = this.matJointHighlight;
        this.hintedMeshes.push(mesh);
      }
      this.addHintArrow(key, hovered, 'swing', 1);
    }
    for (const [pair, hints] of Object.entries(this.alignHints)) {
      for (const { jointId, sign } of hints) this.addHintArrow(armKey(pair, 'leader'), jointById(jointId), 'sweep', sign);
    }
  }

  addHintArrow(key, joint, mode, sign) {
    const object = this.createHintArrow(mode === 'swing');
    this.scene.add(object);
    this.hintArrows.push({ key, joint, mode, sign, object });
  }

  // An arc around the local z axis, its head turning positively (counter-clockwise seen from +z); a swing arrow has
  // a head at both ends. Never pickable, drawn over the arms.
  createHintArrow(twoHeaded) {
    this.arrowGeometry ??= {
      arc: new THREE.TubeGeometry(new HintArc(), 32, ARROW_TUBE_M, 8, false),
      head: new THREE.ConeGeometry(ARROW_TUBE_M * 2.5, ARROW_TUBE_M * 6, 12),
    };
    const group = new THREE.Group();
    const parts = [new THREE.Mesh(this.arrowGeometry.arc, this.arrowMat)];
    const head = (angle, turn) => {
      const cone = new THREE.Mesh(this.arrowGeometry.head, this.arrowMat);
      cone.position.set(ARROW_RADIUS_M * Math.cos(angle), ARROW_RADIUS_M * Math.sin(angle), 0);
      const tangent = new THREE.Vector3(-Math.sin(angle), Math.cos(angle), 0).multiplyScalar(turn);
      cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), tangent);
      return cone;
    };
    parts.push(head(ARROW_ARC_RAD, 1));
    if (twoHeaded) parts.push(head(0, -1));
    for (const part of parts) {
      part.renderOrder = 3;
      part.raycast = () => {};
    }
    group.add(...parts);
    return group;
  }

  // A body's origin in its arm group's frame, from the last transforms the server sent; null before any.
  bodyOrigin(arm, body) {
    const pos = arm.transforms?.[body]?.pos;
    if (!pos) return null;
    return new THREE.Vector3(pos[0] + arm.home.x, pos[1] + this.tableHeight + this.pedestalHeight, pos[2] + arm.home.z);
  }

  // Where a joint sits on an arm and its hinge axis (unit), both in the arm group's frame.
  jointFrame(arm, joint) {
    const origin = this.bodyOrigin(arm, joint.body);
    const m = arm.transforms?.[joint.body]?.mat;
    if (!origin || !m) return null;
    const [x, y, z] = joint.axis;
    const axis = new THREE.Vector3(m[0] * x + m[1] * y + m[2] * z, m[3] * x + m[4] * y + m[5] * z, m[6] * x + m[7] * y + m[8] * z);
    return { origin, axis: axis.normalize() };
  }

  // The way a person turns a pair's leader joint so its ticks move by `sign`, as one word, or null when the current
  // pose makes any word unreliable (the caller then shows signed degrees). Pan: the arm's own left/right; pitch:
  // the link's far end up/down, or away from/toward the base when it moves more sideways than up; roll: looking from
  // the wrist toward the gripper; gripper: open/close.
  leaderTurnWord(pair, jointId, sign) {
    const joint = jointById(jointId);
    if (!joint) return null;
    if (joint.motion === 'grip') return sign > 0 ? 'open' : 'close';   // 1650 ticks closed, 2650 open
    const arm = this.arms[armKey(pair, 'leader')];
    const frame = this.jointFrame(arm, joint);
    if (!frame) return null;
    const turn = frame.axis.multiplyScalar(sign);   // turning positively about this is the needed motion
    if (joint.motion === 'pan') {
      if (Math.abs(turn.y) < AXIS_ALIGNED_MIN) return null;
      return turn.y > 0 ? 'left' : 'right';   // counter-clockwise seen from above turns the arm to its own left
    }
    const [from, to] = joint.reach.map(body => this.bodyOrigin(arm, body));
    const link = to.clone().sub(from);
    if (joint.motion === 'roll') {
      const along = turn.dot(link.normalize());
      if (Math.abs(along) < AXIS_ALIGNED_MIN) return null;
      return along > 0 ? 'clockwise' : 'counter-clockwise';
    }
    const motion = turn.cross(link);
    const sideways = new THREE.Vector3(motion.x, 0, motion.z);
    if (Math.abs(motion.y) >= sideways.length()) return motion.y > 0 ? 'up' : 'down';
    // A pitch joint swings its link in the arm's vertical plane, so sideways motion runs along the arm's radius.
    const radius = to.clone().sub(this.bodyOrigin(arm, 'base')).setY(0);
    const outward = sideways.dot(radius.normalize());
    if (Math.abs(outward) < AXIS_ALIGNED_MIN * sideways.length()) return null;
    return outward > 0 ? 'away from the base' : 'toward the base';
  }

  // Follows each hint arrow's joint; a swing rocks back and forth, a sweep moves the way to turn. Reduced motion:
  // arrows hold still and the highlight stops pulsing.
  animateHints(now) {
    const still = prefersReducedMotion.matches;
    const phase = (now / HINT_PERIOD_MS) % 1;
    this.matJointHighlight.emissiveIntensity = still ? 0.6 : 0.35 + 0.35 * Math.sin(phase * 2 * Math.PI);
    const zAxis = new THREE.Vector3(0, 0, 1);
    const spin = new THREE.Quaternion();
    for (const hint of this.hintArrows) {
      const arm = this.arms[hint.key];
      const frame = arm.group.visible && this.jointFrame(arm, hint.joint);
      hint.object.visible = Boolean(frame);
      if (!frame) continue;
      const swing = hint.mode === 'swing' ? Math.sin(phase * 2 * Math.PI) : phase * 2 - 1;
      hint.object.position.copy(frame.origin).add(arm.group.position);
      hint.object.quaternion.setFromUnitVectors(zAxis, frame.axis.multiplyScalar(hint.sign))
        .multiply(spin.setFromAxisAngle(zAxis, still ? 0 : ARROW_SWING_RAD * swing));
    }
  }

  onResize() {
    const w = this.canvas.parentElement.clientWidth;
    const h = this.canvas.parentElement.clientHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  animate(now = performance.now()) {
    requestAnimationFrame(this.animate);
    if (now - (this.lastRenderMs ?? 0) < RENDER_INTERVAL_MS) return;   // telemetry is 30 Hz; 120 Hz redraws only heat the laptop
    this.lastRenderMs = now;
    this.controls.update();
    this.animateHints(performance.now());
    this.renderer.render(this.scene, this.camera);
  }
}
