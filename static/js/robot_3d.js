import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { STLLoader } from 'three/addons/STLLoader.js';

export class Robot3DViewer {
  constructor(canvasElement) {
    this.canvas = canvasElement;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x080b11);

    this.renderer = new THREE.WebGLRenderer({
      canvas: this.canvas,
      antialias: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 50);
    this.camera.position.set(0.0, 0.65, 0.95);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.05;
    this.controls.target.set(-0.05, 0.16, 0.16);

    this.stlLoader = new STLLoader();

    // Dual-Arm Mesh Groups
    this.leaderMeshes = {};
    this.leaderMotors = {};
    this.followerMeshes = {};
    this.followerMotors = {};

    this.leaderOffset = { x: -0.22, z: 0.0 };
    this.followerOffset = { x: 0.12, z: 0.0 };
    this.tableHeight = 0.035;
    this.pedestalHeight = 0.060; // 60mm elevated mounting riser prevents table penetration ("gone inside")

    this.setupLighting();
    this.setupMaterials();
    this.setupOpticalBreadboard();
    this.setupAssemblyStation();

    this.leaderGroup = new THREE.Group();
    this.followerGroup = new THREE.Group();
    this.scene.add(this.leaderGroup);
    this.scene.add(this.followerGroup);

    // Preload Authentic DeepMind trs_so_arm100 CAD STL files for both arms
    this.loadDualArmCADMeshes();

    this.onResize();
    window.addEventListener('resize', () => this.onResize());

    this.animate = this.animate.bind(this);
    requestAnimationFrame(this.animate);
  }

  setupLighting() {
    const ambient = new THREE.AmbientLight(0xffffff, 0.75);
    this.scene.add(ambient);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.3);
    keyLight.position.set(1.5, 3.5, 2.0);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.width = 2048;
    keyLight.shadow.mapSize.height = 2048;
    keyLight.shadow.bias = -0.0005;
    this.scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0x38bdf8, 0.6);
    fillLight.position.set(-2.0, 2.0, -1.0);
    this.scene.add(fillLight);

    const rimLight = new THREE.DirectionalLight(0xf59e0b, 0.4);
    rimLight.position.set(0.0, 1.0, -2.5);
    this.scene.add(rimLight);
  }

  setupMaterials() {
    this.matCharcoal = new THREE.MeshStandardMaterial({
      color: 0x181c24,
      roughness: 0.65,
      metalness: 0.20,
    });

    this.matAmber = new THREE.MeshStandardMaterial({
      color: 0xf59e0b,
      roughness: 0.35,
      metalness: 0.30,
    });

    this.matCyan = new THREE.MeshStandardMaterial({
      color: 0x0ea5e9,
      roughness: 0.35,
      metalness: 0.30,
    });

    this.matMotor = new THREE.MeshStandardMaterial({
      color: 0x1e3a8a,
      roughness: 0.25,
      metalness: 0.85,
    });
  }

  createGridTexture() {
    const size = 512;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = '#161c28';
    ctx.fillRect(0, 0, size, size);

    // M6 Grid holes & laser crosshairs
    const step = size / 8;
    ctx.strokeStyle = '#232d42';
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
    ctx.fillStyle = '#3b4866';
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
    texture.repeat.set(7, 5);
    return texture;
  }

  setupOpticalBreadboard() {
    const floorGrid = new THREE.GridHelper(3.0, 30, 0x1e293b, 0x0f172a);
    floorGrid.position.y = -0.001;
    this.scene.add(floorGrid);

    // Optical Breadboard Table
    const tableW = 0.92;
    const tableD = 0.68;
    const tableH = this.tableHeight;

    const tableGeo = new THREE.BoxGeometry(tableW, tableH, tableD);
    const gridTexture = this.createGridTexture();
    const tableMat = new THREE.MeshStandardMaterial({
      map: gridTexture,
      roughness: 0.55,
      metalness: 0.45,
    });
    const table = new THREE.Mesh(tableGeo, tableMat);
    table.position.set(-0.04, tableH / 2, 0.20);
    table.receiveShadow = true;
    this.scene.add(table);

    // Aluminum Edge Chamfer Border
    const borderGeo = new THREE.BoxGeometry(tableW + 0.02, tableH * 0.4, tableD + 0.02);
    const borderMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.8, roughness: 0.3 });
    const border = new THREE.Mesh(borderGeo, borderMat);
    border.position.set(-0.04, tableH * 0.2, 0.20);
    this.scene.add(border);

    // Elevated Mounting Risers for Arms (60mm elevated anodized aluminum blocks)
    const riserGeo = new THREE.BoxGeometry(0.14, this.pedestalHeight, 0.14);
    const plateLeaderMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.7, roughness: 0.3 });
    const plateFollowerMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.7, roughness: 0.3 });

    const plateLeader = new THREE.Mesh(riserGeo, plateLeaderMat);
    plateLeader.position.set(this.leaderOffset.x, tableH + this.pedestalHeight / 2, this.leaderOffset.z);
    plateLeader.receiveShadow = true;
    plateLeader.castShadow = true;
    this.scene.add(plateLeader);

    const plateFollower = new THREE.Mesh(riserGeo, plateFollowerMat);
    plateFollower.position.set(this.followerOffset.x, tableH + this.pedestalHeight / 2, this.followerOffset.z);
    plateFollower.receiveShadow = true;
    plateFollower.castShadow = true;
    this.scene.add(plateFollower);
  }

  setupAssemblyStation() {
    // 1. Dynamic Interactive Manipulation Cube
    const cubeGeo = new THREE.BoxGeometry(0.03, 0.03, 0.03);
    const cubeMat = new THREE.MeshStandardMaterial({
      color: 0x10b981,
      roughness: 0.3,
      metalness: 0.2,
    });
    this.cubeMesh = new THREE.Mesh(cubeGeo, cubeMat);
    this.cubeMesh.castShadow = true;
    this.cubeMesh.receiveShadow = true;
    // Initial position on tabletop directly in front of Follower
    this.cubeMesh.position.set(this.followerOffset.x, this.tableHeight + 0.015, 0.18);
    this.scene.add(this.cubeMesh);

    // 2. Goal Target Indicator (Translucent Glowing Sphere)
    const targetGeo = new THREE.SphereGeometry(0.016, 24, 24);
    const targetMat = new THREE.MeshStandardMaterial({
      color: 0xef4444,
      emissive: 0xef4444,
      emissiveIntensity: 0.8,
      transparent: true,
      opacity: 0.85,
    });
    this.targetMarker = new THREE.Mesh(targetGeo, targetMat);
    this.targetMarker.position.set(this.followerOffset.x, this.tableHeight + 0.08, 0.20);
    this.scene.add(this.targetMarker);

    // 3. 3 Color Sorting Bins (Red, Green, Blue) centered in Follower's reachable workspace
    this.bins = {};
    const binConfigs = [
      { id: 'red', color: 0xef4444, x: -0.09 + this.followerOffset.x, z: 0.22 },
      { id: 'green', color: 0x10b981, x: 0.00 + this.followerOffset.x, z: 0.26 },
      { id: 'blue', color: 0x3b82f6, x: 0.09 + this.followerOffset.x, z: 0.22 },
    ];

    binConfigs.forEach(b => {
      const binGroup = new THREE.Group();
      const baseGeo = new THREE.BoxGeometry(0.08, 0.006, 0.08);
      const wallMat = new THREE.MeshStandardMaterial({
        color: b.color,
        roughness: 0.4,
        metalness: 0.2,
        transparent: true,
        opacity: 0.88,
      });

      const base = new THREE.Mesh(baseGeo, wallMat);
      base.position.y = 0.003;
      base.receiveShadow = true;
      binGroup.add(base);

      // 4 perimeter walls
      const wallH = 0.035;
      const wallThick = 0.005;
      const w1 = new THREE.Mesh(new THREE.BoxGeometry(0.08, wallH, wallThick), wallMat);
      w1.position.set(0, wallH / 2, 0.0375);
      binGroup.add(w1);

      const w2 = new THREE.Mesh(new THREE.BoxGeometry(0.08, wallH, wallThick), wallMat);
      w2.position.set(0, wallH / 2, -0.0375);
      binGroup.add(w2);

      const w3 = new THREE.Mesh(new THREE.BoxGeometry(wallThick, wallH, 0.08), wallMat);
      w3.position.set(0.0375, wallH / 2, 0);
      binGroup.add(w3);

      const w4 = new THREE.Mesh(new THREE.BoxGeometry(wallThick, wallH, 0.08), wallMat);
      w4.position.set(-0.0375, wallH / 2, 0);
      binGroup.add(w4);

      binGroup.position.set(b.x, this.tableHeight, b.z);
      this.scene.add(binGroup);
      this.bins[b.id] = binGroup;
    });

    // Trajectory spline
    const splineGeo = new THREE.BufferGeometry();
    const splineMat = new THREE.LineBasicMaterial({ color: 0xf59e0b, linewidth: 2 });
    this.trajectoryLine = new THREE.Line(splineGeo, splineMat);
    this.scene.add(this.trajectoryLine);
  }

  loadDualArmCADMeshes() {
    const partsDef = [
      { name: 'Base', file: 'Base.stl', motor: 'Base_Motor.stl' },
      { name: 'Rotation_Pitch', file: 'Rotation_Pitch.stl', motor: 'Rotation_Pitch_Motor.stl' },
      { name: 'Upper_Arm', file: 'Upper_Arm.stl', motor: 'Upper_Arm_Motor.stl' },
      { name: 'Lower_Arm', file: 'Lower_Arm.stl', motor: 'Lower_Arm_Motor.stl' },
      { name: 'Wrist_Pitch_Roll', file: 'Wrist_Pitch_Roll.stl', motor: 'Wrist_Pitch_Roll_Motor.stl' },
      { name: 'Fixed_Jaw', file: 'Fixed_Jaw.stl', motor: 'Fixed_Jaw_Motor.stl' },
      { name: 'Moving_Jaw', file: 'Moving_Jaw.stl', motor: null },
    ];

    partsDef.forEach(p => {
      this.stlLoader.load(`/assets/meshes/${p.file}`, (geom) => {
        geom.computeVertexNormals();

        // 1. Leader Mesh (Amber Accent Brackets)
        const isAccent = ['Rotation_Pitch', 'Wrist_Pitch_Roll', 'Moving_Jaw'].includes(p.name);
        const lMat = isAccent ? this.matAmber : this.matCharcoal;
        const lMesh = new THREE.Mesh(geom, lMat);
        lMesh.matrixAutoUpdate = false;
        lMesh.castShadow = true;
        lMesh.receiveShadow = true;
        this.leaderGroup.add(lMesh);
        this.leaderMeshes[p.name] = lMesh;

        // 2. Follower Mesh (Cyan Accent Brackets)
        const fMat = isAccent ? this.matCyan : this.matCharcoal;
        const fMesh = new THREE.Mesh(geom.clone(), fMat);
        fMesh.matrixAutoUpdate = false;
        fMesh.castShadow = true;
        fMesh.receiveShadow = true;
        this.followerGroup.add(fMesh);
        this.followerMeshes[p.name] = fMesh;

        // Associated Motor Housing
        if (p.motor) {
          this.stlLoader.load(`/assets/meshes/${p.motor}`, (mGeom) => {
            mGeom.computeVertexNormals();

            const lMotor = new THREE.Mesh(mGeom, this.matMotor);
            lMotor.matrixAutoUpdate = false;
            lMotor.castShadow = true;
            this.leaderGroup.add(lMotor);
            this.leaderMotors[p.name] = lMotor;

            const fMotor = new THREE.Mesh(mGeom.clone(), this.matMotor);
            fMotor.matrixAutoUpdate = false;
            fMotor.castShadow = true;
            this.followerGroup.add(fMotor);
            this.followerMotors[p.name] = fMotor;
          });
        }
      });
    });
  }

  /**
   * Applies ground-truth MuJoCo body transforms directly to CAD STL link meshes.
   * Forward formula: M = [ (T @ R_m)_{row}, (T @ P_m) + offset ]
   */
  applyTransformsToArm(meshesDict, motorsDict, bodyTransforms, offsetX, offsetZ) {
    if (!bodyTransforms) return;

    for (const [name, data] of Object.entries(bodyTransforms)) {
      const mesh = meshesDict[name];
      if (mesh && data.mat && data.pos) {
        const p = data.pos;
        const m = data.mat;
        const tx = p[0] + offsetX;
        const ty = p[1] + this.tableHeight + this.pedestalHeight;
        const tz = p[2] + offsetZ;

        mesh.matrix.set(
          m[0], m[1], m[2], tx,
          m[3], m[4], m[5], ty,
          m[6], m[7], m[8], tz,
          0, 0, 0, 1
        );
        mesh.matrixWorldNeedsUpdate = true;

        const motor = motorsDict[name];
        if (motor) {
          motor.matrix.copy(mesh.matrix);
          motor.matrixWorldNeedsUpdate = true;
        }
      }
    }
  }

  updateFollowerTransforms(bodyTransforms) {
    this.applyTransformsToArm(
      this.followerMeshes,
      this.followerMotors,
      bodyTransforms,
      this.followerOffset.x,
      this.followerOffset.z
    );
  }

  updateLeaderTransforms(bodyTransforms) {
    this.applyTransformsToArm(
      this.leaderMeshes,
      this.leaderMotors,
      bodyTransforms,
      this.leaderOffset.x,
      this.leaderOffset.z
    );
  }

  updateAssemblyObjects(cubePos, targetPos, binPositions) {
    if (cubePos && this.cubeMesh) {
      this.cubeMesh.position.set(
        cubePos[0] + this.followerOffset.x,
        cubePos[1] + this.tableHeight,
        cubePos[2] + this.followerOffset.z
      );
    }

    if (targetPos && this.targetMarker) {
      this.targetMarker.position.set(
        targetPos[0] + this.followerOffset.x,
        targetPos[1] + this.tableHeight,
        targetPos[2] + this.followerOffset.z
      );
    }

    if (binPositions && this.bins) {
      for (const [id, pos] of Object.entries(binPositions)) {
        if (this.bins[id]) {
          this.bins[id].position.set(
            pos[0] + this.followerOffset.x,
            this.tableHeight,
            pos[2] + this.followerOffset.z
          );
        }
      }
    }
  }

  // Legacy fallback
  updatePhysicsBodyTransforms(bodyTransforms) {
    this.updateFollowerTransforms(bodyTransforms);
  }

  setTargetPosition(x, y, z) {
    if (this.targetMarker) {
      this.targetMarker.position.set(x + this.followerOffset.x, z + this.tableHeight, -y + this.followerOffset.z);
    }
  }

  updateTrajectoryPath(points) {
    if (!this.trajectoryLine || !points || points.length === 0) return;
    const vertices = [];
    points.forEach(p => {
      vertices.push(p[0] + this.followerOffset.x, p[2] + this.tableHeight, -p[1] + this.followerOffset.z);
    });
    this.trajectoryLine.geometry.setAttribute('position', new THREE.Float32BufferAttribute(vertices, 3));
    this.trajectoryLine.geometry.attributes.position.needsUpdate = true;
  }

  setView(viewName) {
    if (viewName === 'front') {
      this.camera.position.set(-0.05, 0.28, 0.85);
      this.controls.target.set(-0.05, 0.16, 0.15);
    } else if (viewName === 'top') {
      this.camera.position.set(-0.05, 0.95, 0.20);
      this.controls.target.set(-0.05, 0.10, 0.20);
    } else if (viewName === 'side') {
      this.camera.position.set(0.75, 0.28, 0.20);
      this.controls.target.set(0.10, 0.16, 0.20);
    } else {
      this.camera.position.set(0.0, 0.65, 0.95);
      this.controls.target.set(-0.05, 0.16, 0.16);
    }
  }

  onResize() {
    const w = this.canvas.parentElement.clientWidth;
    const h = this.canvas.parentElement.clientHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  animate() {
    requestAnimationFrame(this.animate);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}
