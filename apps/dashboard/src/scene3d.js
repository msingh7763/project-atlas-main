/**
 * Interactive Three.js 3D Workcell Renderer for ATLAS-6R.
 *
 * Strictly visual — consumes deterministic FK points and simulation frames
 * from `packages/kinematics` and `packages/simulation-engine` without implementing
 * any separate physics or collision logic.
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { ROBOT_MODEL } from '../../../packages/robot-model/index.js';
import { computeFK } from '../../../packages/kinematics/index.js';

function createSegmentMesh(radius, material) {
  const geo = new THREE.CylinderGeometry(radius, radius, 1, 20);
  const mesh = new THREE.Mesh(geo, material);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

function orientCylinderBetween(mesh, a, b) {
  const vA = new THREE.Vector3(a[0], a[1], a[2]);
  const vB = new THREE.Vector3(b[0], b[1], b[2]);
  const dir = new THREE.Vector3().subVectors(vB, vA);
  const len = dir.length();
  mesh.visible = len > 1e-5;
  if (!mesh.visible) return;
  mesh.position.copy(vA).addScaledVector(dir, 0.5);
  mesh.scale.set(1, len, 1);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
}

function mat3ToMatrix4(R, pos) {
  const m = new THREE.Matrix4();
  m.set(
    R[0][0], R[0][1], R[0][2], pos[0],
    R[1][0], R[1][1], R[1][2], pos[1],
    R[2][0], R[2][1], R[2][2], pos[2],
    0, 0, 0, 1
  );
  return m;
}

export class AtlasScene3D {
  constructor(container) {
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0b1017);

    // Native Z-up camera matching simulation world coordinates 1:1
    const w = container.clientWidth || 800;
    const h = container.clientHeight || 500;
    this.camera = new THREE.PerspectiveCamera(42, w / h, 0.02, 20);
    this.camera.up.set(0, 0, 1);
    this.resetCamera();

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.target.set(0.35, 0, 0.25);
    this.controls.update();

    this._setupLighting();
    this._setupStaticEnvironment();
    this._setupRobotVisuals();
    this._setupDynamicGroups();

    this._onResize = () => this.resize();
    window.addEventListener('resize', this._onResize);

    const animate = () => {
      this._rafId = requestAnimationFrame(animate);
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
    };
    animate();
  }

  resetCamera() {
    this.camera.position.set(1.32, -0.95, 0.92);
    if (this.controls) {
      this.controls.target.set(0.35, 0, 0.24);
      this.controls.update();
    }
  }

  resize() {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    if (!w || !h) return;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  _setupLighting() {
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.9);
    hemi.position.set(0, 0, 3);
    this.scene.add(hemi);

    const dir = new THREE.DirectionalLight(0xffffff, 1.15);
    dir.position.set(1.6, -1.2, 2.4);
    dir.castShadow = true;
    dir.shadow.mapSize.set(1024, 1024);
    this.scene.add(dir);

    const rim = new THREE.DirectionalLight(0x38bdf8, 0.45);
    rim.position.set(-1.2, 1.4, 1.2);
    this.scene.add(rim);
  }

  _setupStaticEnvironment() {
    // Worktable floor at z = 0
    const tableGeo = new THREE.PlaneGeometry(2.4, 2.4);
    const tableMat = new THREE.MeshStandardMaterial({
      color: 0x141c27,
      roughness: 0.85,
      metalness: 0.15,
    });
    const table = new THREE.Mesh(tableGeo, tableMat);
    table.position.set(0.15, 0, -0.001);
    table.receiveShadow = true;
    this.scene.add(table);

    // Z-up grid on XY plane
    const grid = new THREE.GridHelper(2.0, 20, 0x334155, 0x1e293b);
    grid.rotation.x = Math.PI / 2;
    grid.position.set(0.15, 0, 0.0005);
    this.scene.add(grid);

    // World coordinate axes (X=red, Y=green, Z=blue)
    const axes = new THREE.AxesHelper(0.28);
    axes.position.set(0, 0, 0.002);
    this.scene.add(axes);
  }

  _setupRobotVisuals() {
    const matDark = new THREE.MeshStandardMaterial({ color: 0x263140, roughness: 0.45, metalness: 0.65 });
    const matOrange = new THREE.MeshStandardMaterial({ color: 0xea7a15, roughness: 0.35, metalness: 0.25 });
    const matMetal = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.25, metalness: 0.85 });
    const matJaw = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.35, metalness: 0.55 });

    this.robotGroup = new THREE.Group();
    this.scene.add(this.robotGroup);

    // Base pedestal
    const basePlate = new THREE.Mesh(new THREE.CylinderGeometry(0.135, 0.145, 0.04, 28), matDark);
    basePlate.rotation.x = Math.PI / 2;
    basePlate.position.set(0, 0, 0.02);
    this.robotGroup.add(basePlate);

    this.baseColumn = createSegmentMesh(0.082, matDark);
    orientCylinderBetween(this.baseColumn, [0, 0, 0.02], [0, 0, ROBOT_MODEL.dimensions.d1]);
    this.robotGroup.add(this.baseColumn);

    // Joint housings
    const jointGeo = new THREE.SphereGeometry(0.062, 20, 16);
    this.jointShoulder = new THREE.Mesh(jointGeo, matDark);
    this.jointElbow = new THREE.Mesh(new THREE.SphereGeometry(0.052, 20, 16), matDark);
    this.jointWrist = new THREE.Mesh(new THREE.SphereGeometry(0.040, 18, 14), matMetal);
    this.robotGroup.add(this.jointShoulder, this.jointElbow, this.jointWrist);

    // Links
    this.linkUpper = createSegmentMesh(ROBOT_MODEL.linkRadii.upperArm, matOrange);
    this.linkForearm = createSegmentMesh(ROBOT_MODEL.linkRadii.forearm, matOrange);
    this.linkWrist = createSegmentMesh(ROBOT_MODEL.linkRadii.wrist, matMetal);
    this.robotGroup.add(this.linkUpper, this.linkForearm, this.linkWrist);

    // Parallel-jaw gripper assembly anchored at TCP frame
    this.tcpGroup = new THREE.Group();
    const palm = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.11, 0.026), matDark);
    palm.position.set(0, 0, -0.055);
    this.tcpGroup.add(palm);

    this.jawLeft = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.012, 0.065), matJaw);
    this.jawRight = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.012, 0.065), matJaw);
    this.tcpGroup.add(this.jawLeft, this.jawRight);

    // Small TCP triad
    const tcpAxes = new THREE.AxesHelper(0.08);
    this.tcpGroup.add(tcpAxes);
    this.robotGroup.add(this.tcpGroup);
  }

  _setupDynamicGroups() {
    this.scenarioGroup = new THREE.Group();
    this.objectsGroup = new THREE.Group();
    this.overlayGroup = new THREE.Group();
    this.scene.add(this.scenarioGroup, this.objectsGroup, this.overlayGroup);

    this.objectMeshes = new Map();

    // Executed trajectory line (emerald)
    const execGeo = new THREE.BufferGeometry();
    const execMat = new THREE.LineBasicMaterial({ color: 0x22c55e, linewidth: 2 });
    this.executedLine = new THREE.Line(execGeo, execMat);
    this.overlayGroup.add(this.executedLine);

    // Planned trajectory line (dashed cyan)
    const planGeo = new THREE.BufferGeometry();
    const planMat = new THREE.LineDashedMaterial({ color: 0x38bdf8, dashSize: 0.03, gapSize: 0.02 });
    this.plannedLine = new THREE.Line(planGeo, planMat);
    this.overlayGroup.add(this.plannedLine);

    // Target pose marker
    this.targetMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.014, 14, 14),
      new THREE.MeshBasicMaterial({ color: 0x38bdf8, wireframe: true })
    );
    this.targetMarker.visible = false;
    this.overlayGroup.add(this.targetMarker);

    // Collision highlight sphere
    this.collisionMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.055, 16, 16),
      new THREE.MeshBasicMaterial({ color: 0xef4444, wireframe: true })
    );
    this.collisionMarker.visible = false;
    this.overlayGroup.add(this.collisionMarker);
  }

  loadScenarioVisuals(scenario) {
    // Clear previous scenario geometry
    while (this.scenarioGroup.children.length) this.scenarioGroup.remove(this.scenarioGroup.children[0]);
    while (this.objectsGroup.children.length) this.objectsGroup.remove(this.objectsGroup.children[0]);
    this.objectMeshes.clear();

    // Workspace wireframe box
    const ws = scenario.workspace || ROBOT_MODEL.workspace;
    const wx = ws.xMax - ws.xMin;
    const wy = ws.yMax - ws.yMin;
    const wz = ws.zMax - ws.zMin;
    const wsEdges = new THREE.EdgesGeometry(new THREE.BoxGeometry(wx, wy, wz));
    const wsLines = new THREE.LineSegments(
      wsEdges,
      new THREE.LineBasicMaterial({ color: 0x334155, transparent: true, opacity: 0.5 })
    );
    wsLines.position.set((ws.xMin + ws.xMax) / 2, (ws.yMin + ws.yMax) / 2, (ws.zMin + ws.zMax) / 2);
    this.scenarioGroup.add(wsLines);

    // Platforms
    for (const p of scenario.platforms || []) {
      const color = p.role === 'destination' ? 0x10b981 : 0x0284c7;
      const mat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.6, metalness: 0.35 });
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(p.size[0], p.size[1], p.size[2]), mat);
      mesh.position.set(p.position[0], p.position[1], p.position[2]);
      mesh.rotation.z = p.yaw || 0;
      mesh.receiveShadow = true;
      this.scenarioGroup.add(mesh);

      // Colored rim outline
      const rim = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.BoxGeometry(p.size[0], p.size[1], p.size[2])),
        new THREE.LineBasicMaterial({ color })
      );
      rim.position.copy(mesh.position);
      rim.rotation.z = p.yaw || 0;
      this.scenarioGroup.add(rim);
    }

    // Destination tolerance ring on top of destination platform
    if (scenario.destination) {
      const d = scenario.destination;
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(Math.max(0.005, d.tolerance - 0.004), d.tolerance + 0.004, 36),
        new THREE.MeshBasicMaterial({ color: 0x22c55e, side: THREE.DoubleSide })
      );
      ring.position.set(d.position[0], d.position[1], (d.surfaceZ ?? 0.04) + 0.002);
      this.scenarioGroup.add(ring);
    }

    // Obstacles
    for (const obs of scenario.obstacles || []) {
      const obsMat = new THREE.MeshStandardMaterial({
        color: 0xb91c1c,
        roughness: 0.45,
        metalness: 0.2,
        transparent: true,
        opacity: 0.82,
      });
      let mesh;
      if (obs.type === 'cylinder') {
        mesh = new THREE.Mesh(new THREE.CylinderGeometry(obs.radius, obs.radius, obs.height, 24), obsMat);
        mesh.rotation.x = Math.PI / 2;
      } else {
        mesh = new THREE.Mesh(new THREE.BoxGeometry(obs.size[0], obs.size[1], obs.size[2]), obsMat);
        mesh.rotation.z = obs.yaw || 0;
      }
      mesh.position.set(obs.position[0], obs.position[1], obs.position[2]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.scenarioGroup.add(mesh);

      const wire = new THREE.LineSegments(
        new THREE.EdgesGeometry(mesh.geometry),
        new THREE.LineBasicMaterial({ color: 0xfbbf24 })
      );
      wire.position.copy(mesh.position);
      wire.rotation.copy(mesh.rotation);
      this.scenarioGroup.add(wire);
    }

    // Energy modules
    for (const obj of scenario.objects || []) {
      const group = new THREE.Group();
      const body = new THREE.Mesh(
        new THREE.BoxGeometry(obj.size[0], obj.size[1], obj.size[2]),
        new THREE.MeshStandardMaterial({
          color: 0x0ea5e9,
          emissive: 0x0369a1,
          emissiveIntensity: 0.55,
          roughness: 0.25,
          metalness: 0.4,
        })
      );
      body.castShadow = true;
      group.add(body);

      const cap = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.BoxGeometry(obj.size[0], obj.size[1], obj.size[2])),
        new THREE.LineBasicMaterial({ color: 0xe0f2fe })
      );
      group.add(cap);

      group.position.set(obj.position[0], obj.position[1], obj.position[2]);
      group.rotation.z = obj.yaw || 0;
      this.objectsGroup.add(group);
      this.objectMeshes.set(obj.id, group);
    }

    this.setExecutedPath([]);
    this.setPlannedPath([]);
    this.setCollisionMarker(null);
  }

  updateRobotPose(joints, jawWidth = ROBOT_MODEL.gripper.openWidth, objectsSnapshot = null) {
    const fk = computeFK(joints);
    const p = fk.points;

    this.jointShoulder.position.set(p.shoulder[0], p.shoulder[1], p.shoulder[2]);
    this.jointElbow.position.set(p.elbow[0], p.elbow[1], p.elbow[2]);
    this.jointWrist.position.set(p.wrist[0], p.wrist[1], p.wrist[2]);

    orientCylinderBetween(this.linkUpper, p.shoulder, p.elbow);
    orientCylinderBetween(this.linkForearm, p.elbow, p.wrist);
    orientCylinderBetween(this.linkWrist, p.wrist, p.flange);

    // Position TCP gripper assembly directly from exact FK rotation + position
    const m = mat3ToMatrix4(fk.tcp.orientation.rotationMatrix, fk.tcp.position);
    this.tcpGroup.matrixAutoUpdate = false;
    this.tcpGroup.matrix.copy(m);

    const halfGap = Math.max(0.014, jawWidth * 0.5 + 0.006);
    this.jawLeft.position.set(0, halfGap, -0.02);
    this.jawRight.position.set(0, -halfGap, -0.02);

    if (objectsSnapshot) {
      for (const [id, st] of Object.entries(objectsSnapshot)) {
        const mesh = this.objectMeshes.get(id);
        if (mesh) {
          mesh.position.set(st.position[0], st.position[1], st.position[2]);
          mesh.rotation.set(0, 0, st.yaw || 0);
        }
      }
    }
  }

  setExecutedPath(points) {
    const verts = points.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
    this.executedLine.geometry.dispose();
    this.executedLine.geometry = new THREE.BufferGeometry().setFromPoints(verts);
  }

  setPlannedPath(points) {
    const verts = points.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
    this.plannedLine.geometry.dispose();
    this.plannedLine.geometry = new THREE.BufferGeometry().setFromPoints(verts);
    this.plannedLine.computeLineDistances();
    if (points.length) {
      const last = points[points.length - 1];
      this.targetMarker.position.set(last[0], last[1], last[2]);
      this.targetMarker.visible = true;
    } else {
      this.targetMarker.visible = false;
    }
  }

  setCollisionMarker(point) {
    if (point) {
      this.collisionMarker.position.set(point[0], point[1], point[2]);
      this.collisionMarker.visible = true;
    } else {
      this.collisionMarker.visible = false;
    }
  }
}
