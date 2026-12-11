/**
 * Export canonical ATLAS-6R robot definition to standard, language-agnostic formats:
 *   - assets/atlas-6r.json  (exact kinematic, dynamic, capsule, workspace JSON spec)
 *   - assets/atlas-6r.urdf  (standard ROS URDF XML matching ATLAS-6R chain & limits)
 *   - assets/atlas-6r.glb   (spec-compliant binary glTF 2.0 3D mesh in home pose)
 *
 * Pure Node.js with zero external mesh dependencies.
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { ROBOT_MODEL } from '../packages/robot-model/index.js';
import { computeFK } from '../packages/kinematics/index.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ASSETS_DIR = path.resolve(__dirname, '../assets');

// ---------------------------------------------------------------------------
// 1. URDF Generator
// ---------------------------------------------------------------------------
function buildURDF() {
  const { d1, L2, L3, dTool, baseRadius } = ROBOT_MODEL.dimensions;
  const r = ROBOT_MODEL.linkRadii;
  const j = ROBOT_MODEL.joints;
  return `<?xml version="1.0"?>
<robot name="ATLAS-6R">
  <!-- Generated directly from packages/robot-model/index.js -->
  <material name="dark_slate"><color rgba="0.15 0.19 0.25 1.0"/></material>
  <material name="atlas_orange"><color rgba="0.92 0.48 0.08 1.0"/></material>
  <material name="steel"><color rgba="0.58 0.64 0.72 1.0"/></material>
  <material name="cyan_jaw"><color rgba="0.22 0.74 0.97 1.0"/></material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 ${(d1 / 2).toFixed(4)}" rpy="0 0 0"/>
      <geometry><cylinder radius="${r.base}" length="${d1}"/></geometry>
      <material name="dark_slate"/>
    </visual>
    <collision>
      <origin xyz="0 0 ${(d1 / 2).toFixed(4)}" rpy="0 0 0"/>
      <geometry><cylinder radius="${baseRadius}" length="${d1}"/></geometry>
    </collision>
  </link>

  <joint name="${j[0].name}" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 ${d1}" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="${j[0].min}" upper="${j[0].max}" effort="120" velocity="${j[0].maxVelocity}"/>
  </joint>

  <link name="shoulder_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.062"/></geometry>
      <material name="dark_slate"/>
    </visual>
  </link>

  <joint name="${j[1].name}" type="revolute">
    <parent link="shoulder_link"/>
    <child link="upper_arm_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="${j[1].min}" upper="${j[1].max}" effort="120" velocity="${j[1].maxVelocity}"/>
  </joint>

  <link name="upper_arm_link">
    <visual>
      <origin xyz="0 0 ${(L2 / 2).toFixed(4)}" rpy="0 0 0"/>
      <geometry><cylinder radius="${r.upperArm}" length="${L2}"/></geometry>
      <material name="atlas_orange"/>
    </visual>
    <collision>
      <origin xyz="0 0 ${(L2 / 2).toFixed(4)}" rpy="0 0 0"/>
      <geometry><cylinder radius="${r.upperArm}" length="${L2}"/></geometry>
    </collision>
  </link>

  <joint name="${j[2].name}" type="revolute">
    <parent link="upper_arm_link"/>
    <child link="forearm_link"/>
    <origin xyz="0 0 ${L2}" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="${j[2].min}" upper="${j[2].max}" effort="80" velocity="${j[2].maxVelocity}"/>
  </joint>

  <link name="forearm_link">
    <visual>
      <origin xyz="${(L3 / 2).toFixed(4)} 0 0" rpy="0 1.5707963 0"/>
      <geometry><cylinder radius="${r.forearm}" length="${L3}"/></geometry>
      <material name="atlas_orange"/>
    </visual>
    <collision>
      <origin xyz="${(L3 / 2).toFixed(4)} 0 0" rpy="0 1.5707963 0"/>
      <geometry><cylinder radius="${r.forearm}" length="${L3}"/></geometry>
    </collision>
  </link>

  <joint name="${j[3].name}" type="revolute">
    <parent link="forearm_link"/>
    <child link="wrist_roll_link"/>
    <origin xyz="${L3} 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="${j[3].min}" upper="${j[3].max}" effort="40" velocity="${j[3].maxVelocity}"/>
  </joint>

  <link name="wrist_roll_link"/>

  <joint name="${j[4].name}" type="revolute">
    <parent link="wrist_roll_link"/>
    <child link="wrist_pitch_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="${j[4].min}" upper="${j[4].max}" effort="40" velocity="${j[4].maxVelocity}"/>
  </joint>

  <link name="wrist_pitch_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.04"/></geometry>
      <material name="steel"/>
    </visual>
  </link>

  <joint name="${j[5].name}" type="revolute">
    <parent link="wrist_pitch_link"/>
    <child link="gripper_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="${j[5].min}" upper="${j[5].max}" effort="25" velocity="${j[5].maxVelocity}"/>
  </joint>

  <link name="gripper_link">
    <visual>
      <origin xyz="${(dTool * 0.45).toFixed(4)} 0 0" rpy="0 1.5707963 0"/>
      <geometry><cylinder radius="${r.gripper}" length="${(dTool * 0.7).toFixed(4)}"/></geometry>
      <material name="steel"/>
    </visual>
    <visual>
      <origin xyz="${(dTool * 0.85).toFixed(4)} 0.04 0" rpy="0 0 0"/>
      <geometry><box size="0.055 0.012 0.026"/></geometry>
      <material name="cyan_jaw"/>
    </visual>
    <visual>
      <origin xyz="${(dTool * 0.85).toFixed(4)} -0.04 0" rpy="0 0 0"/>
      <geometry><box size="0.055 0.012 0.026"/></geometry>
      <material name="cyan_jaw"/>
    </visual>
  </link>

  <joint name="tcp_fixed" type="fixed">
    <parent link="gripper_link"/>
    <child link="tcp_link"/>
    <origin xyz="${dTool} 0 0" rpy="0 1.5707963 0"/>
  </joint>
  <link name="tcp_link"/>
</robot>
`;
}

// ---------------------------------------------------------------------------
// 2. Minimal Spec-Compliant Binary glTF 2.0 (.glb) Generator
// ---------------------------------------------------------------------------

/** Convert ATLAS Z-up [x, y, z] -> glTF Y-up [x, z, -y] */
function toGltfPos([x, y, z]) {
  return [x, z, -y];
}

function makeCylinderMesh(aWorld, bWorld, radius, radialSegs = 16) {
  const a = toGltfPos(aWorld);
  const b = toGltfPos(bWorld);
  const dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
  const len = Math.hypot(dx, dy, dz) || 1e-6;
  const uy = [dx / len, dy / len, dz / len];
  const ref = Math.abs(uy[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
  // ux = normalize(cross(ref, uy))
  let ux = [
    ref[1] * uy[2] - ref[2] * uy[1],
    ref[2] * uy[0] - ref[0] * uy[2],
    ref[0] * uy[1] - ref[1] * uy[0],
  ];
  const uxLen = Math.hypot(ux[0], ux[1], ux[2]) || 1;
  ux = [ux[0] / uxLen, ux[1] / uxLen, ux[2] / uxLen];
  const uz = [
    uy[1] * ux[2] - uy[2] * ux[1],
    uy[2] * ux[0] - uy[0] * ux[2],
    uy[0] * ux[1] - uy[1] * ux[0],
  ];

  const positions = [];
  const normals = [];
  const indices = [];

  for (let ring = 0; ring < 2; ring++) {
    const center = ring === 0 ? a : b;
    for (let i = 0; i < radialSegs; i++) {
      const th = (i / radialSegs) * Math.PI * 2;
      const c = Math.cos(th), s = Math.sin(th);
      const nx = ux[0] * c + uz[0] * s;
      const ny = ux[1] * c + uz[1] * s;
      const nz = ux[2] * c + uz[2] * s;
      positions.push(center[0] + nx * radius, center[1] + ny * radius, center[2] + nz * radius);
      normals.push(nx, ny, nz);
    }
  }
  for (let i = 0; i < radialSegs; i++) {
    const iNext = (i + 1) % radialSegs;
    const b0 = i, b1 = iNext;
    const t0 = radialSegs + i, t1 = radialSegs + iNext;
    indices.push(b0, b1, t1, b0, t1, t0);
  }

  // Caps
  const botCenterIdx = positions.length / 3;
  positions.push(...a);
  normals.push(-uy[0], -uy[1], -uy[2]);
  const topCenterIdx = positions.length / 3;
  positions.push(...b);
  normals.push(uy[0], uy[1], uy[2]);
  for (let i = 0; i < radialSegs; i++) {
    const iNext = (i + 1) % radialSegs;
    indices.push(botCenterIdx, iNext, i);
    indices.push(topCenterIdx, radialSegs + i, radialSegs + iNext);
  }

  return { positions: new Float32Array(positions), normals: new Float32Array(normals), indices: new Uint16Array(indices) };
}

function makeBoxMesh(centerWorld, sizeWorld) {
  const c = toGltfPos(centerWorld);
  const hx = sizeWorld[0] / 2;
  const hy = sizeWorld[2] / 2; // world Z -> glTF Y
  const hz = sizeWorld[1] / 2; // world Y -> glTF Z
  const faces = [
    { n: [1, 0, 0], v: [[hx,-hy,-hz],[hx,hy,-hz],[hx,hy,hz],[hx,-hy,hz]] },
    { n: [-1, 0, 0], v: [[-hx,-hy,hz],[-hx,hy,hz],[-hx,hy,-hz],[-hx,-hy,-hz]] },
    { n: [0, 1, 0], v: [[-hx,hy,-hz],[-hx,hy,hz],[hx,hy,hz],[hx,hy,-hz]] },
    { n: [0, -1, 0], v: [[-hx,-hy,hz],[-hx,-hy,-hz],[hx,-hy,-hz],[hx,-hy,hz]] },
    { n: [0, 0, 1], v: [[-hx,-hy,hz],[hx,-hy,hz],[hx,hy,hz],[-hx,hy,hz]] },
    { n: [0, 0, -1], v: [[hx,-hy,-hz],[-hx,-hy,-hz],[-hx,hy,-hz],[hx,hy,-hz]] },
  ];
  const positions = [];
  const normals = [];
  const indices = [];
  faces.forEach((f, fi) => {
    const base = fi * 4;
    for (const v of f.v) {
      positions.push(c[0] + v[0], c[1] + v[1], c[2] + v[2]);
      normals.push(...f.n);
    }
    indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
  });
  return { positions: new Float32Array(positions), normals: new Float32Array(normals), indices: new Uint16Array(indices) };
}

function buildGLB() {
  const fk = computeFK(ROBOT_MODEL.homeJoints);
  const p = fk.points;
  const r = ROBOT_MODEL.linkRadii;

  const materials = [
    { name: 'DarkSlate', pbrMetallicRoughness: { baseColorFactor: [0.15, 0.19, 0.25, 1], metallicFactor: 0.65, roughnessFactor: 0.45 } },
    { name: 'AtlasOrange', pbrMetallicRoughness: { baseColorFactor: [0.92, 0.48, 0.08, 1], metallicFactor: 0.25, roughnessFactor: 0.35 } },
    { name: 'Steel', pbrMetallicRoughness: { baseColorFactor: [0.58, 0.64, 0.72, 1], metallicFactor: 0.85, roughnessFactor: 0.25 } },
    { name: 'CyanJaw', pbrMetallicRoughness: { baseColorFactor: [0.22, 0.74, 0.97, 1], metallicFactor: 0.55, roughnessFactor: 0.35 } },
  ];

  const parts = [
    { name: 'base_plate', mat: 0, geo: makeCylinderMesh([0, 0, 0], [0, 0, 0.04], 0.14) },
    { name: 'base_pedestal', mat: 0, geo: makeCylinderMesh([0, 0, 0.04], p.shoulder, r.base) },
    { name: 'upper_arm', mat: 1, geo: makeCylinderMesh(p.shoulder, p.elbow, r.upperArm) },
    { name: 'forearm', mat: 1, geo: makeCylinderMesh(p.elbow, p.wrist, r.forearm) },
    { name: 'wrist_flange', mat: 2, geo: makeCylinderMesh(p.wrist, p.flange, r.wrist) },
    { name: 'gripper_palm', mat: 0, geo: makeBoxMesh([p.tcp[0], p.tcp[1], p.tcp[2] + 0.055], [0.05, 0.11, 0.026]) },
    { name: 'gripper_jaw_left', mat: 3, geo: makeBoxMesh([p.tcp[0], p.tcp[1] + 0.048, p.tcp[2] + 0.02], [0.026, 0.012, 0.065]) },
    { name: 'gripper_jaw_right', mat: 3, geo: makeBoxMesh([p.tcp[0], p.tcp[1] - 0.048, p.tcp[2] + 0.02], [0.026, 0.012, 0.065]) },
  ];

  const chunks = [];
  let byteOffset = 0;
  const bufferViews = [];
  const accessors = [];
  const meshes = [];
  const nodes = [];

  const appendBin = (typedArray, target) => {
    const raw = Buffer.from(typedArray.buffer, typedArray.byteOffset, typedArray.byteLength);
    const pad = (4 - (raw.length % 4)) % 4;
    const padded = pad ? Buffer.concat([raw, Buffer.alloc(pad)]) : raw;
    const viewIdx = bufferViews.length;
    bufferViews.push({ buffer: 0, byteOffset, byteLength: raw.length, ...(target ? { target } : {}) });
    chunks.push(padded);
    byteOffset += padded.length;
    return viewIdx;
  };

  for (const part of parts) {
    const { positions, normals, indices } = part.geo;
    let min = [Infinity, Infinity, Infinity];
    let max = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < positions.length; i += 3) {
      for (let k = 0; k < 3; k++) {
        min[k] = Math.min(min[k], positions[i + k]);
        max[k] = Math.max(max[k], positions[i + k]);
      }
    }

    const posView = appendBin(positions, 34962);
    const normView = appendBin(normals, 34962);
    const idxView = appendBin(indices, 34963);

    const posAcc = accessors.length;
    accessors.push({ bufferView: posView, componentType: 5126, count: positions.length / 3, type: 'VEC3', min, max });
    const normAcc = accessors.length;
    accessors.push({ bufferView: normView, componentType: 5126, count: normals.length / 3, type: 'VEC3' });
    const idxAcc = accessors.length;
    accessors.push({ bufferView: idxView, componentType: 5123, count: indices.length, type: 'SCALAR' });

    const meshIdx = meshes.length;
    meshes.push({
      name: part.name,
      primitives: [{ attributes: { POSITION: posAcc, NORMAL: normAcc }, indices: idxAcc, material: part.mat }],
    });
    nodes.push({ name: part.name, mesh: meshIdx });
  }

  const binBuf = Buffer.concat(chunks);
  const gltf = {
    asset: { version: '2.0', generator: 'PROJECT-ATLAS-Exporter' },
    scene: 0,
    scenes: [{ name: 'ATLAS-6R', nodes: nodes.map((_, i) => i) }],
    nodes,
    meshes,
    materials,
    accessors,
    bufferViews,
    buffers: [{ byteLength: binBuf.length }],
  };

  let jsonBuf = Buffer.from(JSON.stringify(gltf), 'utf8');
  const jsonPad = (4 - (jsonBuf.length % 4)) % 4;
  if (jsonPad) jsonBuf = Buffer.concat([jsonBuf, Buffer.alloc(jsonPad, 0x20)]);

  const totalLen = 12 + 8 + jsonBuf.length + 8 + binBuf.length;
  const header = Buffer.alloc(12);
  header.writeUInt32LE(0x46546c67, 0); // "glTF"
  header.writeUInt32LE(2, 4);          // version 2
  header.writeUInt32LE(totalLen, 8);

  const jsonChunkHdr = Buffer.alloc(8);
  jsonChunkHdr.writeUInt32LE(jsonBuf.length, 0);
  jsonChunkHdr.writeUInt32LE(0x4e4f534a, 4); // "JSON"

  const binChunkHdr = Buffer.alloc(8);
  binChunkHdr.writeUInt32LE(binBuf.length, 0);
  binChunkHdr.writeUInt32LE(0x004e4942, 4); // "BIN\0"

  return Buffer.concat([header, jsonChunkHdr, jsonBuf, binChunkHdr, binBuf]);
}

fs.mkdirSync(ASSETS_DIR, { recursive: true });
fs.writeFileSync(path.join(ASSETS_DIR, 'atlas-6r.json'), JSON.stringify(ROBOT_MODEL, null, 2), 'utf8');
fs.writeFileSync(path.join(ASSETS_DIR, 'atlas-6r.urdf'), buildURDF(), 'utf8');
const glb = buildGLB();
fs.writeFileSync(path.join(ASSETS_DIR, 'atlas-6r.glb'), glb);
console.log(`Exported assets/atlas-6r.json, assets/atlas-6r.urdf, assets/atlas-6r.glb (${glb.length} bytes)`);
