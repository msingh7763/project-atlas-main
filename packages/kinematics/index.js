/**
 * Deterministic 6-DOF Forward and Analytical Inverse Kinematics for ATLAS-6R.
 *
 * Pure ES module with zero external or renderer dependencies.
 * All matrices are 3x3 row-major arrays [[r00,r01,r02],[r10,r11,r12],[r20,r21,r22]].
 */

import { ROBOT_MODEL, validateJointLimits } from '../robot-model/index.js';

const EPS = 1e-9;

// ---------------------------------------------------------------------------
// 3D Vector & Rotation Matrix Primitives
// ---------------------------------------------------------------------------

export function vecAdd(a, b) {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function vecSub(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function vecScale(a, s) {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function vecDot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function vecCross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function vecNorm(a) {
  return Math.hypot(a[0], a[1], a[2]);
}

export function vecDist(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

export function mat3Mul(A, B) {
  const C = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
    }
  }
  return C;
}

export function mat3Transpose(A) {
  return [
    [A[0][0], A[1][0], A[2][0]],
    [A[0][1], A[1][1], A[2][1]],
    [A[0][2], A[1][2], A[2][2]],
  ];
}

export function mat3Vec(A, v) {
  return [
    A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
    A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
    A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2],
  ];
}

export function rotX(a) {
  const c = Math.cos(a);
  const s = Math.sin(a);
  return [
    [1, 0, 0],
    [0, c, -s],
    [0, s, c],
  ];
}

export function rotY(a) {
  const c = Math.cos(a);
  const s = Math.sin(a);
  return [
    [c, 0, s],
    [0, 1, 0],
    [-s, 0, c],
  ];
}

export function rotZ(a) {
  const c = Math.cos(a);
  const s = Math.sin(a);
  return [
    [c, -s, 0],
    [s, c, 0],
    [0, 0, 1],
  ];
}

export function wrapPi(a) {
  let x = ((a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;
  if (x <= -Math.PI) x += 2 * Math.PI;
  return x;
}

/**
 * Convert 3x3 rotation matrix to unit quaternion [x, y, z, w].
 */
export function mat3ToQuaternion(R) {
  const tr = R[0][0] + R[1][1] + R[2][2];
  let qw, qx, qy, qz;
  if (tr > 0) {
    const S = Math.sqrt(tr + 1.0) * 2;
    qw = 0.25 * S;
    qx = (R[2][1] - R[1][2]) / S;
    qy = (R[0][2] - R[2][0]) / S;
    qz = (R[1][0] - R[0][1]) / S;
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    const S = Math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
    qw = (R[2][1] - R[1][2]) / S;
    qx = 0.25 * S;
    qy = (R[0][1] + R[1][0]) / S;
    qz = (R[0][2] + R[2][0]) / S;
  } else if (R[1][1] > R[2][2]) {
    const S = Math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
    qw = (R[0][2] - R[2][0]) / S;
    qx = (R[0][1] + R[1][0]) / S;
    qy = 0.25 * S;
    qz = (R[1][2] + R[2][1]) / S;
  } else {
    const S = Math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
    qw = (R[1][0] - R[0][1]) / S;
    qx = (R[0][2] + R[2][0]) / S;
    qy = (R[1][2] + R[2][1]) / S;
    qz = 0.25 * S;
  }
  const n = Math.hypot(qx, qy, qz, qw) || 1;
  return [qx / n, qy / n, qz / n, qw / n];
}

/**
 * Convert quaternion [x, y, z, w] to 3x3 rotation matrix.
 */
export function quaternionToMat3(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < EPS) throw new Error('Invalid zero-norm quaternion');
  const x = q[0] / n;
  const y = q[1] / n;
  const z = q[2] / n;
  const w = q[3] / n;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

/**
 * Convert ZYX intrinsic Euler angles { roll, pitch, yaw } (RotZ(yaw) * RotY(pitch) * RotX(roll)) to 3x3 matrix.
 */
export function eulerZYXToMat3({ roll = 0, pitch = 0, yaw = 0 }) {
  return mat3Mul(mat3Mul(rotZ(yaw), rotY(pitch)), rotX(roll));
}

/**
 * Extract ZYX Euler angles { roll, pitch, yaw } from a 3x3 rotation matrix.
 */
export function mat3ToEulerZYX(R) {
  const sp = Math.max(-1, Math.min(1, -R[2][0]));
  const pitch = Math.asin(sp);
  let roll, yaw;
  if (Math.abs(Math.cos(pitch)) > 1e-6) {
    roll = Math.atan2(R[2][1], R[2][2]);
    yaw = Math.atan2(R[1][0], R[0][0]);
  } else {
    roll = 0;
    yaw = Math.atan2(-R[0][1], R[1][1]);
  }
  return { roll, pitch, yaw };
}

/**
 * Rotation matrix from J6 frame to TCP frame:
 * RotY(+pi/2) maps J6 +X (flange approach axis) to TCP +Z.
 */
const R_6_TCP = [
  [0, 0, 1],
  [0, 1, 0],
  [-1, 0, 0],
];
const R_TCP_6 = mat3Transpose(R_6_TCP);

/**
 * Helper: build a standard top-down grasp rotation matrix (TCP +Z pointing straight down [0,0,-1])
 * rotated around world +Z by `yaw` (radians).
 */
export function topDownRotationMatrix(yaw = 0) {
  const baseDown = [
    [-1, 0, 0],
    [0, 1, 0],
    [0, 0, -1],
  ];
  return mat3Mul(rotZ(yaw), baseDown);
}

/**
 * Helper: create a top-down target pose object at [x, y, z] with jaw rotation `yaw`.
 */
export function createTopDownPose(position, yaw = 0) {
  const R = topDownRotationMatrix(yaw);
  return {
    position: [position[0], position[1], position[2]],
    orientation: {
      rotationMatrix: R,
      quaternion: mat3ToQuaternion(R),
      euler: mat3ToEulerZYX(R),
    },
    yaw,
  };
}

/**
 * Parse a flexible user/candidate targetPose into { position: [x,y,z], rotationMatrix: 3x3 }.
 * Accepts:
 *   - { position: [x,y,z], yaw? } (defaults to top-down approach with optional yaw)
 *   - { position: [x,y,z], orientation: { rotationMatrix | quaternion | euler } }
 */
export function normalizeTargetPose(targetPose) {
  if (!targetPose || !Array.isArray(targetPose.position) || targetPose.position.length !== 3) {
    return { ok: false, reason: 'targetPose.position must be a 3-element [x, y, z] number array' };
  }
  const pos = targetPose.position;
  if (!pos.every((v) => typeof v === 'number' && Number.isFinite(v))) {
    return { ok: false, reason: 'targetPose.position values must be finite numbers' };
  }

  let R = null;
  if (targetPose.orientation) {
    const o = targetPose.orientation;
    if (Array.isArray(o.rotationMatrix) && o.rotationMatrix.length === 3) {
      R = o.rotationMatrix;
    } else if (Array.isArray(o.quaternion) && o.quaternion.length === 4) {
      try {
        R = quaternionToMat3(o.quaternion);
      } catch (err) {
        return { ok: false, reason: err.message };
      }
    } else if (o.euler && typeof o.euler === 'object') {
      R = eulerZYXToMat3(o.euler);
    } else if (typeof o.yaw === 'number') {
      R = topDownRotationMatrix(o.yaw);
    }
  }
  if (!R) {
    const yaw = typeof targetPose.yaw === 'number' && Number.isFinite(targetPose.yaw) ? targetPose.yaw : 0;
    R = topDownRotationMatrix(yaw);
  }
  return { ok: true, position: [pos[0], pos[1], pos[2]], rotationMatrix: R };
}

// ---------------------------------------------------------------------------
// Forward Kinematics
// ---------------------------------------------------------------------------

/**
 * Compute full Forward Kinematics for ATLAS-6R.
 * Returns TCP pose plus exact world positions and frames of every joint and link endpoint.
 *
 * @param {number[]} joints - 6 joint angles in radians
 */
export function computeFK(joints) {
  const [q1, q2, q3, q4, q5, q6] = joints;
  const { d1, L2, L3, dTool } = ROBOT_MODEL.dimensions;

  const pBase = [0, 0, 0];
  const pShoulder = [0, 0, d1]; // J1 & J2 center

  const R1 = rotZ(q1);
  const R2 = mat3Mul(R1, rotY(q2));
  // Upper arm extends along +Z in J2 frame
  const pElbow = vecAdd(pShoulder, mat3Vec(R2, [0, 0, L2]));

  const R3 = mat3Mul(R2, rotY(q3));
  // Forearm extends along +X in J3 frame to wrist center
  const pWrist = vecAdd(pElbow, mat3Vec(R3, [L3, 0, 0]));

  const R4 = mat3Mul(R3, rotX(q4));
  const R5 = mat3Mul(R4, rotY(q5));
  const R6 = mat3Mul(R5, rotX(q6));

  // Gripper base (flange) is partway from wrist center to TCP
  const pFlange = vecAdd(pWrist, mat3Vec(R6, [dTool * 0.45, 0, 0]));
  const pTcp = vecAdd(pWrist, mat3Vec(R6, [dTool, 0, 0]));
  const R_tcp = mat3Mul(R6, R_6_TCP);

  return {
    joints: [...joints],
    tcp: {
      position: pTcp,
      orientation: {
        rotationMatrix: R_tcp,
        quaternion: mat3ToQuaternion(R_tcp),
        euler: mat3ToEulerZYX(R_tcp),
      },
      approachVector: [R_tcp[0][2], R_tcp[1][2], R_tcp[2][2]],
    },
    frames: {
      base: { position: pBase, rotation: [[1, 0, 0], [0, 1, 0], [0, 0, 1]] },
      shoulder: { position: pShoulder, rotation: R1 },
      upperArm: { position: pShoulder, rotation: R2 },
      elbow: { position: pElbow, rotation: R3 },
      wrist: { position: pWrist, rotation: R5 },
      flange: { position: pFlange, rotation: R6 },
      tcp: { position: pTcp, rotation: R_tcp },
    },
    points: {
      base: pBase,
      shoulder: pShoulder,
      elbow: pElbow,
      wrist: pWrist,
      flange: pFlange,
      tcp: pTcp,
    },
  };
}

// ---------------------------------------------------------------------------
// Analytical 6-DOF Inverse Kinematics (Spherical Wrist)
// ---------------------------------------------------------------------------

/**
 * Weighted joint-space distance used to select the closest IK branch to a seed configuration.
 */
export function jointSpaceDistance(qA, qB, weights = [1.4, 1.2, 1.0, 0.7, 0.7, 0.5]) {
  let sum = 0;
  for (let i = 0; i < 6; i++) {
    const d = qA[i] - qB[i];
    sum += weights[i] * d * d;
  }
  return Math.sqrt(sum);
}

/**
 * Adjust angle near a seed angle using ±2π offsets while staying inside [min, max].
 */
function pickClosestValidAngle(angle, seed, min, max) {
  const base = wrapPi(angle);
  const candidates = [base, base + 2 * Math.PI, base - 2 * Math.PI];
  let best = null;
  let bestDist = Infinity;
  const eps = 1e-6;
  for (const c of candidates) {
    if (c >= min - eps && c <= max + eps) {
      const clamped = Math.max(min, Math.min(max, c));
      const d = Math.abs(clamped - seed);
      if (d < bestDist) {
        bestDist = d;
        best = clamped;
      }
    }
  }
  return best;
}

/**
 * Solve closed-form analytical 6-DOF Inverse Kinematics for ATLAS-6R.
 *
 * Returns all kinematically valid branches within joint limits, sorted by weighted
 * joint-space distance from `seedJoints` (defaults to HOME_JOINTS).
 *
 * @param {object} targetPose
 * @param {{ seedJoints?: number[], returnAll?: boolean }} [options]
 */
export function solveIK(targetPose, options = {}) {
  const parsed = normalizeTargetPose(targetPose);
  if (!parsed.ok) {
    return {
      ok: false,
      code: 'INVALID_INPUT',
      message: parsed.reason,
      solutions: [],
    };
  }

  const seed = Array.isArray(options.seedJoints) && options.seedJoints.length === 6
    ? options.seedJoints
    : ROBOT_MODEL.homeJoints;

  const { d1, L2, L3, dTool } = ROBOT_MODEL.dimensions;
  const pTcp = parsed.position;
  const R_tcp = parsed.rotationMatrix;
  const R_06 = mat3Mul(R_tcp, R_TCP_6);

  // Approach vector is column 0 of R_06 (= column 2 of R_tcp)
  const approach = [R_06[0][0], R_06[1][0], R_06[2][0]];
  // Wrist center
  const pWc = [
    pTcp[0] - dTool * approach[0],
    pTcp[1] - dTool * approach[1],
    pTcp[2] - dTool * approach[2],
  ];

  const wx = pWc[0];
  const wy = pWc[1];
  const wz = pWc[2];
  const zRel = wz - d1;
  const horiz = Math.hypot(wx, wy);
  const distSq = horiz * horiz + zRel * zRel;
  const dist = Math.sqrt(distSq);

  const maxReach = L2 + L3;
  const minReach = Math.abs(L2 - L3);
  if (dist > maxReach + 1e-6 || dist < minReach - 1e-6) {
    return {
      ok: false,
      code: 'UNREACHABLE_POSE',
      message: `Wrist center distance ${dist.toFixed(4)} m is outside kinematic reach [${minReach.toFixed(3)}, ${maxReach.toFixed(3)}] m.`,
      details: { wristCenter: pWc, distance: dist, minReach, maxReach },
      solutions: [],
    };
  }

  // J1 branches (shoulder front vs shoulder back)
  const q1Base = horiz < 1e-8 ? seed[0] : Math.atan2(wy, wx);
  const q1Branches = horiz < 1e-8 ? [q1Base] : [q1Base, wrapPi(q1Base + Math.PI)];

  const rawBranches = [];
  const limitRejections = [];

  for (let sIdx = 0; sIdx < q1Branches.length; sIdx++) {
    const q1Raw = q1Branches[sIdx];
    const r = wx * Math.cos(q1Raw) + wy * Math.sin(q1Raw);

    // r^2 + zRel^2 = L2^2 + L3^2 - 2*L2*L3*sin(q3)
    let sinQ3 = (L2 * L2 + L3 * L3 - (r * r + zRel * zRel)) / (2 * L2 * L3);
    if (Math.abs(sinQ3) > 1.0 + 1e-6) continue;
    sinQ3 = Math.max(-1, Math.min(1, sinQ3));

    const q3Primary = Math.asin(sinQ3);
    const q3Branches = [q3Primary, wrapPi(Math.PI - q3Primary)];

    for (let eIdx = 0; eIdx < q3Branches.length; eIdx++) {
      const q3Raw = q3Branches[eIdx];
      const A = L2 - L3 * Math.sin(q3Raw);
      const B = L3 * Math.cos(q3Raw);
      const q2Raw = Math.atan2(A * r - B * zRel, A * zRel + B * r);

      const R_03 = mat3Mul(rotZ(q1Raw), rotY(q2Raw + q3Raw));
      const R_36 = mat3Mul(mat3Transpose(R_03), R_06);

      // R_36 = RotX(q4) * RotY(q5) * RotX(q6)
      const c5 = Math.max(-1, Math.min(1, R_36[0][0]));
      const q5Pos = Math.acos(c5);
      const wristConfigs = [];

      if (Math.sin(q5Pos) > 1e-6) {
        // Non-singular: two wrist branches (q5 > 0 and q5 < 0)
        const q4a = Math.atan2(R_36[1][0], -R_36[2][0]);
        const q6a = Math.atan2(R_36[0][1], R_36[0][2]);
        wristConfigs.push([q4a, q5Pos, q6a]);

        const q4b = Math.atan2(-R_36[1][0], R_36[2][0]);
        const q6b = Math.atan2(-R_36[0][1], -R_36[0][2]);
        wristConfigs.push([q4b, -q5Pos, q6b]);
      } else {
        // Wrist singularity (q5 ≈ 0 or q5 ≈ ±pi)
        const q4Keep = Math.max(
          ROBOT_MODEL.joints[3].min,
          Math.min(ROBOT_MODEL.joints[3].max, seed[3])
        );
        if (c5 >= 0) {
          const sum = Math.atan2(R_36[2][1], R_36[1][1]);
          wristConfigs.push([q4Keep, 0, wrapPi(sum - q4Keep)]);
        } else {
          const diff = Math.atan2(R_36[2][1], R_36[1][1]);
          wristConfigs.push([q4Keep, Math.PI, wrapPi(q4Keep - diff)]);
        }
      }

      for (const [q4Raw, q5Raw, q6Raw] of wristConfigs) {
        const raw = [q1Raw, q2Raw, q3Raw, q4Raw, q5Raw, q6Raw];
        const fitted = [];
        let allValid = true;
        for (let j = 0; j < 6; j++) {
          const spec = ROBOT_MODEL.joints[j];
          const picked = pickClosestValidAngle(raw[j], seed[j], spec.min, spec.max);
          if (picked === null) {
            allValid = false;
            limitRejections.push({ joint: j, name: spec.name, value: wrapPi(raw[j]), min: spec.min, max: spec.max });
            break;
          }
          fitted.push(picked);
        }
        if (!allValid) continue;

        const check = validateJointLimits(fitted);
        if (!check.valid) continue;

        // Verify FK accuracy (guards against any numerical edge cases)
        const fk = computeFK(fitted);
        const posErr = vecDist(fk.tcp.position, pTcp);
        if (posErr > 1e-4) continue;

        rawBranches.push({
          joints: fitted,
          distanceFromSeed: jointSpaceDistance(fitted, seed),
          positionError: posErr,
          branch: {
            shoulder: sIdx === 0 ? 'front' : 'back',
            elbow: eIdx === 0 ? 'up' : 'down',
            wrist: fitted[4] >= 0 ? 'positive' : 'negative',
          },
        });
      }
    }
  }

  // Deduplicate near-identical solutions
  const unique = [];
  for (const sol of rawBranches) {
    const dup = unique.some((u) => {
      let maxDiff = 0;
      for (let i = 0; i < 6; i++) maxDiff = Math.max(maxDiff, Math.abs(u.joints[i] - sol.joints[i]));
      return maxDiff < 1e-4;
    });
    if (!dup) unique.push(sol);
  }

  unique.sort((a, b) => a.distanceFromSeed - b.distanceFromSeed);

  if (unique.length === 0) {
    return {
      ok: false,
      code: 'JOINT_LIMIT_VIOLATION',
      message: 'Target pose is within geometric reach, but all IK branches violate joint limits.',
      details: { wristCenter: pWc, sampleViolations: limitRejections.slice(0, 6) },
      solutions: [],
    };
  }

  return {
    ok: true,
    joints: unique[0].joints,
    branch: unique[0].branch,
    distanceFromSeed: unique[0].distanceFromSeed,
    positionError: unique[0].positionError,
    solutions: unique,
  };
}
