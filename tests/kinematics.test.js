import test from 'node:test';
import assert from 'node:assert/strict';
import { ROBOT_MODEL, validateJointLimits, computeJointMoveDuration } from '../packages/robot-model/index.js';
import {
  computeFK,
  solveIK,
  createTopDownPose,
  vecDist,
  mat3Transpose,
  mat3Mul,
} from '../packages/kinematics/index.js';

function rotationError(R1, R2) {
  const diff = mat3Mul(mat3Transpose(R1), R2);
  const tr = diff[0][0] + diff[1][1] + diff[2][2];
  const cosTheta = Math.max(-1, Math.min(1, (tr - 1) / 2));
  return Math.acos(cosTheta);
}

test('HOME_JOINTS FK places TCP straight down at (0.38, 0, 0.60)', () => {
  const fk = computeFK(ROBOT_MODEL.homeJoints);
  assert.ok(vecDist(fk.tcp.position, [0.38, 0, 0.60]) < 1e-9);
  assert.ok(vecDist(fk.tcp.approachVector, [0, 0, -1]) < 1e-9);
  assert.ok(vecDist(fk.points.shoulder, [0, 0, 0.32]) < 1e-9);
  assert.ok(vecDist(fk.points.elbow, [0, 0, 0.74]) < 1e-9);
  assert.ok(vecDist(fk.points.wrist, [0.38, 0, 0.74]) < 1e-9);
});

test('IK recovers exact TCP pose across 500 deterministic random valid configurations', () => {
  let state = 123456789;
  const rand = () => {
    state = (1664525 * state + 1013904223) >>> 0;
    return state / 0xffffffff;
  };

  let tested = 0;
  for (let k = 0; k < 500; k++) {
    const q = ROBOT_MODEL.joints.map((j) => j.min * 0.85 + rand() * (j.max - j.min) * 0.85);
    const fk = computeFK(q);
    const ik = solveIK(
      {
        position: fk.tcp.position,
        orientation: { rotationMatrix: fk.tcp.orientation.rotationMatrix },
      },
      { seedJoints: q }
    );
    assert.equal(ik.ok, true, `IK failed for valid config #${k}: ${ik.message}`);
    assert.ok(ik.solutions.length >= 1);
    for (const sol of ik.solutions) {
      const check = validateJointLimits(sol.joints);
      assert.equal(check.valid, true);
      const fkSol = computeFK(sol.joints);
      assert.ok(vecDist(fkSol.tcp.position, fk.tcp.position) < 1e-6);
      assert.ok(rotationError(fkSol.tcp.orientation.rotationMatrix, fk.tcp.orientation.rotationMatrix) < 1e-5);
    }
    tested++;
  }
  assert.equal(tested, 500);
});

test('IK solves top-down pick and place poses across workspace with yaw alignment', () => {
  const targets = [
    { pos: [0.46, -0.34, 0.08], yaw: 0 },
    { pos: [0.46, 0.34, 0.08], yaw: Math.PI / 4 },
    { pos: [0.32, 0.0, 0.45], yaw: -Math.PI / 2 },
    { pos: [0.58, -0.20, 0.12], yaw: Math.PI },
    { pos: [0.28, 0.45, 0.25], yaw: 0.7 },
  ];
  for (const t of targets) {
    const pose = createTopDownPose(t.pos, t.yaw);
    const ik = solveIK(pose);
    assert.equal(ik.ok, true, `Failed at ${JSON.stringify(t)}: ${ik.message}`);
    const fk = computeFK(ik.joints);
    assert.ok(vecDist(fk.tcp.position, t.pos) < 1e-6);
    assert.ok(vecDist(fk.tcp.approachVector, [0, 0, -1]) < 1e-6);
    assert.ok(rotationError(fk.tcp.orientation.rotationMatrix, pose.orientation.rotationMatrix) < 1e-5);
  }
});

test('IK reports UNREACHABLE_POSE outside kinematic envelope', () => {
  const ik = solveIK(createTopDownPose([1.5, 0.0, 0.4]));
  assert.equal(ik.ok, false);
  assert.equal(ik.code, 'UNREACHABLE_POSE');
});

test('Move duration is deterministic and strictly monotonic with speedScale', () => {
  const qA = ROBOT_MODEL.homeJoints;
  const qB = [0.6, 0.4, -0.3, 0.1, 1.2, -0.4];
  const tSlow = computeJointMoveDuration(qA, qB, 0.5);
  const tFast = computeJointMoveDuration(qA, qB, 1.0);
  assert.ok(tSlow > tFast && tFast > 0);
  assert.equal(computeJointMoveDuration(qA, qA, 1.0), 0);
});
