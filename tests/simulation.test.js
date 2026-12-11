import test from 'node:test';
import assert from 'node:assert/strict';
import { SimulationEngine, DEFAULT_BASELINE_SCENARIO } from '../packages/simulation-engine/index.js';
import { createRobotTools } from '../packages/robot-tools/index.js';
import { checkConfigurationCollision, checkSweptPath } from '../packages/collision-engine/index.js';
import { solveIK, createTopDownPose } from '../packages/kinematics/index.js';

test('Collision engine blocks swept tunneling through thin central barrier', () => {
  const obs = [
    {
      id: 'thin_wall',
      type: 'box',
      position: [0.46, 0.0, 0.25],
      size: [0.06, 0.04, 0.50],
      yaw: 0,
    },
  ];
  const ikA = solveIK(createTopDownPose([0.46, -0.30, 0.20]));
  const ikB = solveIK(createTopDownPose([0.46, 0.30, 0.20]));
  assert.equal(ikA.ok, true);
  assert.equal(ikB.ok, true);

  // Both endpoints are collision-free
  assert.equal(checkConfigurationCollision(ikA.joints, { obstacles: obs }).colliding, false);
  assert.equal(checkConfigurationCollision(ikB.joints, { obstacles: obs }).colliding, false);

  // Swept trajectory between them MUST detect collision
  const swept = checkSweptPath(ikA.joints, ikB.joints, { obstacles: obs });
  assert.equal(swept.colliding, true);
  assert.ok(swept.firstCollision.contacts.some((c) => c.obstacle === 'thin_wall'));
});

test('Collision engine accounts for carried energy module (not only TCP)', () => {
  // Obstacle top is at z = 0.22; TCP at z = 0.255 clears obstacle with gripper,
  // but carried 0.08m tall module centered at TCP extends down to z = 0.215 -> collision!
  const obs = [
    {
      id: 'low_block',
      type: 'box',
      position: [0.46, 0.0, 0.11],
      size: [0.20, 0.16, 0.22],
      yaw: 0,
    },
  ];
  const ik = solveIK(createTopDownPose([0.46, 0.0, 0.255]));
  assert.equal(ik.ok, true);

  const withoutObj = checkConfigurationCollision(ik.joints, { obstacles: obs, heldObject: null });
  assert.equal(withoutObj.colliding, false);

  const withObj = checkConfigurationCollision(ik.joints, {
    obstacles: obs,
    heldObject: {
      id: 'EM-01',
      size: [0.07, 0.07, 0.08],
      localOffset: [0, 0, 0],
      localRotation: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    },
  });
  assert.equal(withObj.colliding, true);
  assert.ok(withObj.contacts.some((c) => c.link === 'carried:EM-01' && c.obstacle === 'low_block'));
});

test('Cylinder obstacle collision detection works accurately', () => {
  const obs = [
    {
      id: 'pillar_1',
      type: 'cylinder',
      position: [0.46, 0.0, 0.25],
      radius: 0.08,
      height: 0.50,
    },
  ];
  const ikHit = solveIK(createTopDownPose([0.46, 0.02, 0.20]));
  const ikSafe = solveIK(createTopDownPose([0.46, 0.28, 0.20]));
  assert.equal(checkConfigurationCollision(ikHit.joints, { obstacles: obs }).colliding, true);
  assert.equal(checkConfigurationCollision(ikSafe.joints, { obstacles: obs }).colliding, false);
});

test('End-to-end pick-and-place mission is deterministic and passes all criteria on baseline', () => {
  const runOnce = () => {
    const engine = new SimulationEngine(DEFAULT_BASELINE_SCENARIO, { seed: 42 });
    const tools = createRobotTools(engine);
    const env = tools.scanEnvironment().data;
    const obj = env.objects[0];
    const dest = env.destination;

    assert.equal(tools.moveToPose({ position: [obj.position[0], obj.position[1], 0.24], yaw: obj.yaw }).ok, true);
    assert.equal(tools.moveToPose({ position: obj.position, yaw: obj.yaw }, { mode: 'linear' }).ok, true);
    assert.equal(tools.closeGripper().ok, true);
    assert.equal(tools.inspectGripper().data.holdingObjectId, 'EM-01');
    assert.equal(tools.moveToPose({ position: [obj.position[0], obj.position[1], 0.24], yaw: obj.yaw }, { mode: 'linear' }).ok, true);
    assert.equal(tools.moveToPose({ position: [dest.position[0], dest.position[1], 0.24], yaw: 0 }).ok, true);
    assert.equal(tools.moveToPose({ position: dest.position, yaw: 0 }, { mode: 'linear' }).ok, true);
    assert.equal(tools.openGripper().ok, true);
    assert.equal(tools.moveToPose({ position: [dest.position[0], dest.position[1], 0.24], yaw: 0 }, { mode: 'linear' }).ok, true);

    return tools.getMissionStatus().data;
  };

  const r1 = runOnce();
  const r2 = runOnce();
  assert.equal(r1.success, true);
  assert.equal(r1.criteria.noCollisions, true);
  assert.equal(r1.criteria.withinXYTolerance, true);
  assert.deepEqual(r1, r2);
});

test('Engine rejects speedScale > 1.0 and unsafe drop heights', () => {
  const engine = new SimulationEngine(DEFAULT_BASELINE_SCENARIO, { seed: 42 });
  const tools = createRobotTools(engine);
  const badSpeed = tools.moveToPose({ position: [0.46, -0.34, 0.25] }, { speedScale: 1.5 });
  assert.equal(badSpeed.ok, false);
  assert.equal(badSpeed.code, 'SPEED_LIMIT_EXCEEDED');

  // Reset and test unsafe drop
  tools.resetSimulation({ seed: 42 });
  tools.moveToPose({ position: [0.46, -0.34, 0.22] });
  tools.moveToPose({ position: [0.46, -0.34, 0.08] });
  assert.equal(tools.closeGripper().ok, true);
  tools.moveToPose({ position: [0.46, 0.34, 0.30] });
  const drop = tools.openGripper();
  assert.equal(drop.ok, false);
  assert.equal(drop.code, 'UNSAFE_DROP_HEIGHT');
  assert.equal(tools.getMissionStatus().data.success, false);
});

test('Bounded sensor noise and gripper slip fault injection behave deterministically', () => {
  const noisyScenario = {
    ...DEFAULT_BASELINE_SCENARIO,
    id: 'noisy_fault_test',
    sensorNoise: { enabled: true, maxPositionError: 0.015, maxYawError: 0.1 },
    faultInjection: { enabled: true, gripperSlipAttempts: 1 },
  };
  const e1 = new SimulationEngine(noisyScenario, { seed: 99 });
  const e2 = new SimulationEngine(noisyScenario, { seed: 99 });
  const p1 = e1.getObjectPose('EM-01').data;
  const p2 = e2.getObjectPose('EM-01').data;
  assert.deepEqual(p1.position, p2.position);

  const errXY = Math.hypot(p1.position[0] - 0.46, p1.position[1] - (-0.34));
  assert.ok(errXY <= 0.015 + 1e-9);

  // Move to true pose and trigger 1 slip fault then succeed on retry
  e1.moveToPose({ position: [0.46, -0.34, 0.08] });
  const firstGrasp = e1.closeGripper();
  assert.equal(firstGrasp.ok, false);
  assert.equal(firstGrasp.code, 'GRIPPER_SLIP_FAULT');
  assert.equal(e1.inspectGripper().holdingObjectId, null);

  e1.openGripper();
  const secondGrasp = e1.closeGripper();
  assert.equal(secondGrasp.ok, true);
  assert.equal(e1.inspectGripper().holdingObjectId, 'EM-01');
});
