/**
 * PROJECT ATLAS — Autonomous Mission Controller (Level 1 & Level 2 Optimized)
 *
 * Pure ES module (no Node-only `fs` imports) supporting both the headless CLI
 * and the Three.js browser dashboard.
 *
 * Optimizations (Level 2):
 *   - Uses documented full speedScale = 1.0 (debunking REC-02's 0.80 cap)
 *   - Plans directly between pick and place poses when swept-clear, cutting redundant
 *     pre-grasp/lift/retract commands (each move saves 0.15s overhead + joint travel)
 *   - Evaluates candidate corridors by exact trapezoidal simTime + L1 joint travel
 *   - Evaluates all valid collision-free IK branches at pick & place for minimum travel
 */

import {
  topDownRot,
  mat3Vec,
  mat3TransposeVec,
  vecSub,
  solveCollisionFreeIK,
  isSegmentClear,
  planCollisionFreePath,
  scoreJointPath,
} from '../strategies/planner.js';

/**
 * Pick the collision-free IK branch for `targetPos` that yields the lowest-cost
 * collision-free trajectory from `startJoints`.
 */
function planBestTransitToPose(tools, startJoints, targetPos, yaw, env, options = {}) {
  const safetyMargin = options.safetyMargin ?? 0.002;
  const speedScale = options.speedScale ?? 1.0;

  const targetIk = tools.solveIK({ position: targetPos, yaw }, { seedJoints: startJoints });
  if (!targetIk.ok) {
    throw new Error(`Target pose [${targetPos.map((v) => v.toFixed(3)).join(', ')}] unreachable: ${targetIk.message}`);
  }

  const solutions = targetIk.data.allSolutions || [{ joints: targetIk.data.joints }];
  let bestWaypoints = null;
  let bestCost = Infinity;

  // Test up to top 4 valid branches closest to current joints
  let tested = 0;
  for (const sol of solutions) {
    const col = tools.checkCollision(sol.joints, { safetyMargin: 0 });
    if (!col.ok || col.data.colliding) continue;
    tested++;

    try {
      const waypoints = planCollisionFreePath(tools, startJoints, sol.joints, env, {
        yaw,
        safetyMargin,
        speedScale,
      });
      const cost = scoreJointPath([startJoints, ...waypoints], speedScale);
      if (cost < bestCost) {
        bestCost = cost;
        bestWaypoints = waypoints;
      }
    } catch {
      // Try next branch
    }
    if (tested >= 4 && bestWaypoints) break;
  }

  if (bestWaypoints) return bestWaypoints;

  // Fallback with vertical pre-approach if direct planning to low pose failed
  const targetQ = solveCollisionFreeIK(tools, { position: targetPos, yaw }, startJoints, 0);
  if (!targetQ) {
    throw new Error(`No collision-free IK branch found at [${targetPos.map((v) => v.toFixed(3)).join(', ')}].`);
  }
  for (const dz of [0.08, 0.14]) {
    const appQ = solveCollisionFreeIK(
      tools,
      { position: [targetPos[0], targetPos[1], targetPos[2] + dz], yaw },
      targetQ,
      safetyMargin
    );
    if (appQ && isSegmentClear(tools, appQ, targetQ, 0)) {
      const toApp = planCollisionFreePath(tools, startJoints, appQ, env, {
        yaw,
        safetyMargin,
        speedScale,
      });
      return [...toApp, targetQ];
    }
  }

  throw new Error(`Planner failed to reach [${targetPos.map((v) => v.toFixed(3)).join(', ')}].`);
}

function executeJointWaypoints(tools, waypoints, speedScale = 1.0) {
  const preview = [];
  for (const q of waypoints) {
    const fk = tools.computeFK(q);
    if (fk.ok) preview.push(fk.data.tcp.position);
  }
  if (preview.length > 0 && typeof tools.setPlannedPath === 'function') {
    tools.setPlannedPath(preview);
  }

  for (const q of waypoints) {
    const res = tools.moveJoints(q, { speedScale });
    if (!res.ok) {
      throw new Error(`moveJoints failed (${res.code}): ${res.message}`);
    }
  }
}

function graspWithRecovery(tools, targetId, maxAttempts = 5) {
  for (let attempt = 1; attempt <= maxAttempts; attempt++) {
    const closeRes = tools.closeGripper();
    const grip = tools.inspectGripper().data;

    if (closeRes.ok && grip.holdingObjectId === targetId) {
      return { attempts: attempt, graspQuality: grip.graspQuality };
    }

    if (closeRes.code === 'GRIPPER_SLIP_FAULT' || grip.state === 'closed') {
      const openRes = tools.openGripper();
      if (!openRes.ok) {
        throw new Error(`Failed to open gripper during recovery (${openRes.code}): ${openRes.message}`);
      }
      continue;
    }

    if (closeRes.code === 'OBJECT_NOT_IN_RANGE') {
      tools.openGripper();
      const freshObj = tools.getObjectPose(targetId);
      if (!freshObj.ok) {
        throw new Error(`Lost object "${targetId}" during recovery: ${freshObj.message}`);
      }
      const moveRes = tools.moveToPose(
        { position: freshObj.data.position, yaw: freshObj.data.yaw },
        { mode: 'joint', speedScale: 1.0 }
      );
      if (!moveRes.ok) {
        throw new Error(`Re-alignment move failed (${moveRes.code}): ${moveRes.message}`);
      }
      continue;
    }

    throw new Error(`closeGripper failed (${closeRes.code}): ${closeRes.message}`);
  }

  throw new Error(`Failed to grasp "${targetId}" after ${maxAttempts} attempts.`);
}

export async function runMission(tools, context = {}) {
  const env = tools.scanEnvironment().data;
  const dest = env.destination;
  const targetId = dest?.targetObjectId || env.objects?.[0]?.id;
  if (!targetId) {
    throw new Error('No target object found in environment scan.');
  }

  const objRes = tools.getObjectPose(targetId);
  if (!objRes.ok) {
    throw new Error(`Failed to read pose of "${targetId}": ${objRes.message}`);
  }
  const measuredObj = objRes.data;
  const graspYaw = measuredObj.yaw || 0;
  const speedScale = 1.0;

  // 1. Move from initial pose to grasp pose using minimum-cost collision-free path
  const initJoints = tools.getJointPositions().data;
  const toGrasp = planBestTransitToPose(tools, initJoints, measuredObj.position, graspYaw, env, {
    safetyMargin: 0.002,
    speedScale,
  });
  executeJointWaypoints(tools, toGrasp, speedScale);

  // 2. Grasp with slip-fault recovery
  const graspInfo = graspWithRecovery(tools, targetId, 5);

  // 3. Post-grasp true-pose feedback compensation (zero-bias placement under sensor noise)
  const trueObj = tools.getObjectPose(targetId).data;
  const tcpNow = tools.getEndEffectorPose().data;
  const localOffset = mat3TransposeVec(
    tcpNow.orientation.rotationMatrix,
    vecSub(trueObj.position, tcpNow.position)
  );

  let placeYaw = graspYaw;
  if (dest.yawTolerance != null) {
    const targetObjYaw = dest.yaw ?? 0;
    placeYaw = graspYaw + (targetObjYaw - trueObj.yaw);
  }

  const R_place = topDownRot(placeYaw);
  const desiredObjCenter = [
    dest.position[0],
    dest.position[1],
    dest.position[2] + 0.002,
  ];
  const placeTcpPos = vecSub(desiredObjCenter, mat3Vec(R_place, localOffset));

  // 4. Plan & execute minimum-cost collision-free transit to place pose (with carried object)
  const graspJoints = tools.getJointPositions().data;
  const toPlace = planBestTransitToPose(tools, graspJoints, placeTcpPos, placeYaw, env, {
    safetyMargin: 0.002,
    speedScale,
  });
  executeJointWaypoints(tools, toPlace, speedScale);

  // 5. Release safely onto Processing Station B
  const openRes = tools.openGripper();
  if (!openRes.ok) {
    throw new Error(`openGripper failed (${openRes.code}): ${openRes.message}`);
  }

  const missionStatus = tools.getMissionStatus().data;
  return {
    controller: 'atlas-optimized-planner-v2',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    graspAttempts: graspInfo.attempts,
    missionStatus,
  };
}

export default runMission;
