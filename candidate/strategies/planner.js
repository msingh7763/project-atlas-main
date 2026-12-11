/**
 * PROJECT ATLAS — Optimized Deterministic 3D Motion Planner (Level 2)
 *
 * Pure ES module (no Node-only `fs` imports) so it executes identically
 * in headless Node CLI, browser 3D dashboard, and canonical evaluation.
 */

const HOME_JOINTS = [0, 0, 0, 0, Math.PI / 2, 0];

const JOINT_SPECS = [
  { min: -2.9671, max: 2.9671, vMax: 2.2, aMax: 5.5 },
  { min: -1.7453, max: 2.0944, vMax: 2.0, aMax: 5.0 },
  { min: -2.2689, max: 2.0944, vMax: 2.4, aMax: 6.0 },
  { min: -3.1416, max: 3.1416, vMax: 3.2, aMax: 8.0 },
  { min: -2.0944, max: 2.0944, vMax: 3.2, aMax: 8.0 },
  { min: -3.1416, max: 3.1416, vMax: 4.0, aMax: 10.0 },
];

export function topDownRot(yaw = 0) {
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  return [
    [-c, -s, 0],
    [-s, c, 0],
    [0, 0, -1],
  ];
}

export function mat3Vec(M, v) {
  return [
    M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
    M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
    M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
  ];
}

export function mat3TransposeVec(M, v) {
  return [
    M[0][0] * v[0] + M[1][0] * v[1] + M[2][0] * v[2],
    M[0][1] * v[0] + M[1][1] * v[1] + M[2][1] * v[2],
    M[0][2] * v[0] + M[1][2] * v[1] + M[2][2] * v[2],
  ];
}

export function vecAdd(a, b) {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function vecSub(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function jointDist(qA, qB) {
  let s = 0;
  for (let i = 0; i < 6; i++) {
    const d = qA[i] - qB[i];
    s += d * d;
  }
  return Math.sqrt(s);
}

/**
 * Exact synchronized trapezoidal move time + 0.15s command overhead.
 */
export function estimateMoveDuration(qA, qB, speedScale = 1.0) {
  let maxT = 0;
  for (let i = 0; i < 6; i++) {
    const dq = Math.abs(qB[i] - qA[i]);
    if (dq < 1e-9) continue;
    const vMax = JOINT_SPECS[i].vMax * speedScale;
    const aMax = JOINT_SPECS[i].aMax * speedScale;
    const dAccel = (vMax * vMax) / aMax;
    const t = dq <= dAccel ? 2 * Math.sqrt(dq / aMax) : (dq - dAccel) / vMax + 2 * (vMax / aMax);
    if (t > maxT) maxT = t;
  }
  return maxT + 0.15;
}

/**
 * Exact trajectory cost combining simulated time and L1 joint travel.
 */
export function scoreJointPath(path, speedScale = 1.0) {
  let time = 0;
  let l1 = 0;
  for (let i = 1; i < path.length; i++) {
    time += estimateMoveDuration(path[i - 1], path[i], speedScale);
    for (let j = 0; j < 6; j++) {
      l1 += Math.abs(path[i][j] - path[i - 1][j]);
    }
  }
  // Primary: simTime, Secondary: totalJointMovement
  return time + 0.05 * l1;
}

function createPlannerRng(seed = 1337) {
  let a = (seed >>> 0) || 1;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Solve IK and pick the collision-free branch minimizing move cost from `seedJoints`.
 */
export function solveCollisionFreeIK(tools, pose, seedJoints, safetyMargin = 0.002) {
  const ik = tools.solveIK(pose, { seedJoints });
  if (!ik.ok) return null;

  const solutions = ik.data.allSolutions || [{ joints: ik.data.joints }];
  for (const sol of solutions) {
    const col = tools.checkCollision(sol.joints, { safetyMargin });
    if (col.ok && !col.data.colliding) {
      return sol.joints;
    }
  }
  if (safetyMargin > 0) {
    for (const sol of solutions) {
      const col = tools.checkCollision(sol.joints, { safetyMargin: 0 });
      if (col.ok && !col.data.colliding) {
        return sol.joints;
      }
    }
  }
  return null;
}

export function isSegmentClear(tools, fromJoints, toJoints, safetyMargin = 0) {
  const res = tools.checkCollision({ fromJoints, toJoints }, { safetyMargin });
  return Boolean(res.ok && !res.data.colliding);
}

export function shortcutJointPath(tools, path, safetyMargin = 0) {
  if (path.length <= 2) return path;
  const result = [path[0]];
  let i = 0;
  while (i < path.length - 1) {
    let nextIdx = i + 1;
    for (let j = path.length - 1; j > i + 1; j--) {
      if (isSegmentClear(tools, path[i], path[j], safetyMargin)) {
        nextIdx = j;
        break;
      }
    }
    result.push(path[nextIdx]);
    i = nextIdx;
  }
  return result;
}

function getObstacleTops(env) {
  return (env.obstacles || []).map((obs) =>
    obs.type === 'cylinder'
      ? obs.position[2] + obs.height * 0.5
      : obs.position[2] + obs.size[2] * 0.5
  );
}

/**
 * Build candidate intermediate TCP sequences including tight-clearance overhead arcs,
 * mid-height corridor waypoints, cylindrical sweeps, and lift-and-go sequences.
 */
function buildCandidateWaypointSequences(startTcp, goalTcp, env, yaw) {
  const obsTops = getObstacleTops(env);
  const maxObsZ = obsTops.length ? Math.max(...obsTops) : 0;
  const zMaxWs = env.workspace?.zMax ?? 1.15;

  const rStart = Math.hypot(startTcp[0], startTcp[1]);
  const rGoal = Math.hypot(goalTcp[0], goalTcp[1]);
  const thetaStart = Math.atan2(startTcp[1], startTcp[0]);
  const thetaGoal = Math.atan2(goalTcp[1], goalTcp[0]);

  let dTheta = thetaGoal - thetaStart;
  while (dTheta > Math.PI) dTheta -= 2 * Math.PI;
  while (dTheta < -Math.PI) dTheta += 2 * Math.PI;
  const thetaMidShort = thetaStart + dTheta * 0.5;
  const thetaMidLong = thetaStart + (dTheta >= 0 ? dTheta - 2 * Math.PI : dTheta + 2 * Math.PI) * 0.5;

  const midX = 0.5 * (startTcp[0] + goalTcp[0]);
  const midY = 0.5 * (startTcp[1] + goalTcp[1]);
  const candidates = [];

  // 1. Minimal-clearance 1-point & 2-point arcs over individual obstacles
  const zLevels = [];
  for (const top of [maxObsZ, ...obsTops]) {
    for (const clr of [0.06, 0.09, 0.14, 0.22]) {
      const z = top + clr;
      if (z >= 0.14 && z <= zMaxWs - 0.06 && z <= 0.96 && !zLevels.some((v) => Math.abs(v - z) < 0.03)) {
        zLevels.push(z);
      }
    }
  }
  for (const zStd of [0.20, 0.30, 0.38, 0.48, 0.56, 0.68]) {
    if (!zLevels.some((v) => Math.abs(v - zStd) < 0.03)) {
      zLevels.push(zStd);
    }
  }
  zLevels.sort((a, b) => a - b);

  for (const z of zLevels) {
    // Single central midpoint arc (minimum 2-move transfer!)
    candidates.push([{ position: [midX, midY, z], yaw }]);
    // Straight lift + translate + descend
    candidates.push([
      { position: [startTcp[0], startTcp[1], z], yaw },
      { position: [goalTcp[0], goalTcp[1], z], yaw },
    ]);
  }

  // 2. Cylindrical sweeps around tall/inner/outer obstacles
  const avgR = 0.5 * (rStart + rGoal);
  const radii = [0.24, 0.32, 0.40, 0.48, 0.56, 0.64, 0.72].sort(
    (a, b) => Math.abs(a - avgR) - Math.abs(b - avgR)
  );
  const sweepZs = [0.22, 0.34, 0.48, 0.60];

  for (const rMid of radii) {
    for (const zMid of sweepZs) {
      for (const th of [thetaMidShort, thetaMidLong]) {
        const mx = rMid * Math.cos(th);
        const my = rMid * Math.sin(th);
        candidates.push([{ position: [mx, my, zMid], yaw }]);
        candidates.push([
          { position: [rMid * Math.cos(thetaStart), rMid * Math.sin(thetaStart), zMid], yaw },
          { position: [mx, my, zMid], yaw },
          { position: [rMid * Math.cos(thetaGoal), rMid * Math.sin(thetaGoal), zMid], yaw },
        ]);
      }
    }
  }

  // 3. Lateral X detours
  for (const xDetour of [0.24, 0.34, 0.46, 0.60, 0.70]) {
    for (const zDetour of [0.22, 0.36, 0.52, 0.66]) {
      candidates.push([
        { position: [xDetour, startTcp[1], zDetour], yaw },
        { position: [xDetour, goalTcp[1], zDetour], yaw },
      ]);
    }
  }

  return candidates;
}

function planJointRRTConnect(tools, startJoints, goalJoints, spec, safetyMargin = 0.001) {
  const rng = createPlannerRng(4242);
  const limits = spec.joints;
  const maxIters = 400;
  const stepSize = 0.38;

  const treeA = [{ q: [...startJoints], parent: -1 }];
  const treeB = [{ q: [...goalJoints], parent: -1 }];

  const steer = (qFrom, qTo, maxStep) => {
    const d = jointDist(qFrom, qTo);
    if (d <= maxStep) return [...qTo];
    const ratio = maxStep / d;
    return qFrom.map((v, i) => v + (qTo[i] - v) * ratio);
  };

  const nearestIdx = (tree, qTarget) => {
    let bestI = 0;
    let bestD = Infinity;
    for (let i = 0; i < tree.length; i++) {
      const d = jointDist(tree[i].q, qTarget);
      if (d < bestD) {
        bestD = d;
        bestI = i;
      }
    }
    return bestI;
  };

  const tracePath = (tree, idx) => {
    const pts = [];
    let cur = idx;
    while (cur !== -1) {
      pts.push(tree[cur].q);
      cur = tree[cur].parent;
    }
    pts.reverse();
    return pts;
  };

  let swapped = false;
  for (let iter = 0; iter < maxIters; iter++) {
    const tA = swapped ? treeB : treeA;
    const tB = swapped ? treeA : treeB;

    const qRand =
      rng() < 0.25
        ? tB[Math.floor(rng() * tB.length)].q
        : limits.map((lim, idx) =>
            idx === 4 ? 0.2 + rng() * (lim.max - 0.3) : lim.min + rng() * (lim.max - lim.min)
          );

    const nearA = nearestIdx(tA, qRand);
    const qNewA = steer(tA[nearA].q, qRand, stepSize);
    if (!isSegmentClear(tools, tA[nearA].q, qNewA, safetyMargin)) {
      swapped = !swapped;
      continue;
    }
    const newAIdx = tA.length;
    tA.push({ q: qNewA, parent: nearA });

    let currentBIdx = nearestIdx(tB, qNewA);
    for (let extend = 0; extend < 8; extend++) {
      const qFrom = tB[currentBIdx].q;
      if (isSegmentClear(tools, qFrom, qNewA, safetyMargin)) {
        const pathA = tracePath(tA, newAIdx);
        const pathB = tracePath(tB, currentBIdx);
        pathB.reverse();
        const combined = swapped ? [...pathB, ...pathA] : [...pathA, ...pathB];
        return shortcutJointPath(tools, combined, safetyMargin);
      }
      const qStep = steer(qFrom, qNewA, stepSize);
      if (!isSegmentClear(tools, qFrom, qStep, safetyMargin)) break;
      const nextBIdx = tB.length;
      tB.push({ q: qStep, parent: currentBIdx });
      currentBIdx = nextBIdx;
    }

    swapped = !swapped;
  }

  return null;
}

/**
 * Plan the lowest-cost collision-free joint-space trajectory from `startJoints` to `goalJoints`.
 */
export function planCollisionFreePath(tools, startJoints, goalJoints, env, options = {}) {
  const safetyMargin = options.safetyMargin ?? 0.002;
  const yaw = options.yaw ?? 0;
  const speedScale = options.speedScale ?? 1.0;

  // 0. Direct segment check (single move command!)
  if (isSegmentClear(tools, startJoints, goalJoints, safetyMargin)) {
    return [goalJoints];
  }
  if (safetyMargin > 0 && isSegmentClear(tools, startJoints, goalJoints, 0)) {
    return [goalJoints];
  }

  const startTcp = tools.computeFK(startJoints).data.tcp.position;
  const goalTcp = tools.computeFK(goalJoints).data.tcp.position;

  // 1. Evaluate all deterministic candidate sequences and pick the true minimum-cost path
  const candidateSeqs = buildCandidateWaypointSequences(startTcp, goalTcp, env, yaw);
  let bestPath = null;
  let bestCost = Infinity;

  for (const seq of candidateSeqs) {
    const waypoints = [startJoints];
    let prevQ = startJoints;
    let valid = true;

    for (const wpPose of seq) {
      const q = solveCollisionFreeIK(tools, wpPose, prevQ, safetyMargin);
      if (!q || !isSegmentClear(tools, prevQ, q, safetyMargin)) {
        valid = false;
        break;
      }
      waypoints.push(q);
      prevQ = q;
    }

    if (!valid) continue;
    if (!isSegmentClear(tools, prevQ, goalJoints, safetyMargin)) continue;
    waypoints.push(goalJoints);

    const smoothed = shortcutJointPath(tools, waypoints, safetyMargin);
    const cost = scoreJointPath(smoothed, speedScale);
    if (cost < bestCost) {
      bestCost = cost;
      bestPath = smoothed;
    }
  }

  if (bestPath) {
    return bestPath.slice(1);
  }

  // 2. Try via HOME_JOINTS hub
  const homeCol = tools.checkCollision(HOME_JOINTS, { safetyMargin });
  if (
    homeCol.ok &&
    !homeCol.data.colliding &&
    isSegmentClear(tools, startJoints, HOME_JOINTS, safetyMargin) &&
    isSegmentClear(tools, HOME_JOINTS, goalJoints, safetyMargin)
  ) {
    return shortcutJointPath(tools, [startJoints, HOME_JOINTS, goalJoints], safetyMargin).slice(1);
  }

  // 3. Fallback: Deterministic Joint-Space RRT-Connect
  const spec = tools.getRobotSpec();
  const rrtPath = planJointRRTConnect(tools, startJoints, goalJoints, spec, 0.001);
  if (rrtPath) {
    return rrtPath.slice(1);
  }

  throw new Error('Planner could not find a collision-free path to target configuration.');
}
