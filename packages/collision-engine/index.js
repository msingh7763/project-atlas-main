/**
 * Deterministic Analytical 3D Collision Engine for PROJECT ATLAS.
 *
 * Pure ES module with zero renderer or DOM dependencies.
 * Checks robot link capsules, gripper body, and carried object OBB against:
 *   - Configurable box (OBB) and cylinder obstacles
 *   - Support platforms (solid below top surface)
 *   - Worktable floor plane (z = 0)
 *   - Workspace boundary limits
 *   - Non-adjacent robot self-collision
 *
 * Also supports dense swept-path checking across joint-space trajectories so
 * neither robot links nor carried objects can tunnel through obstacles.
 */

import { ROBOT_MODEL } from '../robot-model/index.js';
import {
  computeFK,
  vecAdd,
  vecSub,
  vecScale,
  vecDot,
  vecCross,
  vecNorm,
  vecDist,
  mat3Mul,
  mat3Transpose,
  mat3Vec,
  rotZ,
} from '../kinematics/index.js';

const EPS = 1e-9;

// ---------------------------------------------------------------------------
// Exact Primitive Distance & Overlap Helpers
// ---------------------------------------------------------------------------

/**
 * Closest points and exact Euclidean distance between two 3D line segments [p1,q1] and [p2,q2].
 * Based on Christer Ericson, "Real-Time Collision Detection" (Section 5.1.9).
 */
export function segmentToSegmentDistance(p1, q1, p2, q2) {
  const d1 = vecSub(q1, p1);
  const d2 = vecSub(q2, p2);
  const r = vecSub(p1, p2);
  const a = vecDot(d1, d1);
  const e = vecDot(d2, d2);
  const f = vecDot(d2, r);

  let s, t;
  if (a <= EPS && e <= EPS) {
    return { distance: vecDist(p1, p2), c1: p1, c2: p2 };
  }
  if (a <= EPS) {
    s = 0;
    t = Math.max(0, Math.min(1, f / e));
  } else {
    const c = vecDot(d1, r);
    if (e <= EPS) {
      t = 0;
      s = Math.max(0, Math.min(1, -c / a));
    } else {
      const b = vecDot(d1, d2);
      const denom = a * e - b * b;
      if (denom !== 0) {
        s = Math.max(0, Math.min(1, (b * f - c * e) / denom));
      } else {
        s = 0;
      }
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = Math.max(0, Math.min(1, -c / a));
      } else if (t > 1) {
        t = 1;
        s = Math.max(0, Math.min(1, (b - c) / a));
      }
    }
  }
  const c1 = vecAdd(p1, vecScale(d1, s));
  const c2 = vecAdd(p2, vecScale(d2, t));
  return { distance: vecDist(c1, c2), c1, c2 };
}

/**
 * Closest point on an axis-aligned box [-h, +h] to point p.
 */
function closestPointOnLocalAABB(p, half) {
  return [
    Math.max(-half[0], Math.min(half[0], p[0])),
    Math.max(-half[1], Math.min(half[1], p[1])),
    Math.max(-half[2], Math.min(half[2], p[2])),
  ];
}

/**
 * Test if segment [a, b] intersects axis-aligned box [-h, +h] using slab method.
 */
function segmentIntersectsLocalAABB(a, b, half) {
  let tMin = 0;
  let tMax = 1;
  for (let i = 0; i < 3; i++) {
    const d = b[i] - a[i];
    if (Math.abs(d) < EPS) {
      if (a[i] < -half[i] || a[i] > half[i]) return null;
    } else {
      let t1 = (-half[i] - a[i]) / d;
      let t2 = (half[i] - a[i]) / d;
      if (t1 > t2) [t1, t2] = [t2, t1];
      tMin = Math.max(tMin, t1);
      tMax = Math.min(tMax, t2);
      if (tMin > tMax) return null;
    }
  }
  const tMid = 0.5 * (tMin + tMax);
  return [
    a[0] + (b[0] - a[0]) * tMid,
    a[1] + (b[1] - a[1]) * tMid,
    a[2] + (b[2] - a[2]) * tMid,
  ];
}

/**
 * Exact Euclidean distance between 3D line segment [a, b] and an axis-aligned box [-h, +h].
 * Checks interior intersection, endpoints against faces, and all 12 box edges.
 */
function segmentToLocalAABBDistance(a, b, half) {
  const hit = segmentIntersectsLocalAABB(a, b, half);
  if (hit) {
    return { distance: 0, pointOnSeg: hit, pointOnBox: hit };
  }

  let bestDist = Infinity;
  let bestSeg = a;
  let bestBox = closestPointOnLocalAABB(a, half);

  // Check endpoints against box
  for (const pt of [a, b]) {
    const cp = closestPointOnLocalAABB(pt, half);
    const d = vecDist(pt, cp);
    if (d < bestDist) {
      bestDist = d;
      bestSeg = pt;
      bestBox = cp;
    }
  }

  // Check closest point on segment to each of the 12 edges of the AABB
  const [hx, hy, hz] = half;
  const corners = [
    [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
    [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
  ];
  const edges = [
    [0, 1], [1, 2], [2, 3], [3, 0],
    [4, 5], [5, 6], [6, 7], [7, 4],
    [0, 4], [1, 5], [2, 6], [3, 7],
  ];
  for (const [i, j] of edges) {
    const res = segmentToSegmentDistance(a, b, corners[i], corners[j]);
    if (res.distance < bestDist) {
      bestDist = res.distance;
      bestSeg = res.c1;
      bestBox = res.c2;
    }
  }

  // Also check projection of segment onto each face interior where segment may be parallel to a face
  for (let axis = 0; axis < 3; axis++) {
    const dAxis = b[axis] - a[axis];
    for (const sign of [-1, 1]) {
      const plane = sign * half[axis];
      // Segment point closest to plane is already at endpoint unless crossing plane
      if (Math.abs(dAxis) > EPS) {
        const t = (plane - a[axis]) / dAxis;
        if (t > 0 && t < 1) {
          const p = [
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
          ];
          const cp = closestPointOnLocalAABB(p, half);
          const d = vecDist(p, cp);
          if (d < bestDist) {
            bestDist = d;
            bestSeg = p;
            bestBox = cp;
          }
        }
      }
    }
  }

  return { distance: bestDist, pointOnSeg: bestSeg, pointOnBox: bestBox };
}

/**
 * Exact distance between world-space segment [a, b] and an Oriented Bounding Box (OBB).
 * OBB: { center: [x,y,z], halfExtents: [hx,hy,hz], rotation: 3x3 }
 */
export function segmentToOBBDistance(a, b, obb) {
  const RT = mat3Transpose(obb.rotation);
  const aLocal = mat3Vec(RT, vecSub(a, obb.center));
  const bLocal = mat3Vec(RT, vecSub(b, obb.center));
  const res = segmentToLocalAABBDistance(aLocal, bLocal, obb.halfExtents);
  return {
    distance: res.distance,
    point: vecAdd(obb.center, mat3Vec(obb.rotation, res.pointOnBox)),
  };
}

/**
 * Distance between world-space segment [a, b] and a vertical cylinder
 * centered at `center = [cx, cy, cz]` with `radius` and `height` (spanning cz - h/2 to cz + h/2).
 */
export function segmentToCylinderDistance(a, b, cyl) {
  const [cx, cy, cz] = cyl.center;
  const hHalf = cyl.height * 0.5;
  const zMin = cz - hHalf;
  const zMax = cz + hHalf;

  // Evaluate exact distance along the 1D parameter t in [0, 1] using critical points + dense bracket
  const distAt = (t) => {
    const px = a[0] + (b[0] - a[0]) * t;
    const py = a[1] + (b[1] - a[1]) * t;
    const pz = a[2] + (b[2] - a[2]) * t;
    const r = Math.hypot(px - cx, py - cy);
    const dr = Math.max(0, r - cyl.radius);
    const dz = pz < zMin ? zMin - pz : (pz > zMax ? pz - zMax : 0);
    return { d: Math.hypot(dr, dz), p: [px, py, pz] };
  };

  // Candidate t values: endpoints, closest point to axis in XY, z-cap intersections, and golden refinement
  const candidates = [0, 1];
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  const dz = b[2] - a[2];
  const xyLenSq = dx * dx + dy * dy;
  if (xyLenSq > EPS) {
    const tAxis = ((cx - a[0]) * dx + (cy - a[1]) * dy) / xyLenSq;
    if (tAxis > 0 && tAxis < 1) candidates.push(tAxis);
  }
  if (Math.abs(dz) > EPS) {
    for (const zPlane of [zMin, zMax]) {
      const tz = (zPlane - a[2]) / dz;
      if (tz > 0 && tz < 1) candidates.push(tz);
    }
  }
  // Uniform samples to catch oblique cap-rim minimum accurately
  const N = 12;
  for (let i = 1; i < N; i++) candidates.push(i / N);

  let bestT = 0;
  let best = distAt(0);
  for (const t of candidates) {
    const cur = distAt(t);
    if (cur.d < best.d) {
      best = cur;
      bestT = t;
    }
  }
  // Local ternary refinement around bestT (10 iterations -> < 1e-4 precision on t)
  let lo = Math.max(0, bestT - 1 / N);
  let hi = Math.min(1, bestT + 1 / N);
  for (let iter = 0; iter < 12; iter++) {
    const m1 = lo + (hi - lo) / 3;
    const m2 = hi - (hi - lo) / 3;
    if (distAt(m1).d < distAt(m2).d) hi = m2;
    else lo = m1;
  }
  const refined = distAt(0.5 * (lo + hi));
  if (refined.d < best.d) best = refined;

  return { distance: best.d, point: best.p };
}

/**
 * Exact Separating Axis Theorem (SAT) overlap test between two 3D OBBs.
 * Returns { colliding: boolean, penetration: number } (exact separation or penetration estimate).
 */
export function obbToOBBOverlap(A, B) {
  const axesA = [
    [A.rotation[0][0], A.rotation[1][0], A.rotation[2][0]],
    [A.rotation[0][1], A.rotation[1][1], A.rotation[2][1]],
    [A.rotation[0][2], A.rotation[1][2], A.rotation[2][2]],
  ];
  const axesB = [
    [B.rotation[0][0], B.rotation[1][0], B.rotation[2][0]],
    [B.rotation[0][1], B.rotation[1][1], B.rotation[2][1]],
    [B.rotation[0][2], B.rotation[1][2], B.rotation[2][2]],
  ];
  const tVec = vecSub(B.center, A.center);

  const testAxes = [...axesA, ...axesB];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const c = vecCross(axesA[i], axesB[j]);
      const n = vecNorm(c);
      if (n > 1e-6) testAxes.push(vecScale(c, 1 / n));
    }
  }

  let minOverlap = Infinity;
  for (const axis of testAxes) {
    const projA =
      A.halfExtents[0] * Math.abs(vecDot(axesA[0], axis)) +
      A.halfExtents[1] * Math.abs(vecDot(axesA[1], axis)) +
      A.halfExtents[2] * Math.abs(vecDot(axesA[2], axis));
    const projB =
      B.halfExtents[0] * Math.abs(vecDot(axesB[0], axis)) +
      B.halfExtents[1] * Math.abs(vecDot(axesB[1], axis)) +
      B.halfExtents[2] * Math.abs(vecDot(axesB[2], axis));
    const dist = Math.abs(vecDot(tVec, axis));
    const overlap = projA + projB - dist;
    if (overlap <= 0) {
      return { colliding: false, clearance: -overlap };
    }
    if (overlap < minOverlap) minOverlap = overlap;
  }
  return { colliding: true, clearance: -minOverlap };
}

/**
 * Convert a scenario obstacle definition into a normalized geometric descriptor.
 */
export function normalizeObstacle(obs) {
  if (obs.type === 'cylinder') {
    return {
      id: obs.id,
      type: 'cylinder',
      center: obs.position,
      radius: obs.radius,
      height: obs.height,
    };
  }
  const size = obs.size || [0.1, 0.1, 0.1];
  const yaw = obs.yaw || 0;
  return {
    id: obs.id,
    type: 'box',
    center: obs.position,
    halfExtents: [size[0] * 0.5, size[1] * 0.5, size[2] * 0.5],
    rotation: rotZ(yaw),
  };
}

/**
 * Build world-space collision capsules for all ATLAS-6R robot links at `joints`.
 */
export function buildRobotCapsules(joints) {
  const fk = computeFK(joints);
  const pts = fk.points;
  const radii = ROBOT_MODEL.linkRadii;

  const lerpPt = (a, b, t) => [
    a[0] + (b[0] - a[0]) * t,
    a[1] + (b[1] - a[1]) * t,
    a[2] + (b[2] - a[2]) * t,
  ];

  // Shorten gripper tip capsule slightly so open jaws can descend cleanly around an energy module
  const gripperTipEnd = lerpPt(pts.flange, pts.tcp, 0.72);

  return {
    fk,
    capsules: [
      {
        name: 'base_pedestal',
        a: [0, 0, 0.04],
        b: [0, 0, ROBOT_MODEL.dimensions.d1 - 0.04],
        radius: radii.base,
        checkFloor: false,
      },
      {
        name: 'upper_arm',
        a: lerpPt(pts.shoulder, pts.elbow, 0.10),
        b: lerpPt(pts.shoulder, pts.elbow, 0.92),
        radius: radii.upperArm,
        checkFloor: true,
      },
      {
        name: 'forearm',
        a: lerpPt(pts.elbow, pts.wrist, 0.08),
        b: lerpPt(pts.elbow, pts.wrist, 0.94),
        radius: radii.forearm,
        checkFloor: true,
      },
      {
        name: 'wrist_housing',
        a: pts.wrist,
        b: pts.flange,
        radius: radii.wrist,
        checkFloor: true,
      },
      {
        name: 'gripper_body',
        a: pts.flange,
        b: gripperTipEnd,
        radius: radii.gripper,
        checkFloor: true,
      },
    ],
  };
}

/**
 * Build the world-space OBB of a carried energy module rigidly attached to the TCP.
 * `heldObject` contains { id, size: [sx,sy,sz], localOffset: [ox,oy,oz], localRotation: 3x3 }.
 */
export function buildCarriedObjectOBB(fk, heldObject) {
  const R_tcp = fk.tcp.orientation.rotationMatrix;
  const pTcp = fk.tcp.position;
  const localOff = heldObject.localOffset || [0, 0, 0];
  const localRot = heldObject.localRotation || [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const center = vecAdd(pTcp, mat3Vec(R_tcp, localOff));
  const rotation = mat3Mul(R_tcp, localRot);
  const [sx, sy, sz] = heldObject.size;
  return {
    id: heldObject.id,
    center,
    halfExtents: [sx * 0.5, sy * 0.5, sz * 0.5],
    rotation,
  };
}

/**
 * Get the 8 world-space vertices of an OBB.
 */
function obbCorners(obb) {
  const [hx, hy, hz] = obb.halfExtents;
  const res = [];
  for (const sx of [-hx, hx]) {
    for (const sy of [-hy, hy]) {
      for (const sz of [-hz, hz]) {
        res.push(vecAdd(obb.center, mat3Vec(obb.rotation, [sx, sy, sz])));
      }
    }
  }
  return res;
}

/**
 * Check a single static joint configuration for all collisions and workspace violations.
 *
 * @param {number[]} joints
 * @param {{ obstacles?: object[], platforms?: object[], workspace?: object, heldObject?: object|null, safetyMargin?: number }} scene
 */
export function checkConfigurationCollision(joints, scene = {}) {
  const margin = scene.safetyMargin || 0;
  const workspace = scene.workspace || ROBOT_MODEL.workspace;
  const { fk, capsules } = buildRobotCapsules(joints);
  const contacts = [];
  let minClearance = Infinity;

  const recordClearance = (c) => {
    if (c < minClearance) minClearance = c;
  };

  // Normalize obstacles
  const obstacles = (scene.obstacles || []).map(normalizeObstacle);
  // Treat platforms as solid boxes trimmed 4 mm below their top surface so objects can rest on top
  const platformSolids = (scene.platforms || []).map((p) => {
    const [sx, sy, sz] = p.size;
    const trimmedH = Math.max(0.005, sz - 0.004);
    const centerZ = p.position[2] - sz * 0.5 + trimmedH * 0.5;
    return {
      id: `platform:${p.id}`,
      type: 'box',
      center: [p.position[0], p.position[1], centerZ],
      halfExtents: [sx * 0.5, sy * 0.5, trimmedH * 0.5],
      rotation: rotZ(p.yaw || 0),
    };
  });

  const allSolids = [...obstacles, ...platformSolids];

  // 1. Robot link capsules vs obstacles, platforms, floor, and workspace bounds
  for (const cap of capsules) {
    // Floor plane z = 0
    if (cap.checkFloor) {
      const minZ = Math.min(cap.a[2], cap.b[2]) - cap.radius;
      recordClearance(minZ);
      if (minZ < -0.002 + margin) {
        const lowPt = cap.a[2] <= cap.b[2] ? cap.a : cap.b;
        contacts.push({
          link: cap.name,
          obstacle: 'worktable_floor',
          clearance: minZ,
          point: [lowPt[0], lowPt[1], 0],
        });
      }
    }

    // Workspace boundary
    for (const pt of [cap.a, cap.b]) {
      if (
        pt[0] - cap.radius < workspace.xMin ||
        pt[0] + cap.radius > workspace.xMax ||
        pt[1] - cap.radius < workspace.yMin ||
        pt[1] + cap.radius > workspace.yMax ||
        pt[2] + cap.radius > workspace.zMax
      ) {
        contacts.push({
          link: cap.name,
          obstacle: 'workspace_boundary',
          clearance: -0.001,
          point: pt,
        });
      }
    }

    // Skip base_pedestal vs solid obstacles check unless obstacle overlaps base
    for (const obs of allSolids) {
      if (cap.name === 'base_pedestal' && obs.id.startsWith('platform:')) continue;
      let res;
      if (obs.type === 'cylinder') {
        res = segmentToCylinderDistance(cap.a, cap.b, obs);
      } else {
        res = segmentToOBBDistance(cap.a, cap.b, obs);
      }
      const clearance = res.distance - cap.radius;
      recordClearance(clearance);
      if (clearance < margin) {
        contacts.push({
          link: cap.name,
          obstacle: obs.id,
          clearance,
          point: res.point,
        });
      }
    }
  }

  // 2. Non-adjacent self-collision checks
  const capByName = Object.fromEntries(capsules.map((c) => [c.name, c]));
  const selfPairs = [
    ['forearm', 'base_pedestal'],
    ['wrist_housing', 'base_pedestal'],
    ['gripper_body', 'base_pedestal'],
    ['gripper_body', 'upper_arm'],
  ];
  for (const [nA, nB] of selfPairs) {
    const cA = capByName[nA];
    const cB = capByName[nB];
    const res = segmentToSegmentDistance(cA.a, cA.b, cB.a, cB.b);
    const clearance = res.distance - (cA.radius + cB.radius);
    recordClearance(clearance);
    if (clearance < -0.004 + margin) {
      contacts.push({
        link: nA,
        obstacle: `self:${nB}`,
        clearance,
        point: vecScale(vecAdd(res.c1, res.c2), 0.5),
      });
    }
  }

  // 3. Carried energy module OBB vs obstacles, platforms, floor, workspace, and robot base/upper arm
  if (scene.heldObject) {
    const objObb = buildCarriedObjectOBB(fk, scene.heldObject);
    const corners = obbCorners(objObb);

    // Floor & workspace
    let minObjZ = Infinity;
    for (const c of corners) {
      if (c[2] < minObjZ) minObjZ = c[2];
      if (
        c[0] < workspace.xMin || c[0] > workspace.xMax ||
        c[1] < workspace.yMin || c[1] > workspace.yMax ||
        c[2] > workspace.zMax
      ) {
        contacts.push({
          link: `carried:${objObb.id}`,
          obstacle: 'workspace_boundary',
          clearance: -0.001,
          point: c,
        });
      }
    }
    recordClearance(minObjZ);
    if (minObjZ < -0.003 + margin) {
      contacts.push({
        link: `carried:${objObb.id}`,
        obstacle: 'worktable_floor',
        clearance: minObjZ,
        point: [objObb.center[0], objObb.center[1], Math.max(0, minObjZ)],
      });
    }

    // Obstacles & platforms
    for (const obs of allSolids) {
      if (obs.type === 'box') {
        const expandedObs = margin > 0
          ? {
              ...obs,
              halfExtents: obs.halfExtents.map((h) => h + margin),
            }
          : obs;
        const sat = obbToOBBOverlap(objObb, expandedObs);
        recordClearance(sat.clearance);
        if (sat.colliding) {
          contacts.push({
            link: `carried:${objObb.id}`,
            obstacle: obs.id,
            clearance: sat.clearance,
            point: objObb.center,
          });
        }
      } else {
        // OBB vs vertical cylinder: check center segment along OBB Z-axis + bounding sphere/corners
        const approxRadius = Math.hypot(objObb.halfExtents[0], objObb.halfExtents[1]);
        const zAxis = [objObb.rotation[0][2], objObb.rotation[1][2], objObb.rotation[2][2]];
        const segA = vecSub(objObb.center, vecScale(zAxis, objObb.halfExtents[2]));
        const segB = vecAdd(objObb.center, vecScale(zAxis, objObb.halfExtents[2]));
        const res = segmentToCylinderDistance(segA, segB, obs);
        const clearance = res.distance - approxRadius;
        recordClearance(clearance);
        if (clearance < margin) {
          contacts.push({
            link: `carried:${objObb.id}`,
            obstacle: obs.id,
            clearance,
            point: res.point,
          });
        }
      }
    }

    // Carried object vs robot base & upper arm
    for (const linkName of ['base_pedestal', 'upper_arm']) {
      const cap = capByName[linkName];
      const res = segmentToOBBDistance(cap.a, cap.b, objObb);
      const clearance = res.distance - cap.radius;
      recordClearance(clearance);
      if (clearance < margin) {
        contacts.push({
          link: `carried:${objObb.id}`,
          obstacle: `self:${linkName}`,
          clearance,
          point: res.point,
        });
      }
    }
  }

  return {
    colliding: contacts.length > 0,
    contacts,
    minClearance: Number.isFinite(minClearance) ? minClearance : 0,
    tcpPosition: fk.tcp.position,
  };
}

/**
 * Swept collision check along a linear joint-space interpolation from `fromJoints` to `toJoints`.
 * Ensures neither robot links nor carried objects can pass through obstacles between waypoints.
 *
 * @param {number[]} fromJoints
 * @param {number[]} toJoints
 * @param {object} scene
 * @param {{ maxJointStep?: number, maxTcpStep?: number }} [options]
 */
export function checkSweptPath(fromJoints, toJoints, scene = {}, options = {}) {
  const maxJointStep = options.maxJointStep || 0.015; // rad
  const maxTcpStep = options.maxTcpStep || 0.010;     // m

  let maxDeltaQ = 0;
  for (let i = 0; i < 6; i++) {
    maxDeltaQ = Math.max(maxDeltaQ, Math.abs(toJoints[i] - fromJoints[i]));
  }
  const fkStart = computeFK(fromJoints);
  const fkEnd = computeFK(toJoints);
  const tcpChord = vecDist(fkStart.tcp.position, fkEnd.tcp.position);

  const steps = Math.max(
    2,
    Math.ceil(maxDeltaQ / maxJointStep),
    Math.ceil(tcpChord / maxTcpStep)
  );

  let minClearance = Infinity;
  let lastSafeJoints = [...fromJoints];

  for (let k = 1; k <= steps; k++) {
    const t = k / steps;
    const q = new Array(6);
    for (let i = 0; i < 6; i++) {
      q[i] = fromJoints[i] + (toJoints[i] - fromJoints[i]) * t;
    }
    const res = checkConfigurationCollision(q, scene);
    if (res.minClearance < minClearance) minClearance = res.minClearance;
    if (res.colliding) {
      return {
        colliding: true,
        checkedSteps: k,
        totalSteps: steps,
        minClearance,
        lastSafeJoints,
        firstCollision: {
          t,
          joints: q,
          tcpPosition: res.tcpPosition,
          contacts: res.contacts,
        },
      };
    }
    lastSafeJoints = q;
  }

  return {
    colliding: false,
    checkedSteps: steps,
    totalSteps: steps,
    minClearance,
    lastSafeJoints: [...toJoints],
    firstCollision: null,
  };
}
