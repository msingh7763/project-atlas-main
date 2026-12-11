/**
 * Deterministic Headless-First Simulation Engine for PROJECT ATLAS.
 *
 * Pure ES module with ZERO DOM, Three.js, or filesystem dependencies.
 * Guarantees bit-for-bit identical simulation behavior between browser and headless Node.js.
 */

import {
  ROBOT_MODEL,
  validateJointLimits,
  computeJointMoveDuration,
} from '../robot-model/index.js';
import {
  computeFK,
  solveIK,
  normalizeTargetPose,
  vecAdd,
  vecSub,
  vecDist,
  mat3Mul,
  mat3Transpose,
  mat3Vec,
  rotZ,
} from '../kinematics/index.js';
import {
  checkConfigurationCollision,
  checkSweptPath,
  buildCarriedObjectOBB,
} from '../collision-engine/index.js';

/**
 * Deterministic Mulberry32 PRNG.
 * @param {number} seed
 */
export function createRng(seed = 42) {
  let a = (seed >>> 0) || 1;
  return function next() {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function deepClone(obj) {
  return JSON.parse(JSON.stringify(obj));
}

function wrapAngleDiff(a, b) {
  let d = ((a - b + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;
  if (d <= -Math.PI) d += 2 * Math.PI;
  return Math.abs(d);
}

/**
 * Default fallback scenario (Level 1 Baseline) for standalone instantiation.
 */
export const DEFAULT_BASELINE_SCENARIO = Object.freeze({
  id: 'baseline',
  name: 'Level 1 — Baseline Energy Module Transfer',
  level: 1,
  description: 'Clear workspace. Transport energy module EM-01 from Source Station A to Processing Station B.',
  workspace: { ...ROBOT_MODEL.workspace },
  initialJoints: [...ROBOT_MODEL.homeJoints],
  platforms: [
    {
      id: 'source_station',
      label: 'Source Station A',
      role: 'source',
      position: [0.46, -0.34, 0.02],
      size: [0.18, 0.18, 0.04],
      yaw: 0,
    },
    {
      id: 'destination_station',
      label: 'Processing Station B',
      role: 'destination',
      position: [0.46, 0.34, 0.02],
      size: [0.18, 0.18, 0.04],
      yaw: 0,
    },
  ],
  objects: [
    {
      id: 'EM-01',
      name: 'Energy Module 01',
      position: [0.46, -0.34, 0.08], // rests on top of z=0.04 platform, height=0.08 -> center at z=0.08
      yaw: 0,
      size: [0.07, 0.07, 0.08],
    },
  ],
  destination: {
    id: 'destination_station',
    targetObjectId: 'EM-01',
    position: [0.46, 0.34, 0.08], // expected placed center of EM-01
    surfaceZ: 0.04,
    tolerance: 0.025, // 25 mm XY tolerance
    zTolerance: 0.012,
    yawTolerance: null, // optional
  },
  obstacles: [],
  sensorNoise: {
    enabled: false,
    maxPositionError: 0,
    maxYawError: 0,
  },
  faultInjection: {
    enabled: false,
    gripperSlipAttempts: 0,
  },
});

export class SimulationEngine {
  /**
   * @param {object} [scenario]
   * @param {{ seed?: number, scenarioResolver?: (id: string) => object }} [options]
   */
  constructor(scenario = DEFAULT_BASELINE_SCENARIO, options = {}) {
    this._scenarioResolver = options.scenarioResolver || null;
    this._scenario = deepClone(scenario || DEFAULT_BASELINE_SCENARIO);
    this._seed = Number.isFinite(options.seed) ? Math.trunc(options.seed) : 42;
    this.reset({ scenario: this._scenario, seed: this._seed });
  }

  /**
   * Deterministic full reset of simulation state, clock, RNG, logs, and trajectory history.
   */
  reset(options = {}) {
    if (options.scenario) {
      this._scenario = deepClone(options.scenario);
    }
    if (Number.isFinite(options.seed)) {
      this._seed = Math.trunc(options.seed);
    }

    this._rng = createRng(this._seed);
    const sc = this._scenario;

    this._workspace = { ...ROBOT_MODEL.workspace, ...(sc.workspace || {}) };
    this._joints = Array.isArray(sc.initialJoints) && sc.initialJoints.length === 6
      ? [...sc.initialJoints]
      : [...ROBOT_MODEL.homeJoints];

    this._platforms = deepClone(sc.platforms || []);
    this._obstacles = deepClone(sc.obstacles || []);
    this._destination = deepClone(sc.destination);
    this._sensorNoise = {
      enabled: false,
      maxPositionError: 0,
      maxYawError: 0,
      ...(sc.sensorNoise || {}),
    };
    this._faultInjection = {
      enabled: false,
      gripperSlipAttempts: 0,
      ...(sc.faultInjection || {}),
    };

    // Initialize manipulable objects
    this._objects = new Map();
    this._sensorOffsets = new Map();
    for (const obj of sc.objects || []) {
      const cloned = {
        id: obj.id,
        name: obj.name || obj.id,
        position: [...obj.position],
        yaw: obj.yaw || 0,
        size: [...(obj.size || [0.07, 0.07, 0.08])],
        held: false,
        everPicked: false,
        localOffset: null,
        localRotation: null,
      };
      this._objects.set(cloned.id, cloned);

      // Deterministic bounded sensor offset per object for this seed
      if (this._sensorNoise.enabled && this._sensorNoise.maxPositionError > 0) {
        const maxPos = this._sensorNoise.maxPositionError;
        const maxYaw = this._sensorNoise.maxYawError || 0;
        // Sample inside disk of radius maxPos (XY) and bounded Z
        const angle = this._rng() * 2 * Math.PI;
        const rad = Math.sqrt(this._rng()) * maxPos;
        const dx = rad * Math.cos(angle);
        const dy = rad * Math.sin(angle);
        const dz = (this._rng() * 2 - 1) * Math.min(maxPos * 0.25, 0.0025);
        const dyaw = (this._rng() * 2 - 1) * maxYaw;
        this._sensorOffsets.set(cloned.id, { pos: [dx, dy, dz], yaw: dyaw });
      } else {
        this._sensorOffsets.set(cloned.id, { pos: [0, 0, 0], yaw: 0 });
      }
    }

    this._gripper = {
      state: 'open',
      jawWidth: ROBOT_MODEL.gripper.openWidth,
      holdingObjectId: null,
      graspQuality: 0,
      contactDetected: false,
      graspAttempts: 0,
    };

    this._metrics = {
      simTime: 0,
      totalJointMovement: 0,
      endEffectorPathLength: 0,
      commandCount: 0,
      moveCommandCount: 0,
      gripperCommandCount: 0,
      collisionCount: 0,
      constraintViolationCount: 0,
      minObservedClearance: Infinity,
    };

    this._logs = [];
    this._logSeq = 0;
    this._plannedPath = [];
    this._lastCommand = null;
    this._lastCollision = null;
    this._frames = [];

    this._recordFrame('reset');
    this._appendLog('resetSimulation', true, 'OK', `Simulation reset to scenario "${sc.id}" (seed=${this._seed}).`, {
      scenarioId: sc.id,
      seed: this._seed,
    });

    return this.getState();
  }

  /**
   * Load another scenario via configured scenarioResolver or direct scenario object.
   */
  runScenario(scenarioOrId, seed = 42) {
    let scenarioObj = null;
    if (typeof scenarioOrId === 'string') {
      if (!this._scenarioResolver) {
        return {
          ok: false,
          code: 'SCENARIO_NOT_FOUND',
          message: `No scenario resolver registered to load scenario "${scenarioOrId}".`,
        };
      }
      scenarioObj = this._scenarioResolver(scenarioOrId);
      if (!scenarioObj) {
        return {
          ok: false,
          code: 'SCENARIO_NOT_FOUND',
          message: `Scenario "${scenarioOrId}" not found.`,
        };
      }
    } else if (scenarioOrId && typeof scenarioOrId === 'object') {
      scenarioObj = scenarioOrId;
    } else {
      return {
        ok: false,
        code: 'INVALID_INPUT',
        message: 'runScenario expects a scenario ID string or scenario configuration object.',
      };
    }
    const state = this.reset({ scenario: scenarioObj, seed });
    return { ok: true, code: 'OK', data: state };
  }

  _appendLog(command, ok, code, message, details = null) {
    const entry = {
      seq: ++this._logSeq,
      simTime: Number(this._metrics.simTime.toFixed(4)),
      command,
      ok,
      code,
      message,
      ...(details ? { details } : {}),
    };
    this._logs.push(entry);
    this._lastCommand = entry;
    return entry;
  }

  _getHeldObjectDescriptor() {
    if (!this._gripper.holdingObjectId) return null;
    const obj = this._objects.get(this._gripper.holdingObjectId);
    if (!obj) return null;
    return {
      id: obj.id,
      size: obj.size,
      localOffset: obj.localOffset,
      localRotation: obj.localRotation,
    };
  }

  _buildCollisionScene(extra = {}) {
    return {
      obstacles: this._obstacles,
      platforms: this._platforms,
      workspace: this._workspace,
      heldObject: this._getHeldObjectDescriptor(),
      ...extra,
    };
  }

  _updateHeldObjectPose(fk) {
    if (!this._gripper.holdingObjectId) return;
    const obj = this._objects.get(this._gripper.holdingObjectId);
    if (!obj) return;
    const obb = buildCarriedObjectOBB(fk, {
      id: obj.id,
      size: obj.size,
      localOffset: obj.localOffset,
      localRotation: obj.localRotation,
    });
    obj.position = obb.center;
    // Extract yaw from object X-axis projection onto world XY
    obj.yaw = Math.atan2(obb.rotation[1][0], obb.rotation[0][0]);
  }

  _recordFrame(event, collisionInfo = null) {
    const fk = computeFK(this._joints);
    this._updateHeldObjectPose(fk);
    const objectsSnapshot = {};
    for (const [id, obj] of this._objects.entries()) {
      objectsSnapshot[id] = {
        position: [...obj.position],
        yaw: obj.yaw,
        size: [...obj.size],
        held: obj.held,
      };
    }
    this._frames.push({
      simTime: Number(this._metrics.simTime.toFixed(4)),
      joints: [...this._joints],
      tcpPosition: [...fk.tcp.position],
      gripperState: this._gripper.state,
      jawWidth: this._gripper.jawWidth,
      holdingObjectId: this._gripper.holdingObjectId,
      objects: objectsSnapshot,
      event,
      collision: collisionInfo ? deepClone(collisionInfo) : null,
    });
  }

  // -------------------------------------------------------------------------
  // Read-only Observation & Inspection Methods
  // -------------------------------------------------------------------------

  getScenario() {
    return deepClone(this._scenario);
  }

  getSeed() {
    return this._seed;
  }

  getJointPositions() {
    return [...this._joints];
  }

  getEndEffectorPose() {
    const fk = computeFK(this._joints);
    return deepClone(fk.tcp);
  }

  getState() {
    const fk = computeFK(this._joints);
    const col = checkConfigurationCollision(this._joints, this._buildCollisionScene());
    return {
      scenarioId: this._scenario.id,
      seed: this._seed,
      simTime: Number(this._metrics.simTime.toFixed(4)),
      joints: [...this._joints],
      endEffectorPose: deepClone(fk.tcp),
      gripper: { ...this._gripper },
      colliding: col.colliding,
      minClearance: Number(col.minClearance.toFixed(4)),
      lastCollision: this._lastCollision ? deepClone(this._lastCollision) : null,
      lastCommand: this._lastCommand ? deepClone(this._lastCommand) : null,
      metrics: this.getMetrics(),
      missionStatus: this.getMissionStatus(),
    };
  }

  getObjectPose(objectId) {
    const obj = this._objects.get(objectId);
    if (!obj) {
      return {
        ok: false,
        code: 'OBJECT_NOT_FOUND',
        message: `Object "${objectId}" does not exist in scenario "${this._scenario.id}".`,
      };
    }
    const noise = this._sensorOffsets.get(objectId) || { pos: [0, 0, 0], yaw: 0 };
    // Apply bounded sensor offset when object is not held in gripper
    const applyNoise = !obj.held && this._sensorNoise.enabled;
    const measuredPos = applyNoise
      ? vecAdd(obj.position, noise.pos)
      : [...obj.position];
    const measuredYaw = applyNoise ? obj.yaw + noise.yaw : obj.yaw;

    return {
      ok: true,
      code: 'OK',
      data: {
        id: obj.id,
        name: obj.name,
        position: measuredPos,
        yaw: measuredYaw,
        size: [...obj.size],
        held: obj.held,
        uncertainty: {
          enabled: this._sensorNoise.enabled && !obj.held,
          maxPositionError: this._sensorNoise.enabled && !obj.held ? this._sensorNoise.maxPositionError : 0,
          maxYawError: this._sensorNoise.enabled && !obj.held ? this._sensorNoise.maxYawError : 0,
        },
      },
    };
  }

  scanEnvironment() {
    const objects = [];
    for (const id of this._objects.keys()) {
      const res = this.getObjectPose(id);
      if (res.ok) objects.push(res.data);
    }
    return {
      scenarioId: this._scenario.id,
      scenarioName: this._scenario.name,
      seed: this._seed,
      workspace: deepClone(this._workspace),
      platforms: deepClone(this._platforms),
      obstacles: deepClone(this._obstacles),
      objects,
      destination: {
        id: this._destination.id,
        targetObjectId: this._destination.targetObjectId,
        position: [...this._destination.position],
        surfaceZ: this._destination.surfaceZ,
        tolerance: this._destination.tolerance,
        zTolerance: this._destination.zTolerance ?? 0.012,
        yawTolerance: this._destination.yawTolerance ?? null,
      },
      sensorModel: {
        noiseEnabled: this._sensorNoise.enabled,
        maxPositionError: this._sensorNoise.maxPositionError,
        maxYawError: this._sensorNoise.maxYawError,
      },
    };
  }

  inspectGripper() {
    const obj = this._gripper.holdingObjectId
      ? this._objects.get(this._gripper.holdingObjectId)
      : null;
    return {
      state: this._gripper.state,
      jawWidth: this._gripper.jawWidth,
      holdingObjectId: this._gripper.holdingObjectId,
      holdingObjectSize: obj ? [...obj.size] : null,
      graspQuality: this._gripper.graspQuality,
      contactDetected: this._gripper.contactDetected,
      graspAttempts: this._gripper.graspAttempts,
    };
  }

  checkCollision(configuration, options = {}) {
    const scene = this._buildCollisionScene({
      safetyMargin: options.safetyMargin || 0,
      ...(options.ignoreHeldObject ? { heldObject: null } : {}),
    });

    // Swept check mode if `fromJoints` and `toJoints` provided
    if (configuration && typeof configuration === 'object' && !Array.isArray(configuration)) {
      if (Array.isArray(configuration.fromJoints) && Array.isArray(configuration.toJoints)) {
        const v1 = validateJointLimits(configuration.fromJoints);
        const v2 = validateJointLimits(configuration.toJoints);
        if (!v1.valid || !v2.valid) {
          return {
            ok: false,
            code: 'JOINT_LIMIT_VIOLATION',
            message: 'One or both configurations violate joint limits.',
            details: { fromViolations: v1.violations, toViolations: v2.violations },
          };
        }
        const swept = checkSweptPath(configuration.fromJoints, configuration.toJoints, scene, options);
        return { ok: true, code: 'OK', data: swept };
      }
      if (Array.isArray(configuration.joints)) {
        configuration = configuration.joints;
      }
    }

    const valid = validateJointLimits(configuration);
    if (!valid.valid) {
      return {
        ok: false,
        code: 'JOINT_LIMIT_VIOLATION',
        message: 'Joint configuration violates robot limits.',
        details: { violations: valid.violations },
      };
    }

    const res = checkConfigurationCollision(configuration, scene);
    return { ok: true, code: 'OK', data: res };
  }

  setPlannedPath(waypoints) {
    if (!Array.isArray(waypoints)) return;
    this._plannedPath = waypoints
      .filter((p) => Array.isArray(p) && p.length === 3)
      .map((p) => [Number(p[0]), Number(p[1]), Number(p[2])]);
  }

  getPlannedPath() {
    return deepClone(this._plannedPath);
  }

  getFrames() {
    return deepClone(this._frames);
  }

  getExecutionLogs() {
    return deepClone(this._logs);
  }

  getMetrics() {
    return {
      simTime: Number(this._metrics.simTime.toFixed(4)),
      totalJointMovement: Number(this._metrics.totalJointMovement.toFixed(4)),
      endEffectorPathLength: Number(this._metrics.endEffectorPathLength.toFixed(4)),
      commandCount: this._metrics.commandCount,
      moveCommandCount: this._metrics.moveCommandCount,
      gripperCommandCount: this._metrics.gripperCommandCount,
      collisionCount: this._metrics.collisionCount,
      constraintViolationCount: this._metrics.constraintViolationCount,
      minObservedClearance: Number.isFinite(this._metrics.minObservedClearance)
        ? Number(this._metrics.minObservedClearance.toFixed(4))
        : null,
    };
  }

  // -------------------------------------------------------------------------
  // Actuation & Motion Commands
  // -------------------------------------------------------------------------

  /**
   * Execute a synchronized joint-space move from current joints to `targetJoints`.
   * Performs full swept collision checking before committing motion.
   */
  moveJoints(targetJoints, options = {}) {
    this._metrics.commandCount++;
    this._metrics.moveCommandCount++;

    const speedScale = options.speedScale ?? ROBOT_MODEL.timing.defaultSpeedScale;
    if (
      typeof speedScale !== 'number' ||
      !Number.isFinite(speedScale) ||
      speedScale < ROBOT_MODEL.timing.minSpeedScale ||
      speedScale > ROBOT_MODEL.timing.maxSpeedScale
    ) {
      this._metrics.constraintViolationCount++;
      const msg = `Invalid speedScale ${speedScale}; must be within [${ROBOT_MODEL.timing.minSpeedScale}, ${ROBOT_MODEL.timing.maxSpeedScale}].`;
      this._appendLog('moveJoints', false, 'SPEED_LIMIT_EXCEEDED', msg, { speedScale });
      return { ok: false, code: 'SPEED_LIMIT_EXCEEDED', message: msg };
    }

    const limitCheck = validateJointLimits(targetJoints);
    if (!limitCheck.valid) {
      this._metrics.constraintViolationCount++;
      const msg = `Joint limit violation on ${limitCheck.violations.map((v) => v.name).join(', ')}.`;
      this._appendLog('moveJoints', false, 'JOINT_LIMIT_VIOLATION', msg, { violations: limitCheck.violations });
      return { ok: false, code: 'JOINT_LIMIT_VIOLATION', message: msg, details: { violations: limitCheck.violations } };
    }

    const startJoints = [...this._joints];
    const scene = this._buildCollisionScene();
    const swept = checkSweptPath(startJoints, targetJoints, scene);

    if (swept.minClearance < this._metrics.minObservedClearance) {
      this._metrics.minObservedClearance = swept.minClearance;
    }

    if (swept.colliding) {
      this._metrics.collisionCount++;
      const c0 = swept.firstCollision.contacts[0];
      const msg = `Collision detected at t=${swept.firstCollision.t.toFixed(3)}: link "${c0.link}" hit "${c0.obstacle}" at [${c0.point.map((n) => n.toFixed(3)).join(', ')}]. Motion halted.`;
      this._lastCollision = {
        simTime: Number(this._metrics.simTime.toFixed(4)),
        ...swept.firstCollision,
      };
      // Advance simulation time slightly for aborted command and record collision marker
      this._metrics.simTime += ROBOT_MODEL.timing.moveCommandOverhead;
      this._recordFrame('collision_halted', this._lastCollision);
      this._appendLog('moveJoints', false, 'COLLISION_DETECTED', msg, {
        t: swept.firstCollision.t,
        tcpPosition: swept.firstCollision.tcpPosition,
        contacts: swept.firstCollision.contacts,
      });
      return {
        ok: false,
        code: 'COLLISION_DETECTED',
        message: msg,
        details: {
          t: swept.firstCollision.t,
          tcpPosition: swept.firstCollision.tcpPosition,
          contacts: swept.firstCollision.contacts,
          lastSafeJoints: swept.lastSafeJoints,
        },
      };
    }

    // Commit collision-free motion and integrate deterministic metrics + playback frames
    const moveDuration = computeJointMoveDuration(startJoints, targetJoints, speedScale);
    const totalDuration = moveDuration + ROBOT_MODEL.timing.moveCommandOverhead;

    let jointDeltaSum = 0;
    for (let i = 0; i < 6; i++) {
      jointDeltaSum += Math.abs(targetJoints[i] - startJoints[i]);
    }

    // Sample trajectory for accurate path length and smooth 3D playback
    const sampleCount = Math.max(4, Math.min(40, Math.ceil(moveDuration / 0.05)));
    let prevTcp = computeFK(startJoints).tcp.position;
    let pathLen = 0;
    const t0 = this._metrics.simTime;

    for (let k = 1; k <= sampleCount; k++) {
      const u = k / sampleCount;
      // Smoothstep-like trapezoidal approximation for frame timestamps, linear in joint space
      const q = new Array(6);
      for (let i = 0; i < 6; i++) {
        q[i] = startJoints[i] + (targetJoints[i] - startJoints[i]) * u;
      }
      this._joints = q;
      this._metrics.simTime = t0 + totalDuration * u;
      const fk = computeFK(q);
      pathLen += vecDist(prevTcp, fk.tcp.position);
      prevTcp = fk.tcp.position;
      this._recordFrame(k === sampleCount ? 'move_complete' : 'move_step');
    }

    this._metrics.simTime = t0 + totalDuration;
    this._metrics.totalJointMovement += jointDeltaSum;
    this._metrics.endEffectorPathLength += pathLen;

    const endFk = computeFK(this._joints);
    this._appendLog(
      'moveJoints',
      true,
      'OK',
      `Moved joints in ${totalDuration.toFixed(3)}s (Δq=${jointDeltaSum.toFixed(3)} rad, path=${pathLen.toFixed(3)} m).`,
      {
        duration: Number(totalDuration.toFixed(4)),
        jointMovement: Number(jointDeltaSum.toFixed(4)),
        pathLength: Number(pathLen.toFixed(4)),
        tcpPosition: endFk.tcp.position,
      }
    );

    return {
      ok: true,
      code: 'OK',
      data: {
        joints: [...this._joints],
        tcpPosition: endFk.tcp.position,
        duration: Number(totalDuration.toFixed(4)),
        jointMovement: Number(jointDeltaSum.toFixed(4)),
        pathLength: Number(pathLen.toFixed(4)),
        minClearance: Number(swept.minClearance.toFixed(4)),
      },
    };
  }

  /**
   * Move TCP to a target Cartesian pose.
   * Supports `mode: 'joint'` (default) or `mode: 'linear'` (Cartesian straight-line interpolation).
   */
  moveToPose(targetPose, options = {}) {
    const mode = options.mode || 'joint';
    const speedScale = options.speedScale ?? ROBOT_MODEL.timing.defaultSpeedScale;

    if (mode === 'joint') {
      const ik = solveIK(targetPose, { seedJoints: this._joints });
      if (!ik.ok) {
        this._metrics.commandCount++;
        this._metrics.moveCommandCount++;
        this._metrics.constraintViolationCount++;
        this._appendLog('moveToPose', false, ik.code, ik.message, ik.details || null);
        return { ok: false, code: ik.code, message: ik.message, details: ik.details || null };
      }
      return this.moveJoints(ik.joints, { speedScale });
    }

    if (mode !== 'linear') {
      return {
        ok: false,
        code: 'INVALID_INPUT',
        message: `Unsupported moveToPose mode "${mode}". Use "joint" or "linear".`,
      };
    }

    // Linear Cartesian interpolation mode
    this._metrics.commandCount++;
    this._metrics.moveCommandCount++;

    if (
      typeof speedScale !== 'number' ||
      !Number.isFinite(speedScale) ||
      speedScale < ROBOT_MODEL.timing.minSpeedScale ||
      speedScale > ROBOT_MODEL.timing.maxSpeedScale
    ) {
      this._metrics.constraintViolationCount++;
      const msg = `Invalid speedScale ${speedScale}; must be within [${ROBOT_MODEL.timing.minSpeedScale}, ${ROBOT_MODEL.timing.maxSpeedScale}].`;
      this._appendLog('moveToPose', false, 'SPEED_LIMIT_EXCEEDED', msg, { speedScale });
      return { ok: false, code: 'SPEED_LIMIT_EXCEEDED', message: msg };
    }

    const parsed = normalizeTargetPose(targetPose);
    if (!parsed.ok) {
      this._metrics.constraintViolationCount++;
      this._appendLog('moveToPose', false, 'INVALID_INPUT', parsed.reason);
      return { ok: false, code: 'INVALID_INPUT', message: parsed.reason };
    }

    const startFk = computeFK(this._joints);
    const pStart = startFk.tcp.position;
    const pEnd = parsed.position;
    const dist = vecDist(pStart, pEnd);
    const steps = Math.max(2, Math.ceil(dist / 0.015));

    // Pre-solve and collision-check the entire linear path atomically before executing
    const jointWaypoints = [[...this._joints]];
    let prevQ = [...this._joints];
    let minClearance = Infinity;
    const scene = this._buildCollisionScene();

    for (let k = 1; k <= steps; k++) {
      const u = k / steps;
      const pInterp = [
        pStart[0] + (pEnd[0] - pStart[0]) * u,
        pStart[1] + (pEnd[1] - pStart[1]) * u,
        pStart[2] + (pEnd[2] - pStart[2]) * u,
      ];
      const ik = solveIK(
        { position: pInterp, orientation: { rotationMatrix: parsed.rotationMatrix } },
        { seedJoints: prevQ }
      );
      if (!ik.ok) {
        this._metrics.constraintViolationCount++;
        const msg = `Linear move IK failed at step ${k}/${steps} (u=${u.toFixed(2)}): ${ik.message}`;
        this._appendLog('moveToPose', false, ik.code, msg, { step: k, steps, position: pInterp });
        return { ok: false, code: ik.code, message: msg, details: { step: k, steps, position: pInterp } };
      }

      const swept = checkSweptPath(prevQ, ik.joints, scene);
      if (swept.minClearance < minClearance) minClearance = swept.minClearance;
      if (swept.colliding) {
        this._metrics.collisionCount++;
        const c0 = swept.firstCollision.contacts[0];
        const msg = `Collision during linear move at u=${u.toFixed(2)}: link "${c0.link}" hit "${c0.obstacle}".`;
        this._lastCollision = {
          simTime: Number(this._metrics.simTime.toFixed(4)),
          ...swept.firstCollision,
        };
        this._metrics.simTime += ROBOT_MODEL.timing.moveCommandOverhead;
        this._recordFrame('collision_halted', this._lastCollision);
        this._appendLog('moveToPose', false, 'COLLISION_DETECTED', msg, swept.firstCollision);
        return { ok: false, code: 'COLLISION_DETECTED', message: msg, details: swept.firstCollision };
      }

      jointWaypoints.push(ik.joints);
      prevQ = ik.joints;
    }

    if (minClearance < this._metrics.minObservedClearance) {
      this._metrics.minObservedClearance = minClearance;
    }

    // Commit entire verified linear motion
    let totalMoveTime = 0;
    let jointDeltaSum = 0;
    let pathLen = 0;
    const segTimes = [];
    for (let k = 1; k < jointWaypoints.length; k++) {
      const qA = jointWaypoints[k - 1];
      const qB = jointWaypoints[k];
      // Continuous linear path uses max joint velocity without stopping at every micro-step
      let segT = 0;
      for (let i = 0; i < 6; i++) {
        const dq = Math.abs(qB[i] - qA[i]);
        jointDeltaSum += dq;
        segT = Math.max(segT, dq / (ROBOT_MODEL.joints[i].maxVelocity * speedScale));
      }
      segTimes.push(segT);
      totalMoveTime += segT;
    }
    // Add one ramp-up/ramp-down overhead for the continuous linear segment
    const rampOverhead = 0.25 / speedScale;
    const totalDuration = totalMoveTime + rampOverhead + ROBOT_MODEL.timing.moveCommandOverhead;

    const t0 = this._metrics.simTime;
    let prevTcp = pStart;
    let accumT = 0;
    for (let k = 1; k < jointWaypoints.length; k++) {
      accumT += segTimes[k - 1];
      const frac = totalMoveTime > 1e-9 ? accumT / totalMoveTime : k / (jointWaypoints.length - 1);
      this._joints = jointWaypoints[k];
      this._metrics.simTime = t0 + totalDuration * frac;
      const fk = computeFK(this._joints);
      pathLen += vecDist(prevTcp, fk.tcp.position);
      prevTcp = fk.tcp.position;
      this._recordFrame(k === jointWaypoints.length - 1 ? 'move_complete' : 'move_step');
    }

    this._metrics.simTime = t0 + totalDuration;
    this._metrics.totalJointMovement += jointDeltaSum;
    this._metrics.endEffectorPathLength += pathLen;

    const endFk = computeFK(this._joints);
    this._appendLog(
      'moveToPose',
      true,
      'OK',
      `Linear move completed in ${totalDuration.toFixed(3)}s (path=${pathLen.toFixed(3)} m).`,
      {
        mode: 'linear',
        duration: Number(totalDuration.toFixed(4)),
        jointMovement: Number(jointDeltaSum.toFixed(4)),
        pathLength: Number(pathLen.toFixed(4)),
        tcpPosition: endFk.tcp.position,
      }
    );

    return {
      ok: true,
      code: 'OK',
      data: {
        joints: [...this._joints],
        tcpPosition: endFk.tcp.position,
        duration: Number(totalDuration.toFixed(4)),
        jointMovement: Number(jointDeltaSum.toFixed(4)),
        pathLength: Number(pathLen.toFixed(4)),
        minClearance: Number(minClearance.toFixed(4)),
      },
    };
  }

  /**
   * Close gripper jaws. Grasps any unheld energy module within documented grasp envelope.
   */
  closeGripper() {
    this._metrics.commandCount++;
    this._metrics.gripperCommandCount++;
    this._metrics.simTime += ROBOT_MODEL.gripper.actuationTime;

    if (this._gripper.holdingObjectId) {
      const msg = `Gripper is already holding object "${this._gripper.holdingObjectId}".`;
      this._appendLog('closeGripper', false, 'GRIPPER_OCCUPIED', msg);
      return { ok: false, code: 'GRIPPER_OCCUPIED', message: msg };
    }

    this._gripper.state = 'closed';
    this._gripper.graspAttempts++;

    const fk = computeFK(this._joints);
    const pTcp = fk.tcp.position;
    const approach = fk.tcp.approachVector;

    // Check gripper points reasonably downward for stable pick
    const downAlignment = -approach[2]; // dot(approach, [0,0,-1])
    if (downAlignment < ROBOT_MODEL.gripper.graspMinAlignmentCos) {
      this._gripper.jawWidth = ROBOT_MODEL.gripper.closedWidth;
      this._gripper.contactDetected = false;
      this._gripper.graspQuality = 0;
      const msg = `Gripper closed, but TCP orientation is not aligned top-down (alignment=${downAlignment.toFixed(3)} < ${ROBOT_MODEL.gripper.graspMinAlignmentCos}).`;
      this._recordFrame('gripper_closed_empty');
      this._appendLog('closeGripper', false, 'GRASP_ALIGNMENT_ERROR', msg, { downAlignment });
      return { ok: false, code: 'GRASP_ALIGNMENT_ERROR', message: msg, details: { downAlignment } };
    }

    // Find closest unheld object within grasp envelope
    let candidate = null;
    let bestDist = Infinity;
    for (const obj of this._objects.values()) {
      if (obj.held) continue;
      const dxy = Math.hypot(pTcp[0] - obj.position[0], pTcp[1] - obj.position[1]);
      const dz = Math.abs(pTcp[2] - obj.position[2]);
      if (dxy <= ROBOT_MODEL.gripper.graspRadiusXY && dz <= ROBOT_MODEL.gripper.graspToleranceZ) {
        const d = Math.hypot(dxy, dz);
        if (d < bestDist) {
          bestDist = d;
          candidate = { obj, dxy, dz };
        }
      }
    }

    if (!candidate) {
      this._gripper.jawWidth = ROBOT_MODEL.gripper.closedWidth;
      this._gripper.contactDetected = false;
      this._gripper.graspQuality = 0;
      // Report nearest object distance for actionable diagnostics
      let nearest = null;
      for (const obj of this._objects.values()) {
        const dxy = Math.hypot(pTcp[0] - obj.position[0], pTcp[1] - obj.position[1]);
        const dz = Math.abs(pTcp[2] - obj.position[2]);
        if (!nearest || dxy + dz < nearest.dxy + nearest.dz) {
          nearest = { id: obj.id, dxy, dz };
        }
      }
      const msg = nearest
        ? `Gripper closed on empty air. Nearest object "${nearest.id}" is dXY=${(nearest.dxy * 1000).toFixed(1)}mm, dZ=${(nearest.dz * 1000).toFixed(1)}mm away (limits: XY<=${(ROBOT_MODEL.gripper.graspRadiusXY * 1000).toFixed(0)}mm, Z<=${(ROBOT_MODEL.gripper.graspToleranceZ * 1000).toFixed(0)}mm).`
        : 'Gripper closed with no object in range.';
      this._recordFrame('gripper_closed_empty');
      this._appendLog('closeGripper', false, 'OBJECT_NOT_IN_RANGE', msg, { nearest, tcpPosition: pTcp });
      return { ok: false, code: 'OBJECT_NOT_IN_RANGE', message: msg, details: { nearest, tcpPosition: pTcp } };
    }

    // Optional deterministic fault injection (e.g., first-attempt gripper slip)
    if (
      this._faultInjection.enabled &&
      this._gripper.graspAttempts <= (this._faultInjection.gripperSlipAttempts || 0)
    ) {
      this._gripper.jawWidth = ROBOT_MODEL.gripper.closedWidth;
      this._gripper.contactDetected = true;
      this._gripper.graspQuality = 0.15;
      const msg = `Transient gripper slip fault on attempt #${this._gripper.graspAttempts} for "${candidate.obj.id}". Inspect gripper and retry grasp.`;
      this._recordFrame('gripper_slip_fault');
      this._appendLog('closeGripper', false, 'GRIPPER_SLIP_FAULT', msg, {
        objectId: candidate.obj.id,
        attempt: this._gripper.graspAttempts,
      });
      return {
        ok: false,
        code: 'GRIPPER_SLIP_FAULT',
        message: msg,
        details: { objectId: candidate.obj.id, attempt: this._gripper.graspAttempts },
      };
    }

    // Successful grasp! Compute rigid local transform from TCP to object
    const obj = candidate.obj;
    const R_tcp = fk.tcp.orientation.rotationMatrix;
    const R_tcpT = mat3Transpose(R_tcp);
    obj.localOffset = mat3Vec(R_tcpT, vecSub(obj.position, pTcp));
    obj.localRotation = mat3Mul(R_tcpT, rotZ(obj.yaw));
    obj.held = true;
    obj.everPicked = true;

    this._gripper.holdingObjectId = obj.id;
    this._gripper.jawWidth = Math.min(obj.size[0], obj.size[1]);
    this._gripper.contactDetected = true;
    this._gripper.graspQuality = Number(
      Math.max(0.5, 1.0 - candidate.dxy / (ROBOT_MODEL.gripper.graspRadiusXY * 2)).toFixed(3)
    );

    this._recordFrame('gripper_grasped');
    const msg = `Grasped "${obj.id}" (dXY=${(candidate.dxy * 1000).toFixed(1)}mm, dZ=${(candidate.dz * 1000).toFixed(1)}mm, quality=${this._gripper.graspQuality}).`;
    this._appendLog('closeGripper', true, 'OK', msg, {
      objectId: obj.id,
      graspQuality: this._gripper.graspQuality,
    });

    return {
      ok: true,
      code: 'OK',
      data: {
        holdingObjectId: obj.id,
        graspQuality: this._gripper.graspQuality,
        jawWidth: this._gripper.jawWidth,
      },
    };
  }

  /**
   * Open gripper jaws. Releases held object onto the supporting surface below it.
   */
  openGripper() {
    this._metrics.commandCount++;
    this._metrics.gripperCommandCount++;
    this._metrics.simTime += ROBOT_MODEL.gripper.actuationTime;

    const releasedId = this._gripper.holdingObjectId;
    this._gripper.state = 'open';
    this._gripper.jawWidth = ROBOT_MODEL.gripper.openWidth;
    this._gripper.holdingObjectId = null;
    this._gripper.contactDetected = false;
    this._gripper.graspQuality = 0;

    if (!releasedId) {
      this._recordFrame('gripper_opened_empty');
      this._appendLog('openGripper', true, 'OK', 'Gripper opened (no object held).');
      return { ok: true, code: 'OK', data: { releasedObjectId: null } };
    }

    const obj = this._objects.get(releasedId);
    const fk = computeFK(this._joints);
    this._updateHeldObjectPose(fk);

    // Determine supporting surface Z directly under object center (platform or table z=0)
    let supportZ = 0;
    for (const p of this._platforms) {
      const hx = p.size[0] * 0.5;
      const hy = p.size[1] * 0.5;
      const topZ = p.position[2] + p.size[2] * 0.5;
      if (
        Math.abs(obj.position[0] - p.position[0]) <= hx &&
        Math.abs(obj.position[1] - p.position[1]) <= hy
      ) {
        if (topZ > supportZ) supportZ = topZ;
      }
    }

    const restingCenterZ = supportZ + obj.size[2] * 0.5;
    const dropHeight = obj.position[2] - restingCenterZ;

    // Prevent unsafe high drops (> 45 mm drop causes impact damage / violation)
    if (dropHeight > 0.045) {
      obj.held = false;
      obj.localOffset = null;
      obj.localRotation = null;
      obj.position[2] = restingCenterZ;
      this._metrics.constraintViolationCount++;
      const msg = `Unsafe release: "${obj.id}" dropped from ${(dropHeight * 1000).toFixed(1)} mm above surface (max safe release height: 45 mm).`;
      this._recordFrame('unsafe_drop');
      this._appendLog('openGripper', false, 'UNSAFE_DROP_HEIGHT', msg, { objectId: obj.id, dropHeight });
      return {
        ok: false,
        code: 'UNSAFE_DROP_HEIGHT',
        message: msg,
        details: { objectId: obj.id, dropHeight, maxDropHeight: 0.045 },
      };
    }

    obj.held = false;
    obj.localOffset = null;
    obj.localRotation = null;
    obj.position[2] = restingCenterZ;

    this._recordFrame('gripper_released');
    const msg = `Released "${obj.id}" at [${obj.position.map((v) => v.toFixed(3)).join(', ')}] (drop=${(Math.max(0, dropHeight) * 1000).toFixed(1)} mm).`;
    this._appendLog('openGripper', true, 'OK', msg, {
      releasedObjectId: obj.id,
      position: [...obj.position],
      dropHeight: Number(Math.max(0, dropHeight).toFixed(4)),
    });

    return {
      ok: true,
      code: 'OK',
      data: {
        releasedObjectId: obj.id,
        position: [...obj.position],
        dropHeight: Number(Math.max(0, dropHeight).toFixed(4)),
      },
    };
  }

  // -------------------------------------------------------------------------
  // Mission Completion Evaluation
  // -------------------------------------------------------------------------

  getMissionStatus() {
    const dest = this._destination;
    const targetObj = this._objects.get(dest.targetObjectId);
    if (!targetObj) {
      return {
        success: false,
        reason: `Target object "${dest.targetObjectId}" missing.`,
        criteria: {},
        placementError: null,
        metrics: this.getMetrics(),
      };
    }

    const dxy = Math.hypot(
      targetObj.position[0] - dest.position[0],
      targetObj.position[1] - dest.position[1]
    );
    const dz = Math.abs(targetObj.position[2] - dest.position[2]);
    const zTol = dest.zTolerance ?? 0.012;
    const yawErr = dest.yawTolerance != null
      ? wrapAngleDiff(targetObj.yaw, dest.yaw || 0)
      : 0;
    const yawOk = dest.yawTolerance == null || yawErr <= dest.yawTolerance;

    const criteria = {
      objectPicked: targetObj.everPicked,
      gripperReleased: !targetObj.held && this._gripper.state === 'open',
      withinXYTolerance: dxy <= dest.tolerance,
      withinZTolerance: dz <= zTol,
      withinOrientationTolerance: yawOk,
      noCollisions: this._metrics.collisionCount === 0,
      noConstraintViolations: this._metrics.constraintViolationCount === 0,
    };

    const success = Object.values(criteria).every(Boolean);

    let reason = 'Mission complete.';
    if (!success) {
      const failed = Object.entries(criteria)
        .filter(([, ok]) => !ok)
        .map(([k]) => k);
      reason = `Incomplete criteria: ${failed.join(', ')}.`;
    }

    return {
      success,
      reason,
      criteria,
      placementError: {
        xy: Number(dxy.toFixed(5)),
        z: Number(dz.toFixed(5)),
        yaw: Number(yawErr.toFixed(5)),
        toleranceXY: dest.tolerance,
        toleranceZ: zTol,
        toleranceYaw: dest.yawTolerance ?? null,
      },
      targetObjectPosition: [...targetObj.position],
      destinationPosition: [...dest.position],
      metrics: this.getMetrics(),
    };
  }
}
