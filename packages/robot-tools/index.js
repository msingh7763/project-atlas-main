/**
 * Documented Low-Level Robot Tool Interface for Candidates and AI Coding Agents.
 *
 * Wraps SimulationEngine + Kinematics into a clean, predictable API contract.
 * Intentionally provides ONLY low-level sensing, kinematics, collision checking,
 * and motion primitives — NO obstacle avoidance, path planning, or optimization logic.
 */

import { ROBOT_MODEL } from '../robot-model/index.js';
import { computeFK, solveIK, createTopDownPose } from '../kinematics/index.js';

/**
 * Create the documented toolset bound to a SimulationEngine instance.
 *
 * @param {import('../simulation-engine/index.js').SimulationEngine} engine
 */
export function createRobotTools(engine) {
  return {
    /** Return static robot kinematic specification, joint limits, and timing limits. */
    getRobotSpec() {
      return ROBOT_MODEL;
    },

    /** Return current robot state, joint angles, TCP pose, gripper state, metrics, and mission status. */
    getRobotState() {
      return { ok: true, code: 'OK', data: engine.getState() };
    },

    /** Return current 6-element joint angles array in radians. */
    getJointPositions() {
      return { ok: true, code: 'OK', data: engine.getJointPositions() };
    },

    /** Return current TCP pose { position, orientation, approachVector }. */
    getEndEffectorPose() {
      return { ok: true, code: 'OK', data: engine.getEndEffectorPose() };
    },

    /** Return workspace bounds, platforms, obstacles, detected objects, and destination info. */
    scanEnvironment() {
      return { ok: true, code: 'OK', data: engine.scanEnvironment() };
    },

    /** Return measured pose and dimensions of a specific object ID. */
    getObjectPose(objectId) {
      return engine.getObjectPose(objectId);
    },

    /** Compute forward kinematics for any 6-element joint array. */
    computeFK(jointPositions) {
      if (!Array.isArray(jointPositions) || jointPositions.length !== 6) {
        return { ok: false, code: 'INVALID_INPUT', message: 'computeFK expects a 6-element joint angle array.' };
      }
      return { ok: true, code: 'OK', data: computeFK(jointPositions) };
    },

    /** Solve analytical 6-DOF inverse kinematics for a target pose. */
    solveIK(targetPose, options = {}) {
      const seedJoints = options.seedJoints || engine.getJointPositions();
      const res = solveIK(targetPose, { ...options, seedJoints });
      if (!res.ok) {
        return { ok: false, code: res.code, message: res.message, details: res.details || null };
      }
      return {
        ok: true,
        code: 'OK',
        data: {
          joints: res.joints,
          branch: res.branch,
          distanceFromSeed: res.distanceFromSeed,
          positionError: res.positionError,
          allSolutions: res.solutions,
        },
      };
    },

    /** Helper to construct a standard top-down grasp pose at [x,y,z] with jaw yaw (rad). */
    createTopDownPose(position, yaw = 0) {
      return createTopDownPose(position, yaw);
    },

    /**
     * Check collision for a static joint array OR a swept segment { fromJoints, toJoints }.
     * Accounts for all robot links, gripper body, and currently held object.
     */
    checkCollision(configuration, options = {}) {
      return engine.checkCollision(configuration, options);
    },

    /** Execute a collision-checked joint-space move to 6 target joint angles. */
    moveJoints(jointPositions, options = {}) {
      return engine.moveJoints(jointPositions, options);
    },

    /** Execute a collision-checked move to a Cartesian target pose (mode: 'joint' | 'linear'). */
    moveToPose(targetPose, options = {}) {
      return engine.moveToPose(targetPose, options);
    },

    /** Close gripper jaws and attempt to grasp any object within the grasp envelope. */
    closeGripper() {
      return engine.closeGripper();
    },

    /** Open gripper jaws and release any held object onto the surface below. */
    openGripper() {
      return engine.openGripper();
    },

    /** Inspect gripper state, jaw width, held object ID, contact detection, and grasp quality. */
    inspectGripper() {
      return { ok: true, code: 'OK', data: engine.inspectGripper() };
    },

    /** Reset simulation to initial scenario state and deterministic seed. */
    resetSimulation(options = {}) {
      return { ok: true, code: 'OK', data: engine.reset(options) };
    },

    /** Return mission completion checklist, placement error, and performance metrics. */
    getMissionStatus() {
      return { ok: true, code: 'OK', data: engine.getMissionStatus() };
    },

    /** Return machine-readable execution command log. */
    getExecutionLogs() {
      return { ok: true, code: 'OK', data: engine.getExecutionLogs() };
    },

    /** Load and deterministically reset a scenario by ID or config object. */
    runScenario(scenarioId, seed = 42) {
      return engine.runScenario(scenarioId, seed);
    },

    /** Optional: publish planned 3D waypoints [[x,y,z], ...] for dashboard visualization. */
    setPlannedPath(waypoints) {
      engine.setPlannedPath(waypoints);
      return { ok: true, code: 'OK' };
    },
  };
}
