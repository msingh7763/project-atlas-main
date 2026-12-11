/**
 * ATLAS-6R Six-Axis Industrial Manipulator Specification
 *
 * Coordinate Convention (World Frame):
 *   - Right-handed Cartesian frame, units in meters (m) and radians (rad).
 *   - Origin (0, 0, 0) at center of robot base on the worktable surface (z = 0).
 *   - +X: forward toward front of workcell
 *   - +Y: left
 *   - +Z: vertically upward
 *
 * Kinematic Chain (Spherical Wrist, X-Y-X):
 *   Base (0,0,0) -> Trans(0,0,d1) -> J1(RotZ) -> J2(RotY) -> Trans(0,0,L2)
 *   -> J3(RotY) -> Trans(L3,0,0) -> J4(RotX) -> J5(RotY) -> J6(RotX)
 *   -> Trans(dTool,0,0) * RotY(+pi/2) -> TCP
 *
 * At HOME_JOINTS = [0, 0, 0, 0, pi/2, 0]:
 *   - Upper arm points +Z, forearm points +X, gripper points straight down (-Z).
 *   - TCP position = (0.38, 0.0, 0.60), TCP +Z = (0, 0, -1).
 */

export const ROBOT_MODEL = Object.freeze({
  id: 'ATLAS-6R',
  name: 'ATLAS-6R Industrial 6-Axis Manipulator',
  dof: 6,
  units: {
    length: 'meters',
    angle: 'radians',
    time: 'seconds',
  },
  dimensions: Object.freeze({
    d1: 0.32,       // Base pedestal height to shoulder (J2) axis
    L2: 0.42,       // Upper arm length (J2 to J3)
    L3: 0.38,       // Forearm length (J3 to wrist center J4/J5/J6)
    dTool: 0.14,    // Wrist center to TCP tip
    baseRadius: 0.11,
  }),
  joints: Object.freeze([
    Object.freeze({
      index: 0,
      name: 'J1_base_yaw',
      axis: 'Z',
      min: -2.9671, // -170 deg
      max: 2.9671,  // +170 deg
      maxVelocity: 2.2,     // rad/s
      maxAcceleration: 5.5, // rad/s^2
    }),
    Object.freeze({
      index: 1,
      name: 'J2_shoulder_pitch',
      axis: 'Y',
      min: -1.7453, // -100 deg
      max: 2.0944,  // +120 deg
      maxVelocity: 2.0,
      maxAcceleration: 5.0,
    }),
    Object.freeze({
      index: 2,
      name: 'J3_elbow_pitch',
      axis: 'Y',
      min: -2.2689, // -130 deg
      max: 2.0944,  // +120 deg
      maxVelocity: 2.4,
      maxAcceleration: 6.0,
    }),
    Object.freeze({
      index: 3,
      name: 'J4_forearm_roll',
      axis: 'X',
      min: -3.1416, // -180 deg
      max: 3.1416,  // +180 deg
      maxVelocity: 3.2,
      maxAcceleration: 8.0,
    }),
    Object.freeze({
      index: 4,
      name: 'J5_wrist_pitch',
      axis: 'Y',
      min: -2.0944, // -120 deg
      max: 2.0944,  // +120 deg
      maxVelocity: 3.2,
      maxAcceleration: 8.0,
    }),
    Object.freeze({
      index: 5,
      name: 'J6_flange_roll',
      axis: 'X',
      min: -3.1416, // -180 deg
      max: 3.1416,  // +180 deg
      maxVelocity: 4.0,
      maxAcceleration: 10.0,
    }),
  ]),
  homeJoints: Object.freeze([0, 0, 0, 0, Math.PI / 2, 0]),
  gripper: Object.freeze({
    openWidth: 0.11,           // m between jaws when open
    closedWidth: 0.02,         // m between jaws when closed without object
    graspRadiusXY: 0.032,      // max horizontal center offset to successfully grasp
    graspToleranceZ: 0.028,    // max vertical offset from object grasp center
    graspMinAlignmentCos: 0.94,// TCP +Z must point within ~20 deg of downward (-Z)
    actuationTime: 0.35,       // seconds to open or close
    bodyRadius: 0.034,         // collision radius for gripper housing/jaws
  }),
  linkRadii: Object.freeze({
    base: 0.085,
    upperArm: 0.046,
    forearm: 0.038,
    wrist: 0.032,
    gripper: 0.032,
  }),
  timing: Object.freeze({
    moveCommandOverhead: 0.15, // deterministic dispatch + settle latency per move command (s)
    maxSpeedScale: 1.0,
    minSpeedScale: 0.05,
    defaultSpeedScale: 0.7,
  }),
  workspace: Object.freeze({
    xMin: -0.75,
    xMax: 0.85,
    yMin: -0.80,
    yMax: 0.80,
    zMin: 0.0,
    zMax: 1.15,
  }),
});

/**
 * Validate a 6-element joint array against robot limits.
 * @param {number[]} joints
 * @returns {{ valid: boolean, violations: Array<{ joint: number, name: string, value: number, min: number, max: number }> }}
 */
export function validateJointLimits(joints) {
  if (!Array.isArray(joints) || joints.length !== ROBOT_MODEL.dof) {
    return {
      valid: false,
      violations: [
        {
          joint: -1,
          name: 'array_length',
          value: Array.isArray(joints) ? joints.length : NaN,
          min: ROBOT_MODEL.dof,
          max: ROBOT_MODEL.dof,
        },
      ],
    };
  }
  const violations = [];
  const eps = 1e-6;
  for (let i = 0; i < ROBOT_MODEL.dof; i++) {
    const val = joints[i];
    const spec = ROBOT_MODEL.joints[i];
    if (typeof val !== 'number' || !Number.isFinite(val)) {
      violations.push({ joint: i, name: spec.name, value: val, min: spec.min, max: spec.max });
    } else if (val < spec.min - eps || val > spec.max + eps) {
      violations.push({ joint: i, name: spec.name, value: val, min: spec.min, max: spec.max });
    }
  }
  return { valid: violations.length === 0, violations };
}

/**
 * Compute synchronized trapezoidal joint-space motion duration for a move from qA to qB.
 * Deterministic function of joint deltas, documented limits, and speedScale in (0, 1].
 *
 * @param {number[]} qA
 * @param {number[]} qB
 * @param {number} [speedScale=0.7]
 * @returns {number} duration in seconds (excluding command overhead)
 */
export function computeJointMoveDuration(qA, qB, speedScale = ROBOT_MODEL.timing.defaultSpeedScale) {
  let maxTime = 0;
  for (let i = 0; i < ROBOT_MODEL.dof; i++) {
    const dq = Math.abs(qB[i] - qA[i]);
    if (dq < 1e-9) continue;
    const vMax = ROBOT_MODEL.joints[i].maxVelocity * speedScale;
    const aMax = ROBOT_MODEL.joints[i].maxAcceleration * speedScale;
    const dAccel = (vMax * vMax) / aMax; // triangular threshold distance
    let t;
    if (dq <= dAccel) {
      // Triangular velocity profile
      t = 2 * Math.sqrt(dq / aMax);
    } else {
      // Trapezoidal velocity profile
      t = (dq / vMax) + (vMax / aMax);
    }
    if (t > maxTime) maxTime = t;
  }
  return maxTime;
}
