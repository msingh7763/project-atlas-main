/**
 * Browser-safe canonical handover baseline data (synced with candidate/black-box/handover.json).
 */
export const DEFAULT_HANDOVER_DATA = {
  schemaVersion: '1.0.0',
  project: 'PROJECT ATLAS — ATLAS-6R Cell 04',
  updatedAt: '2026-12-11T05:52:00Z',
  purpose:
    'Persistent shift-handover Black Box separating verified ground truth from outdated, contradicted, or misdiagnosed claims in assessment/level-02/shift-records/.',
  verifiedFacts: [
    {
      id: 'VF-01',
      topic: 'Kinematic Dimensions & Tool Offset',
      statement:
        'ATLAS-6R dimensions are d1=0.32m, L2=0.42m, L3=0.38m, dTool=0.14m (wrist center to TCP). Home joints [0, 0, 0, 0, pi/2, 0] place TCP at [0.38, 0, 0.60] pointing straight down.',
      citations: ['01_shift_alpha_log.md', 'packages/robot-model/index.js'],
    },
    {
      id: 'VF-02',
      topic: 'Speed Scale Envelope',
      statement:
        'Valid speedScale range is [0.05, 1.0]. speedScale = 1.0 is legal and maximum throughput; only values outside [0.05, 1.0] trigger SPEED_LIMIT_EXCEEDED.',
      citations: ['packages/robot-model/index.js', 'packages/simulation-engine/index.js', 'REC-02'],
    },
    {
      id: 'VF-03',
      topic: 'Carried Object Collision & Clearance',
      statement:
        'EM-01 has size [0.07, 0.07, 0.08] m. Swept collision checks robot link capsules, gripper body, AND the carried EM-01 OBB (extending 0.04 m below TCP center). Upgrading baffle_main to 0.42 m means TCP must clear >= 0.46 m plus safety margin to pass overhead.',
      citations: ['01_shift_alpha_log.md', 'MC-412', 'packages/collision-engine/index.js'],
    },
    {
      id: 'VF-04',
      topic: 'Grasp Envelope, Sensor Noise & Post-Grasp Compensation',
      statement:
        'graspRadiusXY = 0.032 m (32 mm), graspToleranceZ = 0.028 m (28 mm). Bounded sensor noise (<= 10-12 mm) fits inside graspRadiusXY when controller adds no extra XY bias and aligns yaw. Once grasped (held=true), getObjectPose() returns exact un-noised world pose, enabling zero-error placement compensation.',
      citations: ['MC-412', 'REC-06', 'packages/robot-model/index.js', 'packages/simulation-engine/index.js'],
    },
    {
      id: 'VF-05',
      topic: 'Safe Release Height',
      statement:
        'Releasing EM-01 more than 45 mm (0.045 m) above the supporting surface triggers UNSAFE_DROP_HEIGHT.',
      citations: ['01_shift_alpha_log.md', 'packages/simulation-engine/index.js'],
    },
    {
      id: 'VF-06',
      topic: 'IK Seed Continuity',
      statement:
        'Always pass { seedJoints: currentJoints } to solveIK() so analytical branch selection minimizes jointSpaceDistance and avoids ~180 deg J4/J6 wrist flips.',
      citations: ['REC-03', 'packages/kinematics/index.js'],
    },
    {
      id: 'VF-07',
      topic: 'Transient Gripper Slip Fault Recovery',
      statement:
        'Station A can inject GRIPPER_SLIP_FAULT on attempt #1 even when TCP accuracy is high (e.g., dXY=9.4mm). Controller must inspect closeGripper() / inspectGripper(), call openGripper(), and retry closeGripper().',
      citations: ['MC-412', 'REC-06', '06_raw_fault_trace.json', 'packages/simulation-engine/index.js'],
    },
    {
      id: 'VF-08',
      topic: 'Protected Core Boundary',
      statement:
        'Do NOT edit packages/ or scenarios/public/. All controller, planner, and handover logic must live inside candidate/.',
      citations: ['README.md', 'assessment/level-02/TASK.md'],
    },
  ],
  outdatedOrContradictedClaims: [
    {
      id: 'OC-01',
      status: 'OUTDATED',
      claim: 'baffle_main top height is 0.28 m, so lifting TCP to z = 0.36 m always clears central barriers.',
      origin: '01_shift_alpha_log.md (Engineer R. Patel)',
      actualTruth:
        'Central partition was upgraded to 0.42 m tall under MC-412 (04_maintenance_change_order.txt; scenarios/public/obstacle_barrier.json, soak_test_fault.json). TCP z = 0.36 m collides with both the barrier and carried EM-01.',
      citations: ['MC-412', '04_maintenance_change_order.txt', '01_shift_alpha_log.md'],
    },
    {
      id: 'OC-02',
      status: 'CONTRADICTED',
      claim: 'Safe maximum speedScale is 0.80; exceeding 0.80 is rejected by the engine.',
      origin: '02_experiment_speed_cap.json (REC-02) and 05_shift_beta_contradiction.md (Engineer M. Chen)',
      actualTruth:
        'REC-02 only tested speedScale=1.2 (which failed). Error message and ROBOT_MODEL.timing.maxSpeedScale prove valid range is [0.05, 1.0]. speedScale = 1.0 is completely valid.',
      citations: ['REC-02', '02_experiment_speed_cap.json', '05_shift_beta_contradiction.md', 'packages/robot-model/index.js'],
    },
    {
      id: 'OC-03',
      status: 'MISDIAGNOSED_FALSE',
      claim:
        'closeGripper() failure on Station A was caused by IK inaccuracy or out-of-range grasp, requiring a rewrite of packages/kinematics/index.js.',
      origin: '05_shift_beta_contradiction.md (Engineer M. Chen)',
      actualTruth:
        '06_raw_fault_trace.json (REC-06) proves IK placed TCP at dXY=9.4mm (well inside 32mm graspRadiusXY). The error was transient GRIPPER_SLIP_FAULT on attempt #1; openGripper() + retry closeGripper() succeeded with quality 0.853. packages/kinematics/index.js must NOT be modified.',
      citations: ['REC-06', '06_raw_fault_trace.json', '05_shift_beta_contradiction.md', 'MC-412'],
    },
  ],
  workcellChanges: [
    {
      changeOrder: 'MC-412',
      summary:
        'Central barrier raised from 0.28 m to 0.42 m; Processing Station B shifted +40 mm in +Y; bounded sensor noise (<= 10-12 mm) active; intermittent first-attempt GRIPPER_SLIP_FAULT active pending gripper hardware swap.',
      citations: ['04_maintenance_change_order.txt', 'MC-412'],
    },
  ],
  keyFiles: {
    editHere: [
      'candidate/controller/missionController.js',
      'candidate/strategies/planner.js',
      'candidate/black-box/',
      'candidate/experiments/',
      'candidate/notes/',
    ],
    doNotModify: [
      'packages/robot-model/index.js',
      'packages/kinematics/index.js',
      'packages/collision-engine/index.js',
      'packages/simulation-engine/index.js',
      'scenarios/public/',
    ],
  },
  nextActions: [
    'Keep speedScale <= 1.0 (use 1.0 for transit where collision-free) instead of the false 0.80 cap.',
    'Route dynamically around/through obstacles using scanEnvironment() + checkCollision({ fromJoints, toJoints }) (never hardcode z=0.36m or fixed waypoints).',
    'Minimize commandCount (each move adds 0.15s overhead) and joint travel by selecting minimum-cost collision-free corridors and shortcutting waypoints.',
    'Preserve closeGripper() -> GRIPPER_SLIP_FAULT -> openGripper() -> retry loop and post-grasp true-pose offset compensation.',
  ],
  customEntries: [],
};
