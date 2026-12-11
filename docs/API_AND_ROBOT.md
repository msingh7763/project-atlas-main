# Robot, Tools & Multi-Language Reference

Everything you need to control **ATLAS-6R** in one place — no robotics background required.

---

## 1. Plain-English Glossary

| Term | What It Means Simply |
|---|---|
| **World coordinates `[x, y, z]`** | Position in **meters** relative to the robot base on the table (`[0, 0, 0]`). **X** = forward, **Y** = left (`+`) / right (`-`), **Z** = height above the table (`z = 0` is the table). |
| **Gripper tip / TCP** | *Tool Center Point* — the `[x, y, z]` point right between the gripper fingers where it grabs an object. |
| **Horizontal angle (`yaw`)** | Rotation (in **radians**) around the vertical Z axis — like twisting a doorknob or turning left/right on a table. `0` = default orientation; `Math.PI / 2` = 90°. |
| **Arm stretch / Reach** | How far the arm can physically reach from its shoulder at `(0, 0, 0.32)`. Maximum wrist reach is **0.80 m**. Targets beyond this return `UNREACHABLE_POSE`. |
| **Joints (`[q1..q6]`)** | The 6 motor angles (in radians) of the robot arm. At home `[0, 0, 0, 0, π/2, 0]`, the gripper tip starts at `[0.38, 0, 0.60]` pointing straight down. |
| **IK / FK** | **IK** (*Inverse Kinematics*, `solveIK`): give it a target `[x, y, z]` and it calculates the 6 motor angles needed to reach it. **FK** (`computeFK`): the reverse (6 motor angles → 3D positions of every link and the gripper tip). |
| **Swept collision** | Whenever the robot moves from A to B, the simulator checks many intermediate points along the path — covering **every arm link, the gripper, and any carried box** — so nothing can pass through obstacles or the table. |

---

## 2. Key Numbers & Limits (`ATLAS-6R`)

- **Units:** meters (`m`), radians (`rad`), seconds (`s`).
- **Workspace box:** `X ∈ [-0.75, 0.85]`, `Y ∈ [-0.80, 0.80]`, `Z ∈ [0.00, 1.15]`.
- **Speed limit:** `speedScale` must be between `0.05` and `1.0` (default `0.7`). Going above `1.0` fails with `SPEED_LIMIT_EXCEEDED`.
- **Timing:** Every move command has `0.15 s` dispatch/settle overhead plus motion time governed by the slowest motor; opening or closing the gripper takes `0.35 s`.
- **Grasping (`closeGripper`):** Succeeds when the gripper tip points downward and is within **32 mm horizontally (`XY`)** and **28 mm vertically (`Z`)** of an object's center.
- **Releasing (`openGripper`):** Must be within **45 mm** above the platform/table surface (releasing higher triggers `UNSAFE_DROP_HEIGHT`).
- **Energy Module size:** `0.07 × 0.07 × 0.08 m` (height is `80 mm`, so its center sits `40 mm` above the platform surface).
- **Motor limits (rad) & max speeds (rad/s):**
  - `J1 (base turn)`: `[-2.967, 2.967]`, `2.2 rad/s`
  - `J2 (shoulder)`: `[-1.745, 2.094]`, `2.0 rad/s`
  - `J3 (elbow)`: `[-2.269, 2.094]`, `2.4 rad/s`
  - `J4 (forearm twist)`: `[-3.142, 3.142]`, `3.2 rad/s`
  - `J5 (wrist bend)`: `[-2.094, 2.094]`, `3.2 rad/s`
  - `J6 (gripper twist)`: `[-3.142, 3.142]`, `4.0 rad/s`

---

## 3. Functions You Can Call (`tools` in JS / `AtlasClient` in Python)

Every tool returns `{ ok: true, code: 'OK', data: ... }` on success, or `{ ok: false, code: '...', message: '...', details? }` on failure.

### Reading the World & Robot
| Function | What It Returns (`data`) |
|---|---|
| `scanEnvironment()` | `{ scenarioId, workspace, platforms, obstacles, objects, destination, sensorModel }` |
| `getObjectPose(objectId)` | `{ id, position: [x,y,z], yaw, size: [sx,sy,sz], held, uncertainty }` |
| `getRobotState()` | Current `joints`, `endEffectorPose`, `gripper`, `simTime`, `metrics`, `missionStatus` |
| `getJointPositions()` | Current 6 motor angles `[q1..q6]` |
| `getEndEffectorPose()` | Current gripper tip `{ position: [x,y,z], orientation, approachVector }` |
| `inspectGripper()` | `{ state: 'open'\|'closed', jawWidth, holdingObjectId, graspQuality, contactDetected }` |
| `getMissionStatus()` | `{ success, reason, criteria, placementError, metrics }` |
| `getExecutionLogs()` | Full list of every command executed and why any command failed |

### Planning Helpers (No Motion Executed)
| Function | What It Does |
|---|---|
| `solveIK(targetPose, { seedJoints? })` | Computes 6 motor angles for `targetPose = { position: [x,y,z], yaw? }`. Returns nearest valid branch `joints` plus `allSolutions` sorted closest to `seedJoints` (defaults to current joints). |
| `computeFK(joints)` | Returns 3D positions of all arm joints and the gripper tip for any 6 angles. |
| `checkCollision(config, { safetyMargin? })` | Tests if a single pose `[q1..q6]` **or** a movement segment `{ fromJoints, toJoints }` hits any obstacle, platform, table, or robot link (including any held object). Returns `{ colliding, contacts, minClearance }`. |
| `setPlannedPath([[x,y,z], ...])` | Optional: draws a dashed cyan preview line in the 3D dashboard. |

### Moving & Grasping
| Function | What It Does |
|---|---|
| `moveToPose(targetPose, { speedScale?, mode?: 'joint'\|'linear' })` | Solves IK and moves the gripper tip to `targetPose = { position: [x,y,z], yaw? }`. `'joint'` moves smoothly in motor space; `'linear'` moves the tip in a straight 3D line. Halts safely if a collision is detected. |
| `moveJoints(joints, { speedScale? })` | Moves directly to 6 target motor angles (collision-checked along the full path). |
| `closeGripper()` | Closes fingers (`0.35 s`) and grabs any object inside the grasp zone. |
| `openGripper()` | Opens fingers (`0.35 s`) and sets down any held object. |
| `resetSimulation({ seed? })` | Resets robot, objects, clock, and logs cleanly. |

### Common Error Codes
- `COLLISION_DETECTED` — Path hits an obstacle, table, platform, workspace wall, or the robot itself (`details.contacts` tells you which link hit which obstacle and where).
- `UNREACHABLE_POSE` — Target is too far (or too close) for the arm to stretch to.
- `JOINT_LIMIT_VIOLATION` — Motor angle is outside its allowed range.
- `SPEED_LIMIT_EXCEEDED` — `speedScale` is outside `[0.05, 1.0]`.
- `OBJECT_NOT_IN_RANGE` — Gripper closed when no object was within 32 mm XY / 28 mm Z.
- `GRIPPER_SLIP_FAULT` — Transient slip while grasping; inspect gripper, open jaws, and retry.
- `UNSAFE_DROP_HEIGHT` — Released object more than 45 mm above the surface.

---

## 4. Python, JavaScript, or Another Language (Equal Support)

Both **Python** and **JavaScript** are first-class citizens — the simulator engine and 3D viewer run on Node.js + Three.js, and your controller can be written in whichever language you are strongest in.

- **JavaScript (default config):** Keep `"mode": "js-module"` in `candidate/atlas.config.json` and edit `candidate/controller/missionController.js`.
- **Python (zero external packages):** Edit `candidate/atlas.config.json`:

```json
{
  "mode": "command",
  "command": "python candidate/controller/mission_controller.py",
  "timeoutMs": 15000
}
```
  - *Windows note:* If `python` is not recognized in your terminal, replace `"python ..."` with `"py ..."` in `candidate/atlas.config.json`.
  - Import `AtlasClient` from `sdk/python/atlas_client.py` (starter in `candidate/controller/mission_controller.py`; run `npm run diagnostic:py` to test). Method names are snake_case (`client.scan_environment()`, `client.move_to_pose(...)`, `client.check_collision(...)`, etc.).
- **Any other language (C++, Go, Rust, Java):** Set `"mode": "command"`. Your process receives `ATLAS_SIM_URL`, `ATLAS_SCENARIO`, and `ATLAS_SEED` as environment variables. Send `POST ${ATLAS_SIM_URL}/tool` with JSON:
  ```json
  { "tool": "moveToPose", "args": [{ "position": [0.46, -0.34, 0.24], "yaw": 0 }] }
  ```
  Print debug logs freely to stdout/stderr; exit with code `0` when done.
- **Exported 3D & Spec Assets (`assets/`):** `atlas-6r.json`, `atlas-6r.urdf`, and `atlas-6r.glb` are included if you want to inspect the robot in external tools.

---

## 5. Repository Map (What Matters vs. What to Leave Alone)

```text
project-atlas/
├── assessment/
│   ├── level-01/TASK.md          <-- Start here! (Pick-and-place, obstacles & faults)
│   ├── level-01/QUESTIONNAIRE.md <-- 4 brief questions after passing Level 1
│   ├── level-02/                 <-- Unlocks after passing Level 1 (Black Box & Efficiency)
│   ├── level-03/TASK.md          <-- Independent Level 3 CV task (open immediately, no validator)
│   └── results.json              <-- Auto-written by `npm run validate` for Levels 1–2 (commit this!)
├── candidate/                    <-- PUT ALL YOUR WORK HERE
│   ├── atlas.config.json         <-- Choose JS or Python/other command (Levels 1–2)
│   ├── controller/               <-- Your main ATLAS-6R controller code (JS or Python)
│   ├── strategies/               <-- Optional helper modules
│   ├── experiments/              <-- diagnostic_demo.{js,py}, custom scenarios, benchmark notes
│   ├── black-box/                <-- Level 2 persistent shift handover
│   ├── vision/                   <-- Level 3 independent live segmentation & localization pipeline
│   └── notes/                    <-- level-01-answers.md .. level-03-answers.md
├── scenarios/public/             <-- Scenario JSON files (baseline, obstacles, soak_test_fault; efficiency_corridor unlocks in L2)
├── docs/API_AND_ROBOT.md         <-- This reference file
├── assets/                       <-- Exported atlas-6r.{json,urdf,glb}
├── apps/dashboard/               <-- 3D Three.js viewer (`npm run dev`)
└── packages/                     <-- Protected simulator core (DO NOT modify)
```
