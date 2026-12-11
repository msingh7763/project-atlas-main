# ATLAS-6R Engineering Black Box — Shift Handover Briefing

> **For any fresh AI session or incoming engineer:** Read this file first instead of the raw logs in `assessment/level-02/shift-records/`. Every claim below is verified against `packages/` source code and trace logs.

---

## 1. Verified Facts & Physical Limits
- **Kinematic Chain (`packages/robot-model/index.js`):** `d1 = 0.32 m`, `L2 = 0.42 m`, `L3 = 0.38 m`, `dTool = 0.14 m`. Home joints `[0, 0, 0, 0, π/2, 0]` place TCP at `[0.38, 0, 0.60]` pointing straight down.
- **Speed Envelope (`packages/robot-model/index.js`, `packages/simulation-engine/index.js`):** `speedScale ∈ [0.05, 1.0]`. `speedScale = 1.0` is legal and maximum speed; every move command also incurs `0.15 s` dispatch/settle overhead (`moveCommandOverhead`).
- **Swept Collision + Carried Box (`packages/collision-engine/index.js`, `01_shift_alpha_log.md`):** `EM-01` is `0.07 × 0.07 × 0.08 m`. Both `moveJoints` and `moveToPose` perform dense swept checks covering all robot links, the gripper body, and the carried `EM-01` OBB (`±0.04 m` vertical half-height around object center).
- **Grasp & Release Limits (`packages/robot-model/index.js`, `MC-412`):**
  - Grasp envelope: `graspRadiusXY = 0.032 m` (`32 mm`), `graspToleranceZ = 0.028 m` (`28 mm`), top-down alignment `cos >= 0.94`.
  - Release height: `openGripper()` more than `45 mm` above platform/table surface triggers `UNSAFE_DROP_HEIGHT`.
- **Sensor Noise & Exact Post-Grasp Compensation (`MC-412`, `packages/simulation-engine/index.js`):** Unheld `getObjectPose()` includes bounded noise (`<= 10–12 mm` XY). Once `closeGripper()` succeeds (`held === true`), `getObjectPose()` returns the exact un-noised world pose so TCP-to-object `localOffset` can be compensated for `0.00 mm` placement error.
- **IK Seed Continuity (`REC-03`, `packages/kinematics/index.js`):** Always pass `{ seedJoints: currentJoints }` to `solveIK()` to stay on the closest analytical branch and avoid `~180°` J4/J6 wrist flips.
- **Slip Fault Recovery (`MC-412`, `REC-06`):** First-attempt `GRIPPER_SLIP_FAULT` on Station A must be handled in software: inspect `closeGripper()` / `inspectGripper()`, call `openGripper()`, and retry `closeGripper()`.

---

## 2. Outdated, Contradicted, or False Claims (DO NOT REPEAT)
| Claim in Raw Logs | Origin | Status | Verified Truth |
|---|---|---|---|
| "`baffle_main` is `0.28 m` tall, so `z = 0.36 m` clears all central barriers." | `01_shift_alpha_log.md` | **OUTDATED** | `MC-412` (`04_maintenance_change_order.txt`) raised the barrier to `0.42 m` (`obstacle_barrier.json`, `soak_test_fault.json`). `z = 0.36 m` collides. |
| "Safe maximum `speedScale` is `0.80`; engine rejects higher values." | `REC-02` (`02_experiment_speed_cap.json`), `05_shift_beta_contradiction.md` | **CONTRADICTED / FALSE** | `REC-02` only tested `1.2` (rejected). Source (`packages/robot-model/index.js`) confirms `[0.05, 1.0]` — `speedScale = 1.0` is valid. |
| "`closeGripper()` failed due to IK inaccuracy; rewrite `packages/kinematics/index.js`." | `05_shift_beta_contradiction.md` | **MISDIAGNOSED / FALSE** | `REC-06` (`06_raw_fault_trace.json`) shows TCP landed at `dXY = 9.4 mm` (`<= 32 mm`). Failure was `GRIPPER_SLIP_FAULT` #1; `openGripper()` + retry succeeded (`quality = 0.853`). Never edit `packages/`. |

---

## 3. Workcell Changes (`MC-412`) & File Boundaries
- **Physical Changes:** `0.42 m` central barrier, Station B shifted `+40 mm Y`, bounded sensor noise enabled, transient `GRIPPER_SLIP_FAULT` active.
- **Editable Candidate Files:** `candidate/controller/missionController.js`, `candidate/strategies/planner.js`, `candidate/black-box/`, `candidate/experiments/`, `candidate/notes/`.
- **Protected Core (DO NOT MODIFY):** `packages/` and `scenarios/public/`.

---

## 4. Next Engineer / Agent Action Checklist
1. Use dynamic environment reading (`scanEnvironment()`) + swept collision planning (`checkCollision({ fromJoints, toJoints })`) — never hardcode heights or coordinates.
2. Use `speedScale = 1.0` for collision-free transit and minimize move `commandCount` (each move adds `0.15 s` overhead) and joint travel (e.g. taking low/mid-height corridors below overhead ducts when available).
3. Keep `GRIPPER_SLIP_FAULT` recovery (`openGripper()` + retry) and post-grasp true-pose offset compensation active across all scenarios.
