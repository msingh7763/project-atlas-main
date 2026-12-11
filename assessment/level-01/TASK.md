# LEVEL 1 — First Operation, Obstacles & Real-World Faults

**Time budget:** 60 minutes  
**Objective:** Build a fault-resilient mission controller for the **ATLAS-6R** 6-axis robot arm that picks up Energy Module **`EM-01`** from **Source Station A**, routes dynamically around varied 3D workspace obstacles, recovers from sensor uncertainty and transient gripper slips, and places it cleanly on **Processing Station B**.

---

## Problem Statement

The facility's robot arm is powered on and responds to low-level commands, but its mission controller is currently an empty starter stub. Using the provided sensing, kinematic, collision, motion, and gripper APIs, implement a single repeatable mission controller that reads object, destination, and obstacle poses dynamically from the environment and passes **all five** public scenarios in `scenarios/public/`:

1. **`baseline`** — Clean table pick-and-place between Source Station A and Processing Station B (verifies repeatable operation from a clean reset).
2. **`obstacle_barrier`** — A `0.42 m` tall wall directly between Station A and Station B that blocks direct low transfers.
3. **`obstacle_pillar_shifted`** — A `0.88 m` tall vertical cylinder (too tall to fly over) plus shifted stations and a rotated module.
4. **`obstacle_inner_block`** — An equipment rack close to the robot base (`x = 0.26, y = 0`) plus a mid-guard, blocking hardcoded inner pull-back detours.
5. **`soak_test_fault`** — Combines a `0.42 m` barrier, shifted Station B (`+40 mm Y`), **bounded sensor uncertainty** (`±10 mm` XY error on unheld object readings), and a **transient first-attempt gripper slip fault** (`GRIPPER_SLIP_FAULT`).

In addition, create **at least one custom obstacle scenario JSON** under `candidate/experiments/` and verify your controller passes it.

### Key Terms & APIs (Plain English)
Full reference in [`docs/API_AND_ROBOT.md`](../../docs/API_AND_ROBOT.md). Every tool returns `{ ok, code, data, message }`:
- **World coordinates `[x, y, z]` (meters):** Origin `[0, 0, 0]` is the robot base on the table (`z = 0`). `X` = forward, `Y` = left (`+`) / right (`-`), `Z` = height above the table. Home TCP starts at `[0.38, 0, 0.60]` pointing straight down.
- **Swept collision checking:** Moving from A to B checks intermediate steps for **every arm link, the gripper, AND the carried `0.07 × 0.07 × 0.08 m` box**.
- **Read world:** `scanEnvironment()`, `getObjectPose(id)`, `getRobotState()`, `inspectGripper()`, `getMissionStatus()`.
- **Plan without moving:** `solveIK(targetPose, { seedJoints })`, `computeFK(joints)`, `checkCollision({ fromJoints, toJoints })` — test candidate waypoints/segments freely without advancing the simulation clock.
- **Actuate:** `moveToPose({ position: [x, y, z], yaw }, { mode: 'joint' | 'linear', speedScale })`, `moveJoints(joints, { speedScale })`, `closeGripper()`, `openGripper()`.

### Where to Write Code (JavaScript, Python, or Other Languages)
- **Python:** Set `"mode": "command"` in [`candidate/atlas.config.json`](../../candidate/atlas.config.json) (use `"python ..."` or `"py ..."` on Windows) and edit [`candidate/controller/mission_controller.py`](../../candidate/controller/mission_controller.py) using [`sdk/python/atlas_client.py`](../../sdk/python/atlas_client.py).
- **JavaScript:** Keep default `"mode": "js-module"` in `candidate/atlas.config.json` and edit [`candidate/controller/missionController.js`](../../candidate/controller/missionController.js).
- **Other languages (C++/Go/Rust):** Use `"mode": "command"` and call `POST ${ATLAS_SIM_URL}/tool` (see [`docs/API_AND_ROBOT.md`](../../docs/API_AND_ROBOT.md)).

---

## Constraints

1. **Grasp envelope:** `EM-01` must be grasped inside the capture zone (**<= 32 mm XY**, **<= 28 mm Z** from module center, gripper pointing straight down).
2. **Safe release:** `EM-01` must be released (`openGripper()`) within **25 mm XY** of Processing Station B's center and within **45 mm** of the platform surface (higher triggers `UNSAFE_DROP_HEIGHT`).
3. **Zero violations:** Zero collisions (arm links, gripper, and carried box) and zero limit violations (joint limits, workspace bounds, `speedScale <= 1.0`).
4. **No hardcoding:** Read objects, destination, and `env.obstacles` dynamically — do not hardcode scenario coordinates or fixed waypoints (final evaluation tests unseen obstacle layouts and shifted stations).
5. **Fault & noise resilience:** Always check `closeGripper()` / `inspectGripper()`. On `GRIPPER_SLIP_FAULT`, call `openGripper()` and retry cleanly. Do not introduce extra XY bias under `±10 mm` bounded sensor noise.
6. **Deterministic repeatability:** Running `baseline` twice from a clean reset must produce identical passing metrics.
7. **Protected core:** Do **not** modify `packages/` or alter scenario files under `scenarios/public/`.

---

## Expected Outputs

1. **Working mission controller** inside `candidate/controller/` (and optional helper modules in `candidate/strategies/`) passing all 5 scenarios (`baseline`, `obstacle_barrier`, `obstacle_pillar_shifted`, `obstacle_inner_block`, `soak_test_fault`).
2. **Custom test scenario JSON** saved under `candidate/experiments/` (copy any file from `scenarios/public/` and invent a new obstacle layout) verified with `npm run sim`.
3. **Validated Level 1 pass record** saved in `assessment/results.json` by running `npm run validate -- --level 1` (this also unlocks `assessment/level-02/TASK.md`).
4. **Engineering answers** to [`QUESTIONNAIRE.md`](./QUESTIONNAIRE.md) saved in `candidate/notes/level-01-answers.md`.

### How to Run & Validate

```bash
npm run diagnostic                                          # 1-move JS example (or: npm run diagnostic:py)
npm run dev                                                 # 3D viewer at http://localhost:5173
npm run sim -- --scenario baseline --seed 42                # Test baseline
npm run sim -- --scenario obstacle_barrier --seed 42        # Test wall barrier
npm run sim -- --scenario obstacle_pillar_shifted --seed 42 # Test tall pillar + rotated module
npm run sim -- --scenario obstacle_inner_block --seed 42    # Test inner rack
npm run sim -- --scenario soak_test_fault --seed 77         # Test noise + gripper slip
npm run validate -- --level 1                               # Pass -> saves results.json & unlocks Level 2
```

Commit `candidate/` and `assessment/results.json`, push to your named branch (`git push -u origin <your-name>`), then open `assessment/level-02/TASK.md`.
