# AGENTS.md — Quick Repo Map

- **Active Tasks (3 Levels, 180 min total)**:
  - **Level 1 (open)**: `assessment/level-01/TASK.md` — ATLAS-6R pick-and-place + 3D obstacles + sensor noise & gripper slip recovery (`baseline`, `obstacle_barrier`, `obstacle_pillar_shifted`, `obstacle_inner_block`, `soak_test_fault`)
  - **Level 2 (unlocks after L1)**: `assessment/level-02/TASK.md` — Shift Handover Black Box (`candidate/black-box/`) + Efficiency Optimization (`efficiency_corridor`)
  - **Level 3 (open, independent — no local validator)**: `assessment/level-03/TASK.md` — Live Prompt-Driven Object Segmentation & Localization (`candidate/vision/`)
- **Single API & Robot Reference (Levels 1–2)**: `docs/API_AND_ROBOT.md`
- **Candidate Code (edit here)**:
  - `candidate/atlas.config.json` — Equal support for JavaScript (`mode: "js-module"`) and Python / C++ / Go / Rust (`mode: "command"`). On Windows, use `py` if `python` is not on PATH.
  - `candidate/controller/`, `candidate/strategies/`, `candidate/experiments/`, `candidate/black-box/` (Level 2), `candidate/vision/` (Level 3 CV), `candidate/notes/`.
- **Protected Core**: Do not edit `packages/` (final grading runs against a separate canonical copy).
- **Commands**:
  - `npm run dev` (3D viewer on `:5173`)
  - `npm run diagnostic` / `npm run diagnostic:py`
  - `npm run sim -- --scenario baseline --seed 42 [--json]`
  - `npm run benchmark -- --scenario baseline --runs 5`
  - `npm run validate -- --level 1` / `--level 2` (saves pass to `assessment/results.json`; Level 1 unlocks Level 2; Level 3 is independent and requires no local validator)
  - `npm run test`
