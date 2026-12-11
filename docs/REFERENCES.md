# Open-Source References, Architecture Trade-offs & Licensing

Before implementing PROJECT ATLAS, candidate open-source libraries for 3D robot visualization, URDF loading, 6-DOF inverse kinematics, collision detection, and browser/headless simulation were evaluated against the assessment's core requirements:

- Identical deterministic simulation behavior in browser and headless Node.js
- Zero GPU requirement for local or Linux VM execution
- Minimal setup time and dependency footprint
- Readable, self-contained codebase for junior engineers and AI coding agents

## Component Evaluation Matrix

| Category | Library / Reference | License | Decision | Rationale |
|---|---|---|---|---|
| **3D Visualisation** | [`three`](https://github.com/mrdoob/three.js) (Three.js) | MIT | **Selected** | Mature, lightweight WebGL/WebGPU-optional 3D renderer with `OrbitControls`. Used strictly inside `apps/dashboard/` so core simulation remains 100% renderer-independent. |
| **Frontend Dev / Bundler** | [`vite`](https://github.com/vitejs/vite) | MIT | **Selected** | Fast zero-config ESM bundler/dev server; executes the exact same ESM simulation modules in browser that Node runs headlessly. |
| **URDF Robot Loading** | [`gkjohnson/urdf-loaders`](https://github.com/gkjohnson/urdf-loaders) | Apache-2.0 (Caltech / NASA JPL) | **Evaluated, Not Selected** | Strong standard for Three.js URDF + STL/DAE visualization, but couples robot definitions to DOM XML parsers and external mesh files. Defining `ATLAS-6R` as a pure-JS/JSON kinematic + capsule specification ensures 100% geometric parity between Three.js rendering, FK/IK, and headless collision detection with zero mesh-loading overhead. |
| **6-DOF Inverse Kinematics** | [`glumb/kinematics`](https://github.com/glumb/kinematics) | MIT | **Evaluated, Not Selected** | Useful analytical 6-DOF reference, but legacy CommonJS without multi-branch nearest-to-seed ranking or full orientation/singularity reporting. Replaced with a verified closed-form analytical spherical-wrist IK solver (~250 LOC) returning all valid branches plus structured failure codes. |
| **Dynamics / Kinematics (WASM)** | [`pinocchio-js`](https://github.com/Mostafasaad1/pinocchio-js) | BSD-2-Clause | **Evaluated, Not Selected** | Production-grade rigid-body dynamics via WebAssembly, but unnecessary complexity and binary/WASM overhead for a kinematic/geometric pick-and-place assessment. |
| **Iterative IK Chains** | [`IK.ts`](https://github.com/goldst/IK.ts) / [`inverse-kinematics`](https://github.com/tmf-code/inverse-kinematics) | MIT | **Evaluated, Not Selected** | Heuristic FABRIK/iterative solvers are slower, approximate, and do not guarantee exact orientation + branch selection for industrial spherical-wrist arms. |
| **Spatial Mesh Collision** | [`three-mesh-bvh`](https://github.com/gkjohnson/three-mesh-bvh) | MIT | **Evaluated, Not Selected** | Excellent for static Three.js mesh ray/shapecasting, but depends on `three` `BufferGeometry`, breaking strict renderer independence in headless Node execution. |
| **Physics Engine (WASM)** | [`@dimforge/rapier3d`](https://github.com/dimforge/rapier) | Apache-2.0 | **Evaluated, Not Selected** | Full rigid-body physics engine in Rust/WASM; overkill for deterministic kinematic pick-and-place and introduces cross-platform WASM determinism/setup complexity. Replaced with exact analytical capsule/OBB/cylinder/plane collision detection with dense swept-path sampling. |
| **Test Runner & Crypto** | Node.js built-ins (`node:test`, `node:assert`, `node:crypto`) | MIT (Node.js) | **Selected** | Zero extra dev dependencies; built-in Ed25519 signature verification and AES-256-GCM sealing for evaluator-controlled level progression. |

## Licensing Obligations

All runtime and development dependencies bundled with PROJECT ATLAS are permissively licensed under the **MIT License**:

- **Three.js (`three`)** — MIT License (Copyright © Three.js authors). Retain license notice in distributed builds (`node_modules/three/LICENSE`).
- **Vite (`vite`)** — MIT License (Copyright © Evan You & Vite contributors). Dev/build dependency only.
- **Node.js** — MIT License (Runtime environment).

No copyleft (GPL/AGPL), proprietary, or paid third-party APIs are used anywhere in the candidate repository or private evaluator.
