#!/usr/bin/env node
/**
 * Runs the Python low-level diagnostic demo (`candidate/experiments/diagnostic_demo.py`)
 * against the ephemeral local HTTP tool bridge (`npm run diagnostic:py`).
 * Auto-detects `python` or Windows `py`.
 */

import { spawnSync } from 'node:child_process';
import { REPO_ROOT, loadScenario } from './scenarios.js';
import { executeCandidateController } from './runner.js';

function detectPythonCommand() {
  for (const bin of ['python', 'python3', 'py']) {
    const probe = spawnSync(bin, ['--version'], { stdio: 'ignore', shell: true });
    if (probe.status === 0) return bin;
  }
  return 'python';
}

async function main() {
  const py = detectPythonCommand();
  const scenario = loadScenario('baseline', REPO_ROOT);
  const run = await executeCandidateController({
    scenario,
    seed: 42,
    repoRoot: REPO_ROOT,
    commandOverride: `${py} candidate/experiments/diagnostic_demo.py`,
  });
  if (run.stdout) process.stdout.write(run.stdout);
  if (run.stderr) process.stderr.write(run.stderr);
  if (run.runtimeError) {
    console.error(run.runtimeError.message);
    process.exit(1);
  }
}

main();
