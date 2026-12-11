#!/usr/bin/env node
/**
 * PROJECT ATLAS — Language-Agnostic Headless Simulation Runner
 *
 * Supports JavaScript modules OR any external language (Python, C++, Go, Rust, etc.)
 * configured in `candidate/atlas.config.json`.
 *
 * Usage:
 *   npm run sim -- --scenario baseline --seed 42
 *   npm run sim -- --scenario baseline --seed 42 --json
 *   npm run sim -- --scenario baseline --command "python candidate/controller/mission_controller.py"
 */

import fs from 'node:fs';
import path from 'node:path';
import { REPO_ROOT, listScenarios, loadScenario, parseArgs } from './scenarios.js';
import { executeCandidateController } from './runner.js';

async function main() {
  const args = parseArgs(process.argv.slice(2));
  const scenarioArg = args.scenario || 'baseline';
  const seed = Number.isFinite(Number(args.seed)) ? Number(args.seed) : 42;
  const jsonOutput = Boolean(args.json);

  const scenario = loadScenario(scenarioArg);
  if (!scenario) {
    const available = listScenarios().map((s) => s.id).join(', ');
    const err = { ok: false, error: `Scenario "${scenarioArg}" not found. Available: ${available}` };
    if (jsonOutput) console.log(JSON.stringify(err, null, 2));
    else console.error(err.error);
    process.exit(1);
  }

  const run = await executeCandidateController({
    scenario,
    seed,
    repoRoot: REPO_ROOT,
    controllerOverride: args.controller || null,
    commandOverride: args.command || null,
  });

  const status = run.missionStatus;
  const report = {
    timestamp: new Date().toISOString(),
    scenarioId: scenario.id,
    scenarioName: scenario.name,
    seed,
    runnerMode: run.mode,
    wallTimeMs: run.wallTimeMs,
    runtimeError: run.runtimeError,
    missionStatus: status,
    controllerStdout: run.stdout ? run.stdout.trim() : '',
    controllerStderr: run.stderr ? run.stderr.trim() : '',
    logCount: run.logs.length,
    logs: run.logs,
  };

  // Automatically preserve execution history in logs/
  const logsDir = path.join(REPO_ROOT, 'logs');
  fs.mkdirSync(logsDir, { recursive: true });
  const stamp = new Date().toISOString().replace(/[:.]/g, '-');
  const logFile = path.join(logsDir, `sim_${scenario.id}_seed${seed}_${stamp}.json`);
  fs.writeFileSync(logFile, JSON.stringify(report, null, 2), 'utf8');

  if (jsonOutput) {
    console.log(JSON.stringify({ ...report, logFile: path.relative(REPO_ROOT, logFile) }, null, 2));
  } else {
    console.log(`\n=== PROJECT ATLAS Simulation Report ===`);
    console.log(`Scenario : ${scenario.id} (${scenario.name})`);
    console.log(`Runner   : ${run.mode} (${run.mode === 'command' ? (args.command || run.config.command) : (args.controller || run.config.entry)})`);
    console.log(`Seed     : ${seed}`);
    console.log(`Result   : ${status.success && !run.runtimeError ? 'PASS' : 'FAIL'} — ${run.runtimeError ? run.runtimeError.message : status.reason}`);
    console.log(`Metrics  : simTime=${status.metrics.simTime}s | pathLen=${status.metrics.endEffectorPathLength}m | jointMove=${status.metrics.totalJointMovement}rad | cmds=${status.metrics.commandCount} | collisions=${status.metrics.collisionCount} | violations=${status.metrics.constraintViolationCount}`);
    if (status.placementError) {
      console.log(`Placement: dXY=${(status.placementError.xy * 1000).toFixed(2)}mm (tol ${(status.placementError.toleranceXY * 1000).toFixed(1)}mm) | dZ=${(status.placementError.z * 1000).toFixed(2)}mm`);
    }
    console.log(`Criteria : ${Object.entries(status.criteria).map(([k, v]) => `${k}=${v ? 'OK' : 'NO'}`).join(' | ')}`);
    if (report.controllerStdout) {
      console.log(`Stdout   :\n${report.controllerStdout}`);
    }
    console.log(`Log File : ${path.relative(REPO_ROOT, logFile)}\n`);
  }

  process.exit(status.success && !run.runtimeError ? 0 : 1);
}

main();
