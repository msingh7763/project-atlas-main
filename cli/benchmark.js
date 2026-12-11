#!/usr/bin/env node
/**
 * PROJECT ATLAS — Language-Agnostic Deterministic Benchmarking Tool
 *
 * Works with JavaScript modules OR any external language configured in `candidate/atlas.config.json`.
 *
 * Usage:
 *   npm run benchmark -- --scenario baseline --runs 5
 *   npm run benchmark -- --scenario baseline,obstacle_barrier --runs 3 --save-baseline
 *   npm run benchmark -- --scenario all --runs 3 --compare-baseline --json
 */

import fs from 'node:fs';
import path from 'node:path';
import { REPO_ROOT, listScenarios, loadScenario, parseArgs } from './scenarios.js';
import { executeCandidateController } from './runner.js';

const BASELINE_FILE = path.join(REPO_ROOT, 'candidate', 'experiments', 'baseline_metrics.json');

function mean(arr) {
  return arr.length ? arr.reduce((a, b) => a + b, 0) / arr.length : 0;
}

async function main() {
  const args = parseArgs(process.argv.slice(2));
  const scenarioArg = args.scenario || 'baseline';
  const runs = Math.max(1, Math.min(50, Number(args.runs) || 5));
  const startSeed = Number.isFinite(Number(args.seed)) ? Number(args.seed) : 100;
  const jsonOutput = Boolean(args.json);
  const saveBaseline = Boolean(args['save-baseline']);
  const compareBaseline = Boolean(args['compare-baseline']) || fs.existsSync(BASELINE_FILE);

  const scenarioIds = scenarioArg === 'all'
    ? listScenarios().map((s) => s.id)
    : scenarioArg.split(',').map((s) => s.trim()).filter(Boolean);

  const scenarios = [];
  for (const id of scenarioIds) {
    const sc = loadScenario(id);
    if (!sc) {
      console.error(`Scenario "${id}" not found.`);
      process.exit(1);
    }
    scenarios.push(sc);
  }

  const perScenario = {};
  const allRuns = [];

  for (const sc of scenarios) {
    const scRuns = [];
    for (let i = 0; i < runs; i++) {
      const seed = startSeed + i;
      const exec = await executeCandidateController({
        scenario: sc,
        seed,
        repoRoot: REPO_ROOT,
        controllerOverride: args.controller || null,
        commandOverride: args.command || null,
      });
      const status = exec.missionStatus;
      const row = {
        scenarioId: sc.id,
        seed,
        success: status.success && !exec.runtimeError,
        error: exec.runtimeError ? exec.runtimeError.message : null,
        simTime: status.metrics.simTime,
        totalJointMovement: status.metrics.totalJointMovement,
        endEffectorPathLength: status.metrics.endEffectorPathLength,
        commandCount: status.metrics.commandCount,
        collisionCount: status.metrics.collisionCount,
        constraintViolationCount: status.metrics.constraintViolationCount,
        placementErrorXY: status.placementError ? status.placementError.xy : null,
      };
      scRuns.push(row);
      allRuns.push(row);
    }

    const passed = scRuns.filter((r) => r.success);
    perScenario[sc.id] = {
      runs: scRuns.length,
      successes: passed.length,
      successRate: Number((passed.length / scRuns.length).toFixed(4)),
      avgSimTime: Number(mean(scRuns.map((r) => r.simTime)).toFixed(4)),
      avgJointMovement: Number(mean(scRuns.map((r) => r.totalJointMovement)).toFixed(4)),
      avgPathLength: Number(mean(scRuns.map((r) => r.endEffectorPathLength)).toFixed(4)),
      avgCommandCount: Number(mean(scRuns.map((r) => r.commandCount)).toFixed(2)),
      totalCollisions: scRuns.reduce((a, r) => a + r.collisionCount, 0),
      totalViolations: scRuns.reduce((a, r) => a + r.constraintViolationCount, 0),
      avgPlacementErrorXY: Number(mean(scRuns.map((r) => r.placementErrorXY ?? 0)).toFixed(5)),
    };
  }

  const aggregate = {
    totalRuns: allRuns.length,
    successes: allRuns.filter((r) => r.success).length,
    successRate: Number((allRuns.filter((r) => r.success).length / allRuns.length).toFixed(4)),
    avgSimTime: Number(mean(allRuns.map((r) => r.simTime)).toFixed(4)),
    avgJointMovement: Number(mean(allRuns.map((r) => r.totalJointMovement)).toFixed(4)),
    avgPathLength: Number(mean(allRuns.map((r) => r.endEffectorPathLength)).toFixed(4)),
    avgCommandCount: Number(mean(allRuns.map((r) => r.commandCount)).toFixed(2)),
    totalCollisions: allRuns.reduce((a, r) => a + r.collisionCount, 0),
    totalViolations: allRuns.reduce((a, r) => a + r.constraintViolationCount, 0),
  };

  let baselineComparison = null;
  if (saveBaseline) {
    const baselinePayload = {
      savedAt: new Date().toISOString(),
      scenarios: scenarioIds,
      runsPerScenario: runs,
      startSeed,
      aggregate,
      perScenario,
    };
    fs.mkdirSync(path.dirname(BASELINE_FILE), { recursive: true });
    fs.writeFileSync(BASELINE_FILE, JSON.stringify(baselinePayload, null, 2), 'utf8');
  } else if (compareBaseline && fs.existsSync(BASELINE_FILE)) {
    const base = JSON.parse(fs.readFileSync(BASELINE_FILE, 'utf8'));
    const pct = (cur, old) => (old > 0 ? Number((((old - cur) / old) * 100).toFixed(2)) : 0);
    baselineComparison = {
      baselineSavedAt: base.savedAt,
      simTimeImprovementPct: pct(aggregate.avgSimTime, base.aggregate.avgSimTime),
      jointMovementImprovementPct: pct(aggregate.avgJointMovement, base.aggregate.avgJointMovement),
      pathLengthImprovementPct: pct(aggregate.avgPathLength, base.aggregate.avgPathLength),
      commandCountImprovementPct: pct(aggregate.avgCommandCount, base.aggregate.avgCommandCount),
      baselineAggregate: base.aggregate,
    };
  }

  const summary = {
    timestamp: new Date().toISOString(),
    scenarios: scenarioIds,
    runsPerScenario: runs,
    startSeed,
    savedAsBaseline: saveBaseline,
    aggregate,
    perScenario,
    baselineComparison,
  };

  const logsDir = path.join(REPO_ROOT, 'logs');
  fs.mkdirSync(logsDir, { recursive: true });
  const stamp = new Date().toISOString().replace(/[:.]/g, '-');
  const logFile = path.join(logsDir, `benchmark_${stamp}.json`);
  fs.writeFileSync(logFile, JSON.stringify(summary, null, 2), 'utf8');

  if (jsonOutput) {
    console.log(JSON.stringify(summary, null, 2));
  } else {
    console.log(`\n=== PROJECT ATLAS Benchmark Summary ===`);
    console.log(`Scenarios : ${scenarioIds.join(', ')} (${runs} seeded runs each, startSeed=${startSeed})`);
    for (const [id, st] of Object.entries(perScenario)) {
      console.log(
        `  [${id}] pass=${st.successes}/${st.runs} (${(st.successRate * 100).toFixed(0)}%) | time=${st.avgSimTime}s | joint=${st.avgJointMovement}rad | path=${st.avgPathLength}m | cmds=${st.avgCommandCount} | collisions=${st.totalCollisions}`
      );
    }
    console.log(
      `Aggregate : pass=${aggregate.successes}/${aggregate.totalRuns} | avgTime=${aggregate.avgSimTime}s | avgJoint=${aggregate.avgJointMovement}rad | avgPath=${aggregate.avgPathLength}m | avgCmds=${aggregate.avgCommandCount}`
    );
    if (saveBaseline) {
      console.log(`Baseline  : SAVED to ${path.relative(REPO_ROOT, BASELINE_FILE)}`);
    } else if (baselineComparison) {
      console.log(
        `Vs Base   : time ${baselineComparison.simTimeImprovementPct >= 0 ? '+' : ''}${baselineComparison.simTimeImprovementPct}% | joint ${baselineComparison.jointMovementImprovementPct >= 0 ? '+' : ''}${baselineComparison.jointMovementImprovementPct}% | path ${baselineComparison.pathLengthImprovementPct >= 0 ? '+' : ''}${baselineComparison.pathLengthImprovementPct}% | cmds ${baselineComparison.commandCountImprovementPct >= 0 ? '+' : ''}${baselineComparison.commandCountImprovementPct}%`
      );
    }
    console.log(`Log File  : ${path.relative(REPO_ROOT, logFile)}\n`);
  }

  process.exit(aggregate.successRate === 1 ? 0 : 1);
}

main();
