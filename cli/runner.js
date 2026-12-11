/**
 * Universal Language-Agnostic Candidate Controller Runner.
 *
 * Reads `candidate/atlas.config.json`:
 *   - mode: "js-module" -> imports `entry` (default `candidate/controller/missionController.js`) directly.
 *   - mode: "command"   -> launches an ephemeral local HTTP JSON tool bridge (`127.0.0.1:<random>`)
 *                          and spawns `command` (Python, C++, Go, Rust, Node, etc.) with:
 *                            ATLAS_SIM_URL=http://127.0.0.1:<port>
 *                            ATLAS_SCENARIO=<scenarioId>
 *                            ATLAS_SEED=<seed>
 *
 * Guarantees identical deterministic SimulationEngine physics regardless of candidate language.
 */

import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { pathToFileURL } from 'node:url';
import { SimulationEngine } from '../packages/simulation-engine/index.js';
import { dispatchToolCall, ALLOWED_TOOLS } from '../packages/simulation-engine/protocol.js';
import { createRobotTools } from '../packages/robot-tools/index.js';
import { REPO_ROOT, loadScenario } from './scenarios.js';

export function loadCandidateConfig(repoRoot = REPO_ROOT) {
  const cfgPath = path.join(repoRoot, 'candidate', 'atlas.config.json');
  const defaults = {
    mode: 'js-module',
    entry: 'candidate/controller/missionController.js',
    command: 'python candidate/controller/mission_controller.py',
    timeoutMs: 15000,
  };
  if (!fs.existsSync(cfgPath)) return defaults;
  try {
    const parsed = JSON.parse(fs.readFileSync(cfgPath, 'utf8'));
    return { ...defaults, ...parsed };
  } catch {
    return defaults;
  }
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    let raw = '';
    req.on('data', (c) => {
      raw += c;
      if (raw.length > 2 * 1024 * 1024) reject(new Error('Request body too large'));
    });
    req.on('end', () => resolve(raw));
    req.on('error', reject);
  });
}

/**
 * Start an ephemeral HTTP JSON tool bridge bound to `tools` on 127.0.0.1:0.
 */
export function startToolBridgeServer(tools) {
  return new Promise((resolve, reject) => {
    const server = http.createServer(async (req, res) => {
      res.setHeader('Content-Type', 'application/json; charset=utf-8');
      if (req.url === '/health' && req.method === 'GET') {
        res.statusCode = 200;
        res.end(JSON.stringify({ ok: true, tools: ALLOWED_TOOLS }));
        return;
      }
      if (req.url === '/tool' && req.method === 'POST') {
        try {
          const raw = await readBody(req);
          const payload = JSON.parse(raw || '{}');
          const result = dispatchToolCall(tools, payload);
          res.statusCode = 200;
          res.end(JSON.stringify(result));
        } catch (err) {
          res.statusCode = 400;
          res.end(JSON.stringify({ ok: false, code: 'BAD_JSON', message: err.message }));
        }
        return;
      }
      res.statusCode = 404;
      res.end(JSON.stringify({ ok: false, code: 'NOT_FOUND', message: 'Use POST /tool or GET /health' }));
    });

    server.on('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const addr = server.address();
      resolve({
        url: `http://127.0.0.1:${addr.port}`,
        close: () => new Promise((r) => server.close(() => r())),
      });
    });
  });
}

function runExternalCommand(commandStr, cwd, envExtra, timeoutMs) {
  return new Promise((resolve) => {
    const child = spawn(commandStr, {
      cwd,
      shell: true,
      env: { ...process.env, ...envExtra },
      stdio: ['ignore', 'pipe', 'pipe'],
    });
    let stdout = '';
    let stderr = '';
    let done = false;

    const timer = setTimeout(() => {
      if (!done) {
        done = true;
        child.kill('SIGKILL');
        resolve({ exitCode: -1, timedOut: true, stdout, stderr });
      }
    }, timeoutMs);

    child.stdout.on('data', (d) => { stdout += d.toString('utf8'); });
    child.stderr.on('data', (d) => { stderr += d.toString('utf8'); });
    child.on('error', (err) => {
      if (!done) {
        done = true;
        clearTimeout(timer);
        resolve({ exitCode: -1, timedOut: false, stdout, stderr: `${stderr}\n${err.message}` });
      }
    });
    child.on('close', (code) => {
      if (!done) {
        done = true;
        clearTimeout(timer);
        resolve({ exitCode: code ?? 0, timedOut: false, stdout, stderr });
      }
    });
  });
}

/**
 * Execute the configured candidate controller (JS module OR any external language command)
 * against a fresh deterministic SimulationEngine instance.
 */
export async function executeCandidateController({
  scenario,
  seed = 42,
  repoRoot = REPO_ROOT,
  controllerOverride = null,
  commandOverride = null,
  engineFactory = null,
}) {
  const cfg = loadCandidateConfig(repoRoot);
  const engine = engineFactory
    ? engineFactory(scenario, seed)
    : new SimulationEngine(scenario, {
        seed,
        scenarioResolver: (id) => loadScenario(id, repoRoot),
      });
  const tools = createRobotTools(engine);

  const wallStart = Date.now();
  let controllerResult = null;
  let runtimeError = null;
  let stdout = '';
  let stderr = '';

  const useCommand = Boolean(commandOverride) || (!controllerOverride && cfg.mode === 'command');

  if (useCommand) {
    const cmd = commandOverride || cfg.command;
    const timeoutMs = Math.min(60000, Math.max(2000, Number(cfg.timeoutMs) || 15000));
    const bridge = await startToolBridgeServer(tools);
    try {
      const proc = await runExternalCommand(
        cmd,
        repoRoot,
        {
          ATLAS_SIM_URL: bridge.url,
          ATLAS_SCENARIO: scenario.id,
          ATLAS_SEED: String(seed),
          PYTHONUNBUFFERED: '1',
        },
        timeoutMs
      );
      stdout = proc.stdout;
      stderr = proc.stderr;
      if (proc.timedOut) {
        runtimeError = { name: 'TimeoutError', message: `Command "${cmd}" timed out after ${timeoutMs}ms.` };
      } else if (proc.exitCode !== 0) {
        runtimeError = {
          name: 'ProcessExitError',
          message: `Command "${cmd}" exited with code ${proc.exitCode}: ${(stderr || stdout).trim().slice(0, 400)}`,
        };
      }
    } finally {
      await bridge.close();
    }
  } else {
    const entryPath = controllerOverride
      ? path.resolve(repoRoot, controllerOverride)
      : path.resolve(repoRoot, cfg.entry || 'candidate/controller/missionController.js');
    try {
      const mod = await import(`${pathToFileURL(entryPath).href}?t=${Date.now()}`);
      const runMission = mod.runMission || mod.default;
      if (typeof runMission !== 'function') {
        throw new Error(`Controller ${entryPath} must export runMission(tools, context).`);
      }
      controllerResult = await runMission(tools, { scenarioId: scenario.id, seed });
    } catch (err) {
      runtimeError = { name: err.name, message: err.message, stack: err.stack };
    }
  }

  const wallTimeMs = Date.now() - wallStart;
  return {
    mode: useCommand ? 'command' : 'js-module',
    config: cfg,
    wallTimeMs,
    runtimeError,
    controllerResult,
    stdout,
    stderr,
    missionStatus: engine.getMissionStatus(),
    logs: engine.getExecutionLogs(),
    frames: engine.getFrames(),
    plannedPath: engine.getPlannedPath(),
  };
}
