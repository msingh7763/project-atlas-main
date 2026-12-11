/**
 * Scenario Discovery & Loading Utility (Node.js CLI & Dashboard Server).
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
export const REPO_ROOT = path.resolve(__dirname, '..');
export const PUBLIC_SCENARIOS_DIR = path.join(REPO_ROOT, 'scenarios', 'public');
export const CANDIDATE_SCENARIOS_DIR = path.join(REPO_ROOT, 'candidate', 'experiments');

/**
 * List all available public and candidate-created scenario JSON files.
 */
export function listScenarios(repoRoot = REPO_ROOT) {
  const dirs = [
    { dir: path.join(repoRoot, 'scenarios', 'public'), source: 'public' },
    { dir: path.join(repoRoot, 'candidate', 'experiments'), source: 'candidate' },
  ];
  const scenarios = [];
  for (const { dir, source } of dirs) {
    if (!fs.existsSync(dir)) continue;
    for (const file of fs.readdirSync(dir)) {
      if (!file.endsWith('.json')) continue;
      if (file === 'baseline_metrics.json') continue;
      const fullPath = path.join(dir, file);
      try {
        const parsed = JSON.parse(fs.readFileSync(fullPath, 'utf8'));
        if (parsed && parsed.id && Array.isArray(parsed.objects) && parsed.destination) {
          scenarios.push({
            id: parsed.id,
            name: parsed.name || parsed.id,
            level: parsed.level || 1,
            source,
            path: fullPath,
            scenario: parsed,
          });
        }
      } catch {
        // Ignore non-scenario JSON files
      }
    }
  }
  scenarios.sort((a, b) => (a.level - b.level) || a.id.localeCompare(b.id));
  return scenarios;
}

/**
 * Load a scenario by ID or explicit JSON file path.
 */
export function loadScenario(scenarioIdOrPath, repoRoot = REPO_ROOT) {
  if (!scenarioIdOrPath) return null;
  if (fs.existsSync(scenarioIdOrPath) && fs.statSync(scenarioIdOrPath).isFile()) {
    return JSON.parse(fs.readFileSync(scenarioIdOrPath, 'utf8'));
  }
  const all = listScenarios(repoRoot);
  const hit = all.find((s) => s.id === scenarioIdOrPath);
  return hit ? hit.scenario : null;
}

/**
 * Parse simple CLI arguments `--key value` and boolean `--flag`.
 */
export function parseArgs(argv) {
  const args = {};
  for (let i = 0; i < argv.length; i++) {
    const token = argv[i];
    if (token.startsWith('--')) {
      const key = token.slice(2);
      const next = argv[i + 1];
      if (next && !next.startsWith('--')) {
        args[key] = next;
        i++;
      } else {
        args[key] = true;
      }
    }
  }
  return args;
}
