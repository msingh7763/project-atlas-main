/**
 * PROJECT ATLAS — Persistent Engineering Black Box Store (Level 2)
 *
 * Isomorphic ES module:
 *   - In Node.js (CLI / validator): reads and persists directly to `candidate/black-box/handover.json`
 *     via lazy dynamic `node:fs` imports.
 *   - In Browser (Three.js dashboard): zero Node built-ins; reads/writes via `/api/black-box`
 *     with canonical fallback from `./handoverData.js`.
 */

import { DEFAULT_HANDOVER_DATA } from './handoverData.js';

export const BLACK_BOX_STATUS = {
  implemented: true,
  storagePath: 'candidate/black-box/handover.json',
  briefingPath: 'candidate/black-box/handover.md',
  message: 'Persistent Level 2 Black Box handover active.',
};

const isNodeRuntime =
  typeof process !== 'undefined' &&
  Boolean(process.versions && process.versions.node) &&
  typeof window === 'undefined';

async function getNodePaths() {
  const fsMod = 'node:fs';
  const pathMod = 'node:path';
  const urlMod = 'node:url';
  const [fs, path, { fileURLToPath }] = await Promise.all([
    import(/* @vite-ignore */ fsMod),
    import(/* @vite-ignore */ pathMod),
    import(/* @vite-ignore */ urlMod),
  ]);
  const dir = path.dirname(fileURLToPath(import.meta.url));
  return {
    fs: fs.default || fs,
    jsonPath: path.join(dir, 'handover.json'),
    mdPath: path.join(dir, 'handover.md'),
  };
}

async function readStore() {
  if (isNodeRuntime) {
    const { fs, jsonPath } = await getNodePaths();
    if (!fs.existsSync(jsonPath)) {
      return structuredClone(DEFAULT_HANDOVER_DATA);
    }
    return JSON.parse(fs.readFileSync(jsonPath, 'utf8'));
  }

  // Browser runtime: merge any saved /api/black-box entries with canonical handover
  try {
    const resp = await fetch('/api/black-box');
    const json = await resp.json();
    if (json.ok && json.data && Array.isArray(json.data.verifiedFacts)) {
      return json.data;
    }
    if (json.ok && json.data && Array.isArray(json.data.customEntries)) {
      return { ...DEFAULT_HANDOVER_DATA, customEntries: json.data.customEntries };
    }
  } catch {
    // Fallback to embedded canonical handover
  }
  return structuredClone(DEFAULT_HANDOVER_DATA);
}

async function writeStore(data) {
  data.updatedAt = new Date().toISOString();
  if (isNodeRuntime) {
    const { fs, jsonPath } = await getNodePaths();
    fs.writeFileSync(jsonPath, `${JSON.stringify(data, null, 2)}\n`, 'utf8');
    return;
  }
  await fetch('/api/black-box', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(data),
  });
}

function normalizeEntries(store) {
  const entries = [];
  for (const vf of store.verifiedFacts || []) {
    entries.push({ category: 'verified_fact', ...vf });
  }
  for (const oc of store.outdatedOrContradictedClaims || []) {
    entries.push({ category: 'outdated_or_contradicted', ...oc });
  }
  for (const wc of store.workcellChanges || []) {
    entries.push({ category: 'workcell_change', id: wc.changeOrder, ...wc });
  }
  for (const ce of store.customEntries || []) {
    entries.push({ category: ce.category || 'custom', ...ce });
  }
  return entries;
}

/**
 * Save a contextual engineering record persistently.
 * @param {object} entry
 */
export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object') {
    return { ok: false, implemented: true, message: 'Entry must be a non-null object.' };
  }
  const store = await readStore();
  if (!Array.isArray(store.customEntries)) store.customEntries = [];
  const record = {
    id: entry.id || `CUSTOM-${store.customEntries.length + 1}`,
    savedAt: new Date().toISOString(),
    ...entry,
  };
  store.customEntries.push(record);
  await writeStore(store);
  return { ok: true, implemented: true, entry: record };
}

/**
 * List all stored engineering context entries.
 */
export async function listEntries() {
  const store = await readStore();
  const entries = normalizeEntries(store);
  return {
    ok: true,
    implemented: true,
    count: entries.length,
    entries,
  };
}

/**
 * Query relevant context entries by keyword, category, status, or citation.
 * @param {{ q?: string, category?: string, status?: string }} [query]
 */
export async function queryEntries(query = {}) {
  const store = await readStore();
  let entries = normalizeEntries(store);

  if (query.category) {
    entries = entries.filter((e) => e.category === query.category);
  }
  if (query.status) {
    const s = String(query.status).toLowerCase();
    entries = entries.filter((e) => String(e.status || '').toLowerCase().includes(s));
  }
  if (query.q) {
    const q = String(query.q).toLowerCase();
    entries = entries.filter((e) => JSON.stringify(e).toLowerCase().includes(q));
  }

  return {
    ok: true,
    implemented: true,
    count: entries.length,
    entries,
  };
}

/**
 * Generate a concise shift-handover summary for a fresh engineering / AI agent session.
 */
export async function exportHandover() {
  const store = await readStore();
  let markdown = null;
  if (isNodeRuntime) {
    const { fs, mdPath } = await getNodePaths();
    if (fs.existsSync(mdPath)) {
      markdown = fs.readFileSync(mdPath, 'utf8');
    }
  }
  return {
    ok: true,
    implemented: true,
    project: store.project,
    updatedAt: store.updatedAt,
    verifiedFactsCount: (store.verifiedFacts || []).length,
    outdatedOrContradictedCount: (store.outdatedOrContradictedClaims || []).length,
    summary: {
      verifiedFacts: store.verifiedFacts || [],
      outdatedOrContradictedClaims: store.outdatedOrContradictedClaims || [],
      workcellChanges: store.workcellChanges || [],
      keyFiles: store.keyFiles || {},
      nextActions: store.nextActions || [],
    },
    ...(markdown ? { markdownBriefing: markdown } : {}),
  };
}
