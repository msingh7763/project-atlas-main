/**
 * PROJECT ATLAS — Level Progression, Local Results Persistence & Packed Unsealing
 *
 * 3-Level 180-Minute Assessment Structure:
 *   - Level 1 (60 min): First Operation, Obstacles & Real-World Faults (ATLAS-6R)
 *   - Level 2 (55 min): The Black Box (Shift Handover) & Efficiency Challenge (ATLAS-6R)
 *   - Level 3 (55 min): Live Prompt-Driven Object Segmentation & Localization (Independent CV Task — no local validator)
 *   - Final Demo (10 min)
 */

import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
export const REPO_ROOT = path.resolve(__dirname, '..');
export const ASSESSMENT_DIR = __dirname;
export const PUBLIC_KEY_PATH = path.join(ASSESSMENT_DIR, 'public-key.pem');
export const UNLOCKS_PATH = path.join(ASSESSMENT_DIR, '.atlas-unlocks.json');
export const RESULTS_PATH = path.join(ASSESSMENT_DIR, 'results.json');
export const MAX_LEVEL = 3;
export const VALIDATED_MAX_LEVEL = 2;

export const LEVEL_METADATA = [
  {
    level: 1,
    slug: 'level-01',
    title: 'Pick-and-Place, Obstacles & Faults',
    timeMinutes: 60,
    independent: false,
    requiresValidator: true,
    objective: 'Build a repeatable ATLAS-6R mission controller that routes dynamically around 3D obstacles and recovers from bounded sensor noise + gripper slip faults.',
    criteria: [
      'Succeed deterministically on baseline (identical metrics across clean resets)',
      'Succeed on obstacle_barrier, obstacle_pillar_shifted, obstacle_inner_block, and soak_test_fault',
      'Zero collisions (links, gripper, and carried box) and zero limit violations',
      'Recover cleanly from GRIPPER_SLIP_FAULT under bounded sensor noise and add a custom scenario under candidate/experiments/',
    ],
  },
  {
    level: 2,
    slug: 'level-02',
    title: 'The Black Box & Efficiency',
    timeMinutes: 55,
    independent: false,
    requiresValidator: true,
    objective: 'Build a persistent shift handover from 7 messy logs and measurably optimize controller performance without breaking safety.',
    criteria: [
      '100% pass rate across all 6 scenarios including efficiency_corridor and soak_test_fault',
      'Saved Level 1 baseline with measured efficiency comparison and trade-off notes',
      'Persistent Black Box under candidate/black-box/ separating verified facts from outdated/false claims with citations',
    ],
  },
  {
    level: 3,
    slug: 'level-03',
    title: 'Live Prompt-Driven Segmentation (CV)',
    timeMinutes: 55,
    independent: true,
    requiresValidator: false,
    objective: 'Independent task (no local validator): build a high-FPS plain-English video/frame segmentation and spatial localization pipeline under candidate/vision/.',
    criteria: [
      'Supports both live frame-by-frame streams and complete video files through one core API',
      'Decouples slow VLM/LLM grounding (env-var API adapter + offline test mode) from >= 15 FPS CPU mask tracking',
      'Computes cleaned mask centroid, bounding box, orientation angle, area, and LOST/REACQUIRING/TRACKING status',
    ],
  },
];

export function deriveLocalPackKey(level) {
  return crypto
    .createHash('sha256')
    .update(`PROJECT-ATLAS::LOCAL-PACK-V1::LEVEL-${level}`)
    .digest('hex');
}

export function serializeReceiptPayload(payload) {
  return JSON.stringify({
    candidateId: payload.candidateId || 'local',
    passedLevel: payload.passedLevel,
    unlockedLevel: payload.unlockedLevel,
    issuedAt: payload.issuedAt,
    evaluatorVersion: payload.evaluatorVersion || '1.0.0',
    digest: payload.digest || '',
  });
}

export function verifyUnlockReceipt(receipt, publicKeyPem = null) {
  if (!receipt || !receipt.payload || !receipt.signature) {
    return { valid: false, reason: 'Missing receipt payload or signature.' };
  }
  const pem = publicKeyPem || (fs.existsSync(PUBLIC_KEY_PATH) ? fs.readFileSync(PUBLIC_KEY_PATH, 'utf8') : null);
  if (!pem) {
    return { valid: false, reason: 'Evaluator public key (assessment/public-key.pem) not found.' };
  }
  try {
    const data = Buffer.from(serializeReceiptPayload(receipt.payload), 'utf8');
    const sig = Buffer.from(receipt.signature, 'base64');
    const ok = crypto.verify(null, data, pem, sig);
    return ok ? { valid: true } : { valid: false, reason: 'Invalid Ed25519 signature.' };
  } catch (err) {
    return { valid: false, reason: `Signature verification error: ${err.message}` };
  }
}

export function readResultsFile(repoRoot = REPO_ROOT) {
  const resultsPath = path.join(repoRoot, 'assessment', 'results.json');
  if (!fs.existsSync(resultsPath)) {
    return { schemaVersion: 2, levels: {} };
  }
  try {
    const parsed = JSON.parse(fs.readFileSync(resultsPath, 'utf8'));
    return { schemaVersion: 2, levels: {}, ...parsed };
  } catch {
    return { schemaVersion: 2, levels: {} };
  }
}

export function saveLocalLevelResult(level, record, repoRoot = REPO_ROOT) {
  const resultsPath = path.join(repoRoot, 'assessment', 'results.json');
  const store = readResultsFile(repoRoot);
  store.updatedAt = new Date().toISOString();
  store.levels[String(level)] = record;
  fs.mkdirSync(path.dirname(resultsPath), { recursive: true });
  fs.writeFileSync(resultsPath, JSON.stringify(store, null, 2), 'utf8');
  return store;
}

export function getProgressState(repoRoot = REPO_ROOT) {
  const assessmentDir = path.join(repoRoot, 'assessment');
  const pubKeyPath = path.join(assessmentDir, 'public-key.pem');
  const unlocksPath = path.join(assessmentDir, '.atlas-unlocks.json');
  const pem = fs.existsSync(pubKeyPath) ? fs.readFileSync(pubKeyPath, 'utf8') : null;

  const completedLevels = new Set();
  const overriddenLevels = new Set();
  const unlockedLevels = new Set([1, 3]);
  const verifiedReceipts = [];
  const rejectedReceipts = [];

  const localResults = readResultsFile(repoRoot);
  for (const [lvlStr, rec] of Object.entries(localResults.levels || {})) {
    const lvl = Number(lvlStr);
    if (!Number.isInteger(lvl) || lvl < 1 || lvl > MAX_LEVEL) continue;
    if (rec?.status === 'passed') {
      completedLevels.add(lvl);
      if (lvl < VALIDATED_MAX_LEVEL) unlockedLevels.add(lvl + 1);
    } else if (rec?.status === 'override') {
      completedLevels.add(lvl);
      overriddenLevels.add(lvl);
      if (lvl < VALIDATED_MAX_LEVEL) unlockedLevels.add(lvl + 1);
    }
  }

  if (fs.existsSync(unlocksPath)) {
    try {
      const raw = JSON.parse(fs.readFileSync(unlocksPath, 'utf8'));
      const receipts = Array.isArray(raw.receipts) ? raw.receipts : [];
      for (const r of receipts) {
        const check = verifyUnlockReceipt(r, pem);
        if (check.valid) {
          verifiedReceipts.push(r);
          if (Number.isInteger(r.payload.passedLevel)) completedLevels.add(r.payload.passedLevel);
          if (Number.isInteger(r.payload.unlockedLevel) && r.payload.unlockedLevel <= MAX_LEVEL) {
            unlockedLevels.add(r.payload.unlockedLevel);
          }
        } else {
          rejectedReceipts.push({ receipt: r, reason: check.reason });
        }
      }
    } catch (err) {
      rejectedReceipts.push({ reason: `Malformed unlocks file: ${err.message}` });
    }
  }

  const levels = LEVEL_METADATA.map((meta) => {
    const unlocked = unlockedLevels.has(meta.level);
    const completed = completedLevels.has(meta.level);
    const overridden = overriddenLevels.has(meta.level);
    const briefPath = path.join(assessmentDir, meta.slug, 'TASK.md');
    const briefAvailable = unlocked && fs.existsSync(briefPath);
    return {
      ...meta,
      unlocked,
      completed,
      overridden,
      localResult: localResults.levels?.[String(meta.level)] || null,
      briefAvailable,
      briefExcerpt: briefAvailable ? fs.readFileSync(briefPath, 'utf8').slice(0, 1200) : null,
    };
  });

  const highestUnlocked = Math.max(...unlockedLevels);
  const currentLevel =
    levels.find((l) => !l.independent && l.unlocked && !l.completed)?.level ||
    levels.find((l) => l.unlocked && !l.completed)?.level ||
    highestUnlocked;

  return {
    currentLevel,
    highestUnlocked,
    completedLevels: [...completedLevels].sort((a, b) => a - b),
    overriddenLevels: [...overriddenLevels].sort((a, b) => a - b),
    unlockedLevels: [...unlockedLevels].sort((a, b) => a - b),
    verifiedReceiptCount: verifiedReceipts.length,
    tamperDetected: rejectedReceipts.length > 0,
    rejectedReceipts,
    levels,
  };
}

export function unsealLevelBundle(level, releaseKeyHex = null, repoRoot = REPO_ROOT) {
  const slug = `level-0${level}`;
  const sealedPath = path.join(repoRoot, 'assessment', slug, 'sealed.atlas.enc');
  if (!fs.existsSync(sealedPath)) {
    return { ok: false, reason: `Sealed bundle not found at ${sealedPath}` };
  }
  try {
    const sealed = JSON.parse(fs.readFileSync(sealedPath, 'utf8'));
    const keyHex = releaseKeyHex || (sealed.mode === 'local-pack' ? deriveLocalPackKey(level) : null);
    if (!keyHex) {
      return { ok: false, reason: `Level ${level} requires an evaluator release key.` };
    }
    const key = Buffer.from(keyHex, 'hex');
    const iv = Buffer.from(sealed.iv, 'base64');
    const tag = Buffer.from(sealed.tag, 'base64');
    const ciphertext = Buffer.from(sealed.ciphertext, 'base64');

    const decipher = crypto.createDecipheriv('aes-256-gcm', key, iv);
    decipher.setAuthTag(tag);
    const plaintext = Buffer.concat([decipher.update(ciphertext), decipher.final()]).toString('utf8');
    const bundle = JSON.parse(plaintext);

    const extracted = [];
    for (const file of bundle.files || []) {
      const targetPath = path.resolve(repoRoot, file.path);
      if (!targetPath.startsWith(path.resolve(repoRoot) + path.sep)) {
        throw new Error(`Unsafe bundle path rejected: ${file.path}`);
      }
      fs.mkdirSync(path.dirname(targetPath), { recursive: true });
      fs.writeFileSync(targetPath, file.content, 'utf8');
      extracted.push(file.path);
    }

    const lockedNote = path.join(repoRoot, 'assessment', slug, 'LOCKED.md');
    if (fs.existsSync(lockedNote)) fs.unlinkSync(lockedNote);

    return { ok: true, extracted };
  } catch (err) {
    return { ok: false, reason: `Failed to unseal level ${level}: ${err.message}` };
  }
}

export function applyEvaluatorUnlock(receipt, releaseKeyHex = null, repoRoot = REPO_ROOT) {
  const pubKeyPath = path.join(repoRoot, 'assessment', 'public-key.pem');
  const pem = fs.existsSync(pubKeyPath) ? fs.readFileSync(pubKeyPath, 'utf8') : null;
  const check = verifyUnlockReceipt(receipt, pem);
  if (!check.valid) {
    return { ok: false, reason: `Receipt rejected: ${check.reason}` };
  }

  const unlocksPath = path.join(repoRoot, 'assessment', '.atlas-unlocks.json');
  let store = { receipts: [] };
  if (fs.existsSync(unlocksPath)) {
    try {
      store = JSON.parse(fs.readFileSync(unlocksPath, 'utf8'));
      if (!Array.isArray(store.receipts)) store.receipts = [];
    } catch {
      store = { receipts: [] };
    }
  }

  store.receipts = store.receipts.filter(
    (r) => r?.payload?.passedLevel !== receipt.payload.passedLevel
  );
  store.receipts.push(receipt);
  fs.writeFileSync(unlocksPath, JSON.stringify(store, null, 2), 'utf8');

  let unsealResult = null;
  if (receipt.payload.unlockedLevel && receipt.payload.unlockedLevel <= MAX_LEVEL) {
    unsealResult = unsealLevelBundle(receipt.payload.unlockedLevel, releaseKeyHex, repoRoot);
  }

  return { ok: true, unsealResult, progress: getProgressState(repoRoot) };
}
