# Engineering Experiment Log Template (Optional)

Keep notes brief and evidence-driven. Copy this template into `candidate/experiments/OPTIMIZATION_NOTES.md` (or your own log file) to track hypotheses and verify AI-assisted changes.

---

## Experiment #1 — `<Short Title>`
- **Level / Scenario(s) / Seed(s)**: e.g., Level 2 / `efficiency_corridor` / seeds 100–104
- **Observation**: What bottleneck, failure mode, or log output triggered this experiment?
- **Hypothesis**: What specific change should improve what metric (and why)?
- **Implementation Change**: Files edited and summary of logic change.
- **Experimental Result (Before vs After)**:
  - Success rate: `X/N -> Y/N`
  - `simTime`: `___ s -> ___ s`
  - `totalJointMovement`: `___ rad -> ___ rad`
  - `endEffectorPathLength`: `___ m -> ___ m`
  - `commandCount`: `___ -> ___`
  - Collisions / Violations: `___ -> ___`
- **AI-Assisted Decision & Verification**: If an AI agent proposed the idea or code, how did you independently verify it?
- **Conclusion & Trade-offs**: Keep, refine, or discard? What risk or margin trade-off did it introduce?
- **Next Action**:
