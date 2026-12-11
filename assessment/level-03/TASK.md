# LEVEL 3 — Live Prompt-Driven Object Segmentation & Localization *(Independent Task)*

**Time budget:** 55 minutes  
**Evaluation:** Independent live task — **no local automated validator (`npm run validate`) is required**. At demonstration time, the evaluator will supply a live VLM/LLM API key (if used), a plain-English object description, and an unseen live frame stream or video file to test your pipeline directly.  
**Workspace:** Put all your Level 3 code, configs, sample tests, and outputs inside [`candidate/vision/`](../../candidate/vision/).

---

## Problem Statement

Build a **high-sampling-rate computer vision pipeline** inside `candidate/vision/` that locates and segments an arbitrary object described only in **plain English** (e.g., *"the red coffee mug near the left edge"*, *"the person holding a backpack"*, *"the silver wrench"*) from video input — supporting **both** a **live frame-by-frame stream** and a **complete video file**.

Because Vision-Language Models (VLMs/LLMs) understand plain English well but are slow or rate-limited per request, your system must combine **semantic grounding** (via a pluggable VLM/LLM API or open-vocabulary model) with **fast local segmentation & image processing** to maintain a high sampling rate without blocking.

Your system must:
1. **Support Dual Input Modes:** Ingest either a **complete video file** (`--video path.mp4`) **or** a **live frame-by-frame stream** (webcam index, HTTP/socket frame feed, or sequential frame callback / directory stream) through the exact same core frame-processing API (`process_frame(frame, timestamp, description) -> result`).
2. **Ground from Plain English & Segment at High FPS:** Resolve the plain-English description to the target object (using an asynchronous VLM/LLM call and/or lightweight segmentation model) and maintain a pixel-level **binary segmentation mask** across frames at a high sampling rate — handling motion, brief occlusion, and re-acquisition if tracking drifts or is lost.
3. **Process the Segmentation Mask (Spatial Image Processing):** On every processed frame, clean the binary mask (morphological denoising / connected-component selection) and extract exact spatial geometry directly from the mask:
   - **Centroid** $(c_x, c_y)$ in both pixels and normalized $[0, 1]$ image coordinates,
   - **Tight axis-aligned bounding box** `[x, y, w, h]` **and** **oriented bounding box / principal-axis angle** $\theta$ (from mask image moments / PCA / min-area rect),
   - **Mask area** (pixels and `%` of frame), **frame-to-frame displacement/velocity**, and **tracking status** (`TRACKING` | `REACQUIRING` | `LOST`).

---

## Constraints

1. **Independent from ATLAS-6R simulator:** Do **not** modify `packages/` or tie Level 3 to `SimulationEngine`. Place all Level 3 code under `candidate/vision/`.
2. **High sampling rate & non-blocking design:**
   - The fast tracking/segmentation loop must sustain **$\ge 15\text{ FPS}$ on a standard CPU-only laptop** (at $\ge 640\times 480$ or scaled working resolution).
   - **Never block the frame loop waiting on a slow VLM/LLM API call.** Slow semantic grounding must run asynchronously (background thread/worker) on startup, periodic keyframes, or lost-track re-acquisition while the fast local loop propagates/refines the mask.
3. **Pluggable API readiness (zero paid keys required during build):**
   - Read VLM/LLM credentials strictly from environment variables / `.env` (`VISION_API_URL`, `VISION_API_KEY`, `VISION_MODEL`) through a clean `VisionGrounder` adapter (OpenAI-compatible or Gemini REST format) so the evaluator can drop in their API key at demo time with **zero code edits**. Do **not** commit real API keys.
   - Include a **local/offline test mode** (e.g., mock VLM JSON, web-chat pasted grounding response, or lightweight local model) so you can develop, verify, and benchmark FPS before receiving the live API key.
4. **Real mask image processing (no raw-box shortcuts):** Mask cleaning (morphological open/close + largest/best connected component) and spatial metrics (centroid, area, orientation angle) must be computed directly from the **binary segmentation mask**, not merely copied from an LLM bounding box.
5. **Temporal & absence resilience:** Reject impossible frame-to-frame mask teleports/noise spikes, report `LOST` (`area_px = 0`) when the described object is absent (do not hallucinate a mask), and re-acquire cleanly when it re-enters.
6. **Language & tooling:** Python (recommended with OpenCV/NumPy/ONNX/etc.) or JavaScript/C++/Rust — any standard vision library is welcome; document setup in `candidate/vision/README.md` (with `requirements.txt` or `package.json` if external packages are used).

---

## Expected Outputs

1. **Modular Vision Pipeline under `candidate/vision/`:**
   - `grounder` — Pluggable async plain-English grounding adapter (env-var configured for the evaluator's live API + offline/mock test mode) and structured grounding prompt.
   - `segmenter_tracker` — High-FPS local segmentation & mask propagation engine + morphological mask cleaning and spatial geometry extraction.
   - `runner` — Single CLI/API entry point accepting `--prompt "<plain English description>"` and either `--video <file>` or `--live <camera|frame_dir|stream>`.
   - Setup & run instructions in `candidate/vision/README.md` (plus `.env.example` showing required env vars).
2. **Structured Per-Frame Spatial Output (`candidate/vision/out/tracks.jsonl`):** One JSON object per sampled frame containing `frame_idx`, `timestamp_ms`, `status`, `centroid_px`, `centroid_norm`, `bbox`, `orientation_deg`, `area_px`, `area_pct`, `fps_instant`, and `vlm_sync_age_ms`.
3. **Visual Overlay Output (`candidate/vision/out/annotated.mp4` or live preview):** Displays the semi-transparent binary mask, cleaned contour, centroid crosshair, principal-axis orientation arrow, status badge, and live FPS counter.
4. **Verification & FPS Benchmark Script:** Automated test proving:
   - End-to-end processing on a short sample video/frame sequence (including an absence/occlusion segment verifying `LOST → REACQUIRING → TRACKING`),
   - Mask-geometry unit test on a synthetic rotated shape verifying computed centroid, area, and orientation angle against exact ground truth,
   - Sustained sampling-rate benchmark (average and p95 per-frame latency in ms, proving $\ge 15\text{ FPS}$ on CPU).
5. **Engineering Answers:** Brief answers to [`QUESTIONNAIRE.md`](./QUESTIONNAIRE.md) saved in `candidate/notes/level-03-answers.md`.

Commit `candidate/vision/` and `candidate/notes/level-03-answers.md` to your named branch (`git push -u origin <your-name>`) before your live evaluation demo.
