# Level 3 — Live Prompt-Driven Object Segmentation & Localization

High-FPS, CPU-only computer vision pipeline that decouples slow plain-English VLM/LLM semantic grounding from fast local pixel-level segmentation, morphological mask cleaning, spatial geometry extraction, and temporal tracking.

---

## 1. Architecture Overview
- [`grounder.py`](./grounder.py) — Pluggable `VisionGrounder` + `AsyncGroundingWorker` background thread:
  - Reads `VISION_API_URL`, `VISION_API_KEY`, `VISION_MODEL`, and `VISION_API_FORMAT` (`auto` | `openai` | `gemini`) from environment variables or `candidate/vision/.env`.
  - Runs asynchronously so slow VLM/LLM calls **never block** the per-frame segmentation loop.
  - Includes offline prompt-aware grounding and `--mock-grounding` JSON support for zero-key testing.
- [`segmenter_tracker.py`](./segmenter_tracker.py) — `SegmenterTracker`, `extract_mask_geometry`, `render_overlay`:
  - Fits an opponent-color + 2D chromaticity log-likelihood foreground/background model from the grounded mask/box.
  - Propagates inside a velocity-predicted ROI, cleans the binary mask (`binary_opening`, `binary_closing`, `binary_fill_holes`, connected-component selection), and computes centroid, AABB, OBB, area, and principal-axis orientation directly from mask moments.
  - Guards against teleports/explosions and transitions cleanly through `TRACKING → REACQUIRING → LOST` (reporting `area_px = 0` when absent, never hallucinating a mask).
- [`runner.py`](./runner.py) — Unified CLI & Python API (`process_frame(frame, timestamp, description)`), supporting both `--video <file.mp4>` and `--live <frame_dir|http_url|camera_idx>`.
- [`test_and_benchmark.py`](./test_and_benchmark.py) — Automated rotated-shape geometry unit test, sample video + live stream verification (`out/tracks.jsonl`, `out/annotated.mp4`), non-blocking VLM test, and CPU FPS benchmark.

---

## 2. Quick Setup & Live Evaluation (< 2 Minutes)

### Install dependencies (if not already present)
```bash
pip install -r candidate/vision/requirements.txt
```

### Configure Evaluator Live VLM API Key (Zero Code Edits)
Copy `.env.example` to `.env` inside `candidate/vision/` (or export environment variables directly):
```bash
# OpenAI-compatible example:
export VISION_API_URL="https://api.openai.com/v1/chat/completions"
export VISION_API_KEY="sk-..."
export VISION_MODEL="gpt-4o-mini"

# Or Google Gemini REST example:
export VISION_API_URL="https://generativelanguage.googleapis.com/v1beta/models/gemini-2.5-flash:generateContent"
export VISION_API_KEY="AIza..."
export VISION_MODEL="gemini-2.5-flash"
```

### Run on Unseen Video or Live Stream
```bash
# Complete video file:
python candidate/vision/runner.py --prompt "the red coffee mug near the left edge" --video path/to/video.mp4

# Live frame directory / HTTP MJPEG stream / webcam (webcam requires opencv-python):
python candidate/vision/runner.py --prompt "the silver wrench" --live path/to/frame_dir
python candidate/vision/runner.py --prompt "the person holding a backpack" --live http://127.0.0.1:8080/video
```
Outputs are written to `candidate/vision/out/tracks.jsonl` and `candidate/vision/out/annotated.mp4`.

### Run Verification & CPU FPS Benchmark
```bash
python candidate/vision/test_and_benchmark.py
```
