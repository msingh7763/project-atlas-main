"""
PROJECT ATLAS (Level 3) — Verification & CPU FPS Benchmark Suite

Verifies:
  1. Synthetic rotated-shape mask-geometry accuracy (centroid, area, OBB, orientation_deg).
  2. End-to-end sample video generation & tracking (TRACKING -> LOST -> REACQUIRING -> TRACKING),
     emitting `out/tracks.jsonl` and `out/annotated.mp4`.
  3. Dual input mode parity: `--live <frame_dir>` through the same `process_frame()` API.
  4. Non-blocking async VLM proof (simulated 400ms VLM call never blocks frame loop).
  5. Sustained CPU sampling-rate benchmark (>= 15 FPS at 640x480, reporting avg & p95 ms).
"""

from __future__ import annotations

import json
import math
import shutil
import sys
import tempfile
import time
from pathlib import Path

import av
import numpy as np
from PIL import Image, ImageDraw

VISION_DIR = Path(__file__).resolve().parent
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

from grounder import GroundingResult, VisionGrounder  # noqa: E402
from runner import process_frame, run_pipeline  # noqa: E402
from segmenter_tracker import SegmenterTracker, extract_mask_geometry  # noqa: E402


def test_mask_geometry_rotated_shape() -> None:
    """Unit test: verify centroid, area, OBB, and orientation angle on a rotated rectangle."""
    w, h = 640, 480
    cx_gt, cy_gt = 310.0, 225.0
    major_gt, minor_gt = 120.0, 44.0
    angle_gt = 32.5  # degrees in image coordinates (x right, y down)

    yy, xx = np.mgrid[0:h, 0:w]
    rad = math.radians(angle_gt)
    ct, st = math.cos(rad), math.sin(rad)
    dx = xx - cx_gt
    dy = yy - cy_gt
    u = dx * ct + dy * st
    v = -dx * st + dy * ct

    mask = (np.abs(u) <= major_gt * 0.5) & (np.abs(v) <= minor_gt * 0.5)
    geom = extract_mask_geometry(mask)

    expected_area = int(mask.sum())
    assert geom["area_px"] == expected_area, f"Area mismatch: {geom['area_px']} vs {expected_area}"
    assert abs(geom["centroid_px"][0] - cx_gt) < 0.6, f"Centroid X error: {geom['centroid_px']}"
    assert abs(geom["centroid_px"][1] - cy_gt) < 0.6, f"Centroid Y error: {geom['centroid_px']}"

    ang_err = abs(geom["orientation_deg"] - angle_gt)
    assert ang_err < 1.0, f"Orientation error: got {geom['orientation_deg']} deg vs {angle_gt} deg"

    obb_major, obb_minor = geom["obb"]["size"]
    assert abs(obb_major - major_gt) < 2.5, f"OBB major mismatch: {obb_major} vs {major_gt}"
    assert abs(obb_minor - minor_gt) < 2.5, f"OBB minor mismatch: {obb_minor} vs {minor_gt}"
    print(
        f"[PASS] Mask geometry unit test: area={geom['area_px']}px, "
        f"centroid={geom['centroid_px']} (gt=[{cx_gt}, {cy_gt}]), "
        f"angle={geom['orientation_deg']}deg (gt={angle_gt}deg), obb_size={geom['obb']['size']}"
    )


def _render_synthetic_frame(frame_idx: int, w: int = 640, h: int = 480) -> tuple[np.ndarray, bool]:
    """
    Generate a synthetic 640x480 frame with textured background, a blue distractor,
    and a moving/rotating red target object (absent during frames 35..49).
    """
    rng = np.random.default_rng(1000 + frame_idx)
    bg = np.full((h, w, 3), (48, 54, 62), dtype=np.int16)
    # Subtle textured background noise
    noise = rng.integers(-8, 9, size=(h, w, 3), dtype=np.int16)
    img = Image.fromarray(np.clip(bg + noise, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)

    # Stationary blue distractor on the right
    draw.rectangle([470, 290, 560, 380], fill=(45, 95, 210), outline=(70, 125, 235), width=2)

    # Target object: red coffee mug / block moving left-to-right, absent in frames 35..49
    present = not (35 <= frame_idx <= 49)
    if present:
        t = frame_idx if frame_idx < 35 else frame_idx - 10
        cx = 115.0 + 4.8 * t
        cy = 240.0 + 55.0 * math.sin(frame_idx * 0.12)
        ang = math.radians(-25.0 + frame_idx * 1.4)
        half_l, half_w = 46.0, 24.0
        ct, st = math.cos(ang), math.sin(ang)
        corners = []
        for lx, ly in [(-half_l, -half_w), (half_l, -half_w), (half_l, half_w), (-half_l, half_w)]:
            corners.append((cx + lx * ct - ly * st, cy + lx * st + ly * ct))
        draw.polygon(corners, fill=(215, 42, 42), outline=(245, 90, 80))

    return np.asarray(img), present


def _write_sample_video(video_path: Path, n_frames: int = 85, fps: int = 30) -> None:
    video_path.parent.mkdir(parents=True, exist_ok=True)
    container = av.open(str(video_path), mode="w")
    stream = container.add_stream("libx264", rate=fps)
    stream.width = 640
    stream.height = 480
    stream.pix_fmt = "yuv420p"

    for i in range(n_frames):
        rgb, _ = _render_synthetic_frame(i)
        av_frame = av.VideoFrame.from_ndarray(rgb, format="rgb24")
        for pkt in stream.encode(av_frame):
            container.mux(pkt)
    for pkt in stream.encode():
        container.mux(pkt)
    container.close()


def test_end_to_end_video_and_live_modes() -> None:
    """End-to-end test on sample video + live frame directory including absence & re-acquisition."""
    sample_dir = VISION_DIR / "out" / "sample_inputs"
    sample_video = sample_dir / "sample_scene.mp4"
    live_dir = sample_dir / "live_frames"
    if live_dir.exists():
        shutil.rmtree(live_dir)
    live_dir.mkdir(parents=True, exist_ok=True)

    _write_sample_video(sample_video, n_frames=85, fps=30)
    for i in range(0, 85, 1):
        rgb, _ = _render_synthetic_frame(i)
        Image.fromarray(rgb).save(live_dir / f"frame_{i:04d}.png")

    prompt = "the red object moving across the scene"

    # 1. Video mode -> generates candidate/vision/out/tracks.jsonl & annotated.mp4
    vid_summary = run_pipeline(
        prompt=prompt,
        video_path=str(sample_video),
        out_dir=VISION_DIR / "out",
        force_offline=True,
    )
    tracks_file = Path(vid_summary["tracks_jsonl"])
    annotated_file = Path(vid_summary["annotated_mp4"])
    assert tracks_file.is_file(), "tracks.jsonl not generated"
    assert annotated_file.is_file() and annotated_file.stat().st_size > 1000, "annotated.mp4 missing/empty"

    records = [json.loads(line) for line in tracks_file.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert len(records) == 85

    # Verify early tracking, mid-clip absence (LOST with area_px == 0), and re-acquisition
    early_tracking = any(r["status"] == "TRACKING" and r["area_px"] > 500 for r in records[2:30])
    absent_lost = [r for r in records[40:50] if r["status"] == "LOST"]
    no_hallucination_when_lost = all(r["area_px"] == 0 for r in records if r["status"] == "LOST")
    late_reacquired = any(r["status"] == "TRACKING" and r["area_px"] > 500 for r in records[55:])

    assert early_tracking, "Failed to track object in initial segment"
    assert len(absent_lost) >= 3, f"Expected LOST during absence (35..49), got statuses {[r['status'] for r in records[35:50]]}"
    assert no_hallucination_when_lost, "Mask hallucinated (area_px > 0) while status == LOST"
    assert late_reacquired, "Failed to re-acquire object after re-entry"

    # 2. Live frame-dir mode through identical API
    with tempfile.TemporaryDirectory() as tmpdir:
        live_summary = run_pipeline(
            prompt=prompt,
            live_source=str(live_dir),
            out_dir=tmpdir,
            force_offline=True,
            no_video_out=True,
        )
        assert live_summary["frames_processed"] == 85
        assert live_summary["status_counts"]["TRACKING"] >= 40
        assert live_summary["status_counts"]["LOST"] >= 3

    print(
        f"[PASS] End-to-end video & live-dir test: frames=85, "
        f"statuses={vid_summary['status_counts']}, "
        f"video_fps={vid_summary['sustained_fps']}, live_fps={live_summary['sustained_fps']}"
    )


class _SlowMockGrounder(VisionGrounder):
    """Simulates a slow 350 ms VLM API to verify the frame loop never blocks."""

    def ground(self, frame_rgb: np.ndarray, prompt: str, timestamp_ms: float = 0.0) -> GroundingResult:
        time.sleep(0.35)
        return self.local_grounder.ground(frame_rgb, prompt, timestamp_ms)


def test_non_blocking_slow_vlm_and_fps_benchmark() -> None:
    """Verify non-blocking async VLM behavior AND sustained >= 15 FPS on CPU at 640x480."""
    # Pre-generate 120 frames in memory so benchmark measures pure pipeline CPU time
    frames = [_render_synthetic_frame(i % 34)[0] for i in range(120)]

    tracker = SegmenterTracker(grounder=_SlowMockGrounder(), keyframe_interval_ms=800.0)
    latencies_ms: list[float] = []
    try:
        for i, frame in enumerate(frames):
            t0 = time.perf_counter()
            rec = process_frame(frame, i * 33.33, "the red object", tracker=tracker)
            latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            assert "status" in rec and "fps_instant" in rec
    finally:
        tracker.close()

    arr = np.array(latencies_ms, dtype=np.float64)
    avg_ms = float(arr.mean())
    p95_ms = float(np.percentile(arr, 95))
    max_ms = float(arr.max())
    sustained_fps = 1000.0 / avg_ms

    assert sustained_fps >= 15.0, f"CPU FPS below 15 FPS requirement: {sustained_fps:.2f}"
    assert max_ms < 200.0, f"Frame loop stalled waiting on 350ms VLM call! max_ms={max_ms:.2f}"
    print(
        f"[PASS] Non-blocking async VLM + CPU Benchmark (120 frames @ 640x480): "
        f"sustained_fps={sustained_fps:.1f} FPS, avg={avg_ms:.2f} ms, p95={p95_ms:.2f} ms, max={max_ms:.2f} ms"
    )


if __name__ == "__main__":
    test_mask_geometry_rotated_shape()
    test_end_to_end_video_and_live_modes()
    test_non_blocking_slow_vlm_and_fps_benchmark()
    print("\nALL LEVEL 3 VERIFICATION & BENCHMARK CHECKS PASSED!")
