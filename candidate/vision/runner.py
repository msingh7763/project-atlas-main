"""
PROJECT ATLAS (Level 3) — Unified Video & Live Stream Runner

Supports BOTH:
  - Complete video file:  python runner.py --prompt "red coffee mug" --video sample.mp4
  - Live frame stream:    python runner.py --prompt "red coffee mug" --live path/to/frames_dir
                          python runner.py --prompt "red coffee mug" --live http://.../mjpeg
                          python runner.py --prompt "red coffee mug" --live 0

Both input modes flow through the exact same `process_frame(frame, timestamp, description)` API.
"""

from __future__ import annotations

import argparse
import io
import json
import sys
import time
from pathlib import Path
from typing import Iterator, Optional

import av
import httpx
import numpy as np
from PIL import Image

VISION_DIR = Path(__file__).resolve().parent
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

from grounder import VisionGrounder  # noqa: E402
from segmenter_tracker import SegmenterTracker, render_overlay  # noqa: E402


_DEFAULT_TRACKER: Optional[SegmenterTracker] = None


def get_default_tracker() -> SegmenterTracker:
    global _DEFAULT_TRACKER
    if _DEFAULT_TRACKER is None:
        _DEFAULT_TRACKER = SegmenterTracker()
    return _DEFAULT_TRACKER


def process_frame(
    frame: np.ndarray,
    timestamp: float,
    description: str,
    tracker: Optional[SegmenterTracker] = None,
) -> dict:
    """
    Core unified frame-processing API:
      `process_frame(frame, timestamp, description) -> result`
    """
    trk = tracker or get_default_tracker()
    record, _mask = trk.process_frame(frame, timestamp, description)
    return record


def iter_video_frames(video_path: str | Path) -> Iterator[tuple[np.ndarray, float, float]]:
    """Yield `(frame_rgb, timestamp_ms, nominal_fps)` from a video file using PyAV."""
    container = av.open(str(video_path))
    stream = container.streams.video[0]
    fps = float(stream.average_rate) if stream.average_rate else 30.0
    if fps <= 0:
        fps = 30.0
    time_base = float(stream.time_base) if stream.time_base else (1.0 / fps)

    try:
        for idx, frame in enumerate(container.decode(video=0)):
            rgb = frame.to_ndarray(format="rgb24")
            if frame.pts is not None:
                ts_ms = float(frame.pts) * time_base * 1000.0
            else:
                ts_ms = (idx / fps) * 1000.0
            yield rgb, ts_ms, fps
    finally:
        container.close()


def iter_live_frames(
    live_source: str,
    live_fps: float = 30.0,
    watch_seconds: float = 0.0,
    max_frames: int = 0,
) -> Iterator[tuple[np.ndarray, float, float]]:
    """
    Yield `(frame_rgb, timestamp_ms, nominal_fps)` from a live source:
      - Directory of sequential image frames (`.png`, `.jpg`, `.jpeg`, `.bmp`)
      - HTTP/RTSP stream (MJPEG or container stream)
      - Webcam device index (e.g. `0`)
    """
    p = Path(live_source)
    if p.is_dir():
        exts = {".png", ".jpg", ".jpeg", ".bmp", ".webp"}
        seen: set[Path] = set()
        deadline = time.monotonic() + max(0.0, watch_seconds)
        idx = 0
        while True:
            files = sorted(f for f in p.iterdir() if f.is_file() and f.suffix.lower() in exts)
            new_files = [f for f in files if f not in seen]
            for f in new_files:
                seen.add(f)
                img = Image.open(f).convert("RGB")
                rgb = np.asarray(img)
                ts_ms = (idx / live_fps) * 1000.0
                yield rgb, ts_ms, live_fps
                idx += 1
                if max_frames > 0 and idx >= max_frames:
                    return
            if time.monotonic() >= deadline:
                return
            time.sleep(0.02)

    if live_source.startswith(("http://", "https://")):
        # Try MJPEG HTTP multipart stream first, fallback to PyAV network open
        try:
            with httpx.Client(timeout=10.0) as client:
                with client.stream("GET", live_source) as resp:
                    resp.raise_for_status()
                    ct = resp.headers.get("content-type", "").lower()
                    if "multipart" in ct or "mjpeg" in ct:
                        buf = bytearray()
                        idx = 0
                        for chunk in resp.iter_bytes(chunk_size=8192):
                            buf.extend(chunk)
                            while True:
                                soi = buf.find(b"\xff\xd8")
                                eoi = buf.find(b"\xff\xd9", soi + 2) if soi != -1 else -1
                                if soi == -1 or eoi == -1:
                                    break
                                jpg_bytes = bytes(buf[soi : eoi + 2])
                                del buf[: eoi + 2]
                                rgb = np.asarray(Image.open(io.BytesIO(jpg_bytes)).convert("RGB"))
                                yield rgb, (idx / live_fps) * 1000.0, live_fps
                                idx += 1
                                if max_frames > 0 and idx >= max_frames:
                                    return
                        return
        except Exception:
            pass

        container = av.open(live_source)
        try:
            for idx, frame in enumerate(container.decode(video=0)):
                yield frame.to_ndarray(format="rgb24"), (idx / live_fps) * 1000.0, live_fps
                if max_frames > 0 and idx + 1 >= max_frames:
                    return
        finally:
            container.close()
        return

    if live_source.isdigit():
        cam_idx = int(live_source)
        try:
            import cv2  # type: ignore

            cap = cv2.VideoCapture(cam_idx)
            if not cap.isOpened():
                raise RuntimeError(f"Could not open webcam index {cam_idx}")
            idx = 0
            t0 = time.perf_counter()
            try:
                while True:
                    ok, bgr = cap.read()
                    if not ok:
                        break
                    rgb = bgr[:, :, ::-1].copy()
                    yield rgb, (time.perf_counter() - t0) * 1000.0, live_fps
                    idx += 1
                    if max_frames > 0 and idx >= max_frames:
                        break
            finally:
                cap.release()
            return
        except ImportError as exc:
            raise RuntimeError(
                "Webcam capture requires opencv-python (`pip install opencv-python`). "
                "Video files (--video), frame directories (--live dir/), and HTTP streams work without OpenCV."
            ) from exc

    raise ValueError(f"Unsupported --live source: {live_source}")


class AnnotatedVideoWriter:
    """Writes annotated RGB frames to MP4 using PyAV (libx264 with mpeg4 fallback)."""

    def __init__(self, out_path: Path, fps: float = 30.0) -> None:
        self.out_path = out_path
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.fps = max(1, int(round(fps)))
        self.container = av.open(str(self.out_path), mode="w")
        self.stream = None

    def write(self, frame_rgb: np.ndarray) -> None:
        h, w = frame_rgb.shape[:2]
        # Ensure even dimensions for YUV420P
        w_even = w - (w % 2)
        h_even = h - (h % 2)
        if w_even != w or h_even != h:
            frame_rgb = frame_rgb[:h_even, :w_even]

        if self.stream is None:
            for codec in ("libx264", "mpeg4"):
                try:
                    self.stream = self.container.add_stream(codec, rate=self.fps)
                    self.stream.width = w_even
                    self.stream.height = h_even
                    self.stream.pix_fmt = "yuv420p"
                    break
                except Exception:
                    self.stream = None
            if self.stream is None:
                raise RuntimeError("No supported video encoder (libx264/mpeg4) available in PyAV.")

        av_frame = av.VideoFrame.from_ndarray(frame_rgb, format="rgb24")
        for packet in self.stream.encode(av_frame):
            self.container.mux(packet)

    def close(self) -> None:
        if self.stream is not None:
            for packet in self.stream.encode():
                self.container.mux(packet)
        self.container.close()


def run_pipeline(
    prompt: str,
    video_path: Optional[str] = None,
    live_source: Optional[str] = None,
    out_dir: str | Path = VISION_DIR / "out",
    mock_grounding: Optional[str] = None,
    force_offline: bool = False,
    max_frames: int = 0,
    watch_seconds: float = 0.0,
    no_video_out: bool = False,
    realtime: bool = False,
    no_init_wait: bool = False,
    show: bool = False,
) -> dict:
    if bool(video_path) == bool(live_source):
        raise ValueError("Provide exactly one of --video or --live.")

    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    tracks_path = out_path / "tracks.jsonl"
    annotated_path = out_path / "annotated.mp4"

    grounder = VisionGrounder(mock_grounding=mock_grounding, force_offline=force_offline)
    tracker = SegmenterTracker(grounder=grounder)

    frames_iter = (
        iter_video_frames(video_path)
        if video_path
        else iter_live_frames(live_source, watch_seconds=watch_seconds, max_frames=max_frames)
    )

    # For complete video files with a live VLM, pre-ground frame 0 once before entering
    # the non-blocking frame loop so short clips track from frame 0 onward.
    first_item = None
    if video_path and not no_init_wait and grounder.is_live_api_configured and mock_grounding is None:
        first_item = next(frames_iter, None)
        if first_item is not None:
            tracker.worker.submit_if_ready(first_item[0], prompt, first_item[1], force=True)
            tracker.worker.wait_for_initial_result(timeout_s=8.0)

    def _chained_frames():
        if first_item is not None:
            yield first_item
        yield from frames_iter

    writer: Optional[AnnotatedVideoWriter] = None
    latencies_ms: list[float] = []
    status_counts: dict[str, int] = {"TRACKING": 0, "REACQUIRING": 0, "LOST": 0}
    frame_count = 0

    cv2_mod = None
    if show:
        try:
            import cv2 as _cv2  # type: ignore
            cv2_mod = _cv2
        except ImportError:
            print("[warn] --show requires opencv-python (`pip install opencv-python`). Continuing headless.", file=sys.stderr)

    try:
        with tracks_path.open("w", encoding="utf-8") as tf:
            for frame_rgb, ts_ms, nominal_fps in _chained_frames():
                t0 = time.perf_counter()
                record, mask = tracker.process_frame(frame_rgb, ts_ms, prompt)
                latencies_ms.append((time.perf_counter() - t0) * 1000.0)

                status_counts[record["status"]] = status_counts.get(record["status"], 0) + 1
                tf.write(json.dumps(record) + "\n")

                overlay = None
                if not no_video_out or cv2_mod is not None:
                    overlay = render_overlay(frame_rgb, record, mask)

                if not no_video_out and overlay is not None:
                    if writer is None:
                        writer = AnnotatedVideoWriter(annotated_path, fps=nominal_fps)
                    writer.write(overlay)

                if cv2_mod is not None and overlay is not None:
                    cv2_mod.imshow("PROJECT ATLAS - Level 3 (Press q to quit)", overlay[:, :, ::-1])
                    key = cv2_mod.waitKey(1) & 0xFF
                    if key in (ord("q"), 27):
                        frame_count += 1
                        break

                frame_count += 1
                if max_frames > 0 and frame_count >= max_frames:
                    break
                if realtime and nominal_fps > 0:
                    dt = time.perf_counter() - t0
                    target_dt = 1.0 / nominal_fps
                    if dt < target_dt:
                        time.sleep(target_dt - dt)
    except KeyboardInterrupt:
        pass
    finally:
        tracker.close()
        if writer is not None:
            writer.close()
        if cv2_mod is not None:
            cv2_mod.destroyAllWindows()

    arr = np.array(latencies_ms, dtype=np.float64) if latencies_ms else np.array([0.0])
    avg_ms = float(arr.mean())
    p95_ms = float(np.percentile(arr, 95))
    avg_fps = 1000.0 / max(1e-6, avg_ms)

    return {
        "prompt": prompt,
        "frames_processed": frame_count,
        "avg_latency_ms": round(avg_ms, 3),
        "p95_latency_ms": round(p95_ms, 3),
        "sustained_fps": round(avg_fps, 2),
        "status_counts": status_counts,
        "tracks_jsonl": str(tracks_path),
        "annotated_mp4": str(annotated_path) if not no_video_out else None,
        "live_api_used": grounder.is_live_api_configured and mock_grounding is None,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="PROJECT ATLAS Level 3 — Prompt-Driven Segmentation & Tracking")
    parser.add_argument("--prompt", required=True, help="Plain-English object description")
    parser.add_argument("--video", default=None, help="Path to input video file (.mp4)")
    parser.add_argument("--live", default=None, help="Live source: frame directory, HTTP/MJPEG URL, or webcam index")
    parser.add_argument("--out", default=str(VISION_DIR / "out"), help="Output directory (default: candidate/vision/out)")
    parser.add_argument("--mock-grounding", default=None, help="Optional mock grounding JSON file or string")
    parser.add_argument("--offline", action="store_true", help="Force offline prompt-aware grounding mode")
    parser.add_argument("--max-frames", type=int, default=0, help="Stop after N frames (0 = all)")
    parser.add_argument("--watch-seconds", type=float, default=0.0, help="Watch live frame_dir for N seconds")
    parser.add_argument("--no-video-out", action="store_true", help="Skip writing annotated.mp4 (max throughput)")
    parser.add_argument("--realtime", action="store_true", help="Pace video file playback at nominal FPS")
    parser.add_argument("--no-init-wait", action="store_true", help="Do not pre-ground frame 0 before video loop")
    parser.add_argument("--show", action="store_true", help="Display live preview window (requires opencv-python)")
    args = parser.parse_args()

    summary = run_pipeline(
        prompt=args.prompt,
        video_path=args.video,
        live_source=args.live,
        out_dir=args.out,
        mock_grounding=args.mock_grounding,
        force_offline=args.offline,
        max_frames=args.max_frames,
        watch_seconds=args.watch_seconds,
        no_video_out=args.no_video_out,
        realtime=args.realtime,
        no_init_wait=args.no_init_wait,
        show=args.show,
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
