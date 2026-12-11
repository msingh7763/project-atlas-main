"""
PROJECT ATLAS (Level 3) — Pluggable Non-Blocking Semantic Grounding Adapter

Supports:
  1. Live VLM/LLM REST APIs via environment variables / .env:
       - OpenAI-compatible Chat Completions (VISION_API_FORMAT=openai)
       - Google Gemini REST generateContent (VISION_API_FORMAT=gemini)
       - Auto-detected from URL/model when VISION_API_FORMAT=auto
  2. Offline / mock modes (zero paid API keys needed):
       - Mock JSON file or inline JSON payload (--mock-grounding)
       - Prompt-aware local color + spatial + saliency heuristic grounder
  3. Non-blocking async background worker thread so the fast per-frame
     segmentation loop (>= 15 FPS) never stalls waiting on network calls.
"""

from __future__ import annotations

import base64
import io
import json
import os
import re
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import httpx
import numpy as np
from PIL import Image
from scipy import ndimage


def load_dotenv_file(env_path: Optional[str | Path] = None) -> None:
    """Load key=value pairs from .env into os.environ without overriding existing vars."""
    candidates = []
    if env_path is not None:
        candidates.append(Path(env_path))
    else:
        candidates.append(Path(__file__).resolve().parent / ".env")
        candidates.append(Path.cwd() / ".env")

    for p in candidates:
        if not p.is_file():
            continue
        for raw_line in p.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            k = k.strip()
            v = v.strip().strip('"').strip("'")
            if k and k not in os.environ:
                os.environ[k] = v
        break


@dataclass
class GroundingResult:
    present: bool
    bbox_norm: Optional[list[float]]  # [x1, y1, x2, y2] in [0, 1]
    point_norm: Optional[list[float]]  # [cx, cy] in [0, 1]
    confidence: float
    source: str  # "vlm-openai" | "vlm-gemini" | "mock-json" | "offline-heuristic"
    timestamp_ms: float
    latency_ms: float
    raw_label: str = ""
    error: Optional[str] = None
    source_frame_rgb: Optional[np.ndarray] = None


GROUNDING_SYSTEM_PROMPT = (
    "You are a precise visual object localization module. "
    "Given an image and a plain-English object description, locate ONLY the single best matching object. "
    "Respond strictly with compact JSON (no markdown fences) matching this schema:\n"
    '{"present": true|false, "bbox_norm": [x1, y1, x2, y2], "point_norm": [cx, cy], '
    '"confidence": 0.0..1.0, "label": "short match description"}\n'
    "All coordinates must be normalized in [0.0, 1.0] where (0,0) is top-left and (1,1) is bottom-right. "
    'If the described object is absent or clearly not visible, return {"present": false, "bbox_norm": null, "point_norm": null, "confidence": 0.0, "label": ""}.'
)


def _encode_jpeg_b64(frame_rgb: np.ndarray, max_dim: int = 640, quality: int = 80) -> str:
    img = Image.fromarray(frame_rgb.astype(np.uint8), mode="RGB")
    w, h = img.size
    if max(w, h) > max_dim:
        scale = max_dim / float(max(w, h))
        img = img.resize((max(1, int(w * scale)), max(1, int(h * scale))), Image.BILINEAR)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=quality)
    return base64.b64encode(buf.getvalue()).decode("ascii")


def _extract_json_object(text: str) -> dict[str, Any]:
    cleaned = text.strip()
    if cleaned.startswith("```"):
        cleaned = re.sub(r"^```(?:json)?\s*", "", cleaned)
        cleaned = re.sub(r"\s*```$", "", cleaned)
    try:
        return json.loads(cleaned)
    except json.JSONDecodeError:
        m = re.search(r"\{.*\}", cleaned, flags=re.DOTALL)
        if m:
            return json.loads(m.group(0))
        raise


def _clamp_box_norm(box: Any) -> Optional[list[float]]:
    if not isinstance(box, (list, tuple)) or len(box) != 4:
        return None
    x1, y1, x2, y2 = [float(v) for v in box]
    # Auto-normalize if VLM returned [0..1000] scale
    if max(abs(x1), abs(y1), abs(x2), abs(y2)) > 1.5:
        x1, y1, x2, y2 = x1 / 1000.0, y1 / 1000.0, x2 / 1000.0, y2 / 1000.0
    x1 = max(0.0, min(1.0, x1))
    y1 = max(0.0, min(1.0, y1))
    x2 = max(0.0, min(1.0, x2))
    y2 = max(0.0, min(1.0, y2))
    if x2 <= x1 + 1e-3 or y2 <= y1 + 1e-3:
        return None
    return [x1, y1, x2, y2]


def _rgb_to_hsv_np(rgb: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fast vectorized RGB [0..255] -> (H [0..360), S [0..1], V [0..1])."""
    arr = rgb.astype(np.float32) * (1.0 / 255.0)
    r, g, b = arr[..., 0], arr[..., 1], arr[..., 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    h = np.zeros_like(cmax)
    nz = delta > 1e-6
    mr = nz & (cmax == r)
    mg = nz & (cmax == g)
    mb = nz & (cmax == b)
    h[mr] = (60.0 * ((g[mr] - b[mr]) / delta[mr])) % 360.0
    h[mg] = 60.0 * ((b[mg] - r[mg]) / delta[mg]) + 120.0
    h[mb] = 60.0 * ((r[mb] - g[mb]) / delta[mb]) + 240.0

    s = np.where(cmax > 1e-6, delta / np.maximum(cmax, 1e-6), 0.0)
    v = cmax
    return h, s, v


class LocalPromptGrounder:
    """
    Offline prompt-aware heuristic grounder used when no live VLM API key is supplied.
    Parses color cues (red, blue, green, yellow, orange, purple, white, black, silver/gray)
    and spatial cues (left, right, top, bottom, center) from plain English.
    """

    COLOR_HUE_RANGES = {
        "red": ([(340.0, 360.0), (0.0, 20.0)], 0.35, 0.18),
        "crimson": ([(340.0, 360.0), (0.0, 18.0)], 0.35, 0.18),
        "orange": ([(18.0, 42.0)], 0.40, 0.25),
        "amber": ([(22.0, 46.0)], 0.40, 0.25),
        "yellow": ([(42.0, 72.0)], 0.38, 0.30),
        "gold": ([(38.0, 62.0)], 0.35, 0.30),
        "green": ([(75.0, 165.0)], 0.28, 0.18),
        "emerald": ([(95.0, 165.0)], 0.30, 0.18),
        "cyan": ([(165.0, 205.0)], 0.30, 0.20),
        "teal": ([(160.0, 200.0)], 0.28, 0.18),
        "blue": ([(200.0, 255.0)], 0.30, 0.18),
        "navy": ([(205.0, 255.0)], 0.30, 0.12),
        "purple": ([(255.0, 310.0)], 0.28, 0.18),
        "violet": ([(260.0, 305.0)], 0.28, 0.18),
        "pink": ([(305.0, 345.0)], 0.22, 0.35),
        "magenta": ([(295.0, 340.0)], 0.35, 0.25),
    }

    def ground(self, frame_rgb: np.ndarray, prompt: str, timestamp_ms: float) -> GroundingResult:
        t0 = time.perf_counter()
        # Downsample for fast offline grounding
        h_orig, w_orig = frame_rgb.shape[:2]
        scale = 160.0 / max(h_orig, w_orig)
        sw = max(32, int(round(w_orig * scale)))
        sh = max(32, int(round(h_orig * scale)))
        small = np.asarray(
            Image.fromarray(frame_rgb.astype(np.uint8), mode="RGB").resize((sw, sh), Image.BILINEAR)
        )

        tokens = set(re.findall(r"[a-z]+", prompt.lower()))
        hue, sat, val = _rgb_to_hsv_np(small)

        # Build foreground score map from color cues or local saliency
        score = np.zeros((sh, sw), dtype=np.float32)
        matched_color = False

        for cname, (ranges, min_s, min_v) in self.COLOR_HUE_RANGES.items():
            if cname in tokens:
                matched_color = True
                hue_ok = np.zeros((sh, sw), dtype=bool)
                for lo, hi in ranges:
                    hue_ok |= (hue >= lo) & (hue <= hi)
                mask_c = hue_ok & (sat >= min_s) & (val >= min_v)
                score += mask_c.astype(np.float32) * (0.6 + 0.4 * sat)

        if not matched_color:
            if "white" in tokens:
                matched_color = True
                score = ((sat < 0.18) & (val > 0.78)).astype(np.float32)
            elif "black" in tokens or "dark" in tokens:
                matched_color = True
                score = ((val < 0.20) & (sat < 0.45)).astype(np.float32)
            elif "silver" in tokens or "gray" in tokens or "grey" in tokens:
                matched_color = True
                # High-contrast neutral foreground compared to median background
                bg_v = float(np.median(val))
                score = ((sat < 0.20) & (np.abs(val - bg_v) > 0.16)).astype(np.float32)

        if not matched_color:
            # Generic color+luminance saliency against border/median background
            med_rgb = np.median(small.reshape(-1, 3), axis=0)
            diff = np.linalg.norm(small.astype(np.float32) - med_rgb, axis=-1) / 255.0
            score = np.clip((diff - 0.18) * 3.0, 0.0, 1.0)

        # Spatial bias from prompt keywords ("left", "right", "top", "bottom", "center")
        yy, xx = np.mgrid[0:sh, 0:sw]
        xn = xx / float(max(1, sw - 1))
        yn = yy / float(max(1, sh - 1))
        spatial_weight = np.ones((sh, sw), dtype=np.float32)
        if "left" in tokens:
            spatial_weight *= np.clip(1.3 - xn, 0.2, 1.3)
        elif "right" in tokens:
            spatial_weight *= np.clip(0.3 + xn, 0.2, 1.3)
        if "top" in tokens or "upper" in tokens:
            spatial_weight *= np.clip(1.3 - yn, 0.2, 1.3)
        elif "bottom" in tokens or "lower" in tokens:
            spatial_weight *= np.clip(0.3 + yn, 0.2, 1.3)
        if "center" in tokens or "middle" in tokens:
            dist_c = np.hypot(xn - 0.5, yn - 0.5)
            spatial_weight *= np.clip(1.2 - dist_c * 1.4, 0.2, 1.2)

        binary = (score > 0.35)
        binary = ndimage.binary_opening(binary, structure=np.ones((3, 3), dtype=bool))
        binary = ndimage.binary_closing(binary, structure=np.ones((3, 3), dtype=bool))
        labeled, n_comp = ndimage.label(binary)

        best_score = 0.0
        best_slice = None
        min_pixels = max(12, int(0.002 * sh * sw))
        max_pixels = int(0.75 * sh * sw)

        if n_comp > 0:
            slices = ndimage.find_objects(labeled)
            for idx, sl in enumerate(slices, start=1):
                if sl is None:
                    continue
                comp_mask = (labeled[sl] == idx)
                area = int(comp_mask.sum())
                if area < min_pixels or area > max_pixels:
                    continue
                comp_val = float((score[sl][comp_mask] * spatial_weight[sl][comp_mask]).mean())
                # Prefer strong, spatially aligned, non-speck components
                rank = comp_val * (min(area, 600) ** 0.25)
                if rank > best_score:
                    best_score = rank
                    best_slice = sl

        latency_ms = (time.perf_counter() - t0) * 1000.0
        if best_slice is None:
            return GroundingResult(
                present=False,
                bbox_norm=None,
                point_norm=None,
                confidence=0.0,
                source="offline-heuristic",
                timestamp_ms=timestamp_ms,
                latency_ms=latency_ms,
                raw_label="",
            )

        y1, y2 = best_slice[0].start / float(sh), best_slice[0].stop / float(sh)
        x1, x2 = best_slice[1].start / float(sw), best_slice[1].stop / float(sw)
        cx = 0.5 * (x1 + x2)
        cy = 0.5 * (y1 + y2)
        return GroundingResult(
            present=True,
            bbox_norm=[round(x1, 4), round(y1, 4), round(x2, 4), round(y2, 4)],
            point_norm=[round(cx, 4), round(cy, 4)],
            confidence=round(min(0.95, 0.55 + 0.15 * best_score), 3),
            source="offline-heuristic",
            timestamp_ms=timestamp_ms,
            latency_ms=latency_ms,
            raw_label=prompt[:48],
        )


class VisionGrounder:
    """
    Pluggable plain-English grounding adapter.
    Reads VISION_API_URL, VISION_API_KEY, VISION_MODEL, VISION_API_FORMAT from env / .env.
    """

    def __init__(
        self,
        api_url: Optional[str] = None,
        api_key: Optional[str] = None,
        model: Optional[str] = None,
        api_format: Optional[str] = None,
        mock_grounding: Optional[str | dict[str, Any]] = None,
        force_offline: bool = False,
        timeout_s: float = 12.0,
    ) -> None:
        load_dotenv_file()
        self.api_url = (api_url or os.getenv("VISION_API_URL", "")).strip()
        self.api_key = (api_key or os.getenv("VISION_API_KEY", "")).strip()
        self.model = (model or os.getenv("VISION_MODEL", "")).strip()
        self.api_format = (api_format or os.getenv("VISION_API_FORMAT", "auto")).strip().lower()
        self.force_offline = force_offline
        self.timeout_s = timeout_s
        self.local_grounder = LocalPromptGrounder()
        self.mock_payload: Any = self._load_mock(mock_grounding)
        self._http = httpx.Client(timeout=self.timeout_s)

    @staticmethod
    def _load_mock(mock_grounding: Optional[str | dict[str, Any]]) -> Any:
        if mock_grounding is None:
            return None
        if isinstance(mock_grounding, dict):
            return mock_grounding
        p = Path(mock_grounding)
        if p.is_file():
            return json.loads(p.read_text(encoding="utf-8"))
        return json.loads(mock_grounding)

    @property
    def is_live_api_configured(self) -> bool:
        return bool(not self.force_offline and self.api_key and (self.api_url or self.model))

    def _resolved_format(self) -> str:
        if self.api_format in ("openai", "gemini"):
            return self.api_format
        url_l = self.api_url.lower()
        model_l = self.model.lower()
        if "generativelanguage.googleapis.com" in url_l or "gemini" in model_l:
            return "gemini"
        return "openai"

    def _ground_mock(self, prompt: str, timestamp_ms: float) -> GroundingResult:
        t0 = time.perf_counter()
        data = self.mock_payload
        if isinstance(data, list):
            # Pick last entry whose timestamp_ms <= current timestamp_ms
            chosen = data[0]
            for item in data:
                if float(item.get("timestamp_ms", 0)) <= timestamp_ms:
                    chosen = item
            data = chosen
        present = bool(data.get("present", True))
        bbox = _clamp_box_norm(data.get("bbox_norm")) if present else None
        pt = data.get("point_norm")
        if present and bbox and not pt:
            pt = [0.5 * (bbox[0] + bbox[2]), 0.5 * (bbox[1] + bbox[3])]
        return GroundingResult(
            present=bool(present and bbox is not None),
            bbox_norm=bbox,
            point_norm=[float(pt[0]), float(pt[1])] if pt and len(pt) == 2 else None,
            confidence=float(data.get("confidence", 0.95)),
            source="mock-json",
            timestamp_ms=timestamp_ms,
            latency_ms=(time.perf_counter() - t0) * 1000.0,
            raw_label=str(data.get("label", prompt[:40])),
        )

    def _call_openai(self, frame_rgb: np.ndarray, prompt: str, timestamp_ms: float) -> GroundingResult:
        t0 = time.perf_counter()
        url = self.api_url or "https://api.openai.com/v1/chat/completions"
        model = self.model or "gpt-4o-mini"
        b64 = _encode_jpeg_b64(frame_rgb, max_dim=480, quality=72)
        payload = {
            "model": model,
            "temperature": 0.0,
            "max_tokens": 180,
            "messages": [
                {"role": "system", "content": GROUNDING_SYSTEM_PROMPT},
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": f"Locate object described as: {prompt}"},
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                    ],
                },
            ],
        }
        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json",
        }
        resp = self._http.post(url, headers=headers, json=payload)
        resp.raise_for_status()
        body = resp.json()

        text = body["choices"][0]["message"]["content"]
        parsed = _extract_json_object(text)
        present = bool(parsed.get("present", False))
        bbox = _clamp_box_norm(parsed.get("bbox_norm")) if present else None
        pt = parsed.get("point_norm")
        if present and bbox and (not isinstance(pt, list) or len(pt) != 2):
            pt = [0.5 * (bbox[0] + bbox[2]), 0.5 * (bbox[1] + bbox[3])]
        return GroundingResult(
            present=bool(present and bbox is not None),
            bbox_norm=bbox,
            point_norm=[float(pt[0]), float(pt[1])] if isinstance(pt, list) and len(pt) == 2 else None,
            confidence=float(parsed.get("confidence", 0.9 if present else 0.0)),
            source="vlm-openai",
            timestamp_ms=timestamp_ms,
            latency_ms=(time.perf_counter() - t0) * 1000.0,
            raw_label=str(parsed.get("label", "")),
        )

    def _call_gemini(self, frame_rgb: np.ndarray, prompt: str, timestamp_ms: float) -> GroundingResult:
        t0 = time.perf_counter()
        model = self.model or "gemini-2.5-flash"
        url = (
            self.api_url
            or f"https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent"
        )
        b64 = _encode_jpeg_b64(frame_rgb, max_dim=480, quality=72)
        gen_cfg: dict[str, Any] = {
            "temperature": 0.0,
            "responseMimeType": "application/json",
        }
        if "2.5" in model.lower() or "2.5" in url.lower():
            gen_cfg["thinkingConfig"] = {"thinkingBudget": 0}
        payload = {
            "systemInstruction": {"parts": [{"text": GROUNDING_SYSTEM_PROMPT}]},
            "contents": [
                {
                    "role": "user",
                    "parts": [
                        {"text": f"Locate object described as: {prompt}"},
                        {"inlineData": {"mimeType": "image/jpeg", "data": b64}},
                    ],
                }
            ],
            "generationConfig": gen_cfg,
        }
        headers = {
            "Content-Type": "application/json",
            "x-goog-api-key": self.api_key,
        }
        resp = self._http.post(url, headers=headers, json=payload)
        resp.raise_for_status()
        body = resp.json()

        parts = body["candidates"][0]["content"]["parts"]
        text = "".join(p.get("text", "") for p in parts)
        parsed = _extract_json_object(text)
        present = bool(parsed.get("present", False))
        bbox = _clamp_box_norm(parsed.get("bbox_norm")) if present else None
        pt = parsed.get("point_norm")
        if present and bbox and (not isinstance(pt, list) or len(pt) != 2):
            pt = [0.5 * (bbox[0] + bbox[2]), 0.5 * (bbox[1] + bbox[3])]
        return GroundingResult(
            present=bool(present and bbox is not None),
            bbox_norm=bbox,
            point_norm=[float(pt[0]), float(pt[1])] if isinstance(pt, list) and len(pt) == 2 else None,
            confidence=float(parsed.get("confidence", 0.9 if present else 0.0)),
            source="vlm-gemini",
            timestamp_ms=timestamp_ms,
            latency_ms=(time.perf_counter() - t0) * 1000.0,
            raw_label=str(parsed.get("label", "")),
        )

    def ground(self, frame_rgb: np.ndarray, prompt: str, timestamp_ms: float = 0.0) -> GroundingResult:
        """Synchronous single grounding call (invoked inside AsyncGroundingWorker)."""
        if self.mock_payload is not None:
            return self._ground_mock(prompt, timestamp_ms)
        if self.is_live_api_configured:
            try:
                fmt = self._resolved_format()
                if fmt == "gemini":
                    return self._call_gemini(frame_rgb, prompt, timestamp_ms)
                return self._call_openai(frame_rgb, prompt, timestamp_ms)
            except Exception as exc:
                # Safe non-crashing fallback if API rate-limits or errors mid-stream
                fallback = self.local_grounder.ground(frame_rgb, prompt, timestamp_ms)
                fallback.error = str(exc)
                return fallback
        return self.local_grounder.ground(frame_rgb, prompt, timestamp_ms)


class AsyncGroundingWorker:
    """
    Background worker thread ensuring the fast tracking loop NEVER blocks on VLM API I/O.
    Coalesces pending requests (latest frame wins) and tracks exact sync age in ms.
    """

    def __init__(self, grounder: VisionGrounder, min_interval_ms: float = 1200.0) -> None:
        self.grounder = grounder
        self.min_interval_ms = min_interval_ms
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._pending: Optional[tuple[np.ndarray, str, float]] = None
        self._latest_result: Optional[GroundingResult] = None
        self._consumed_seq: int = 0
        self._result_seq: int = 0
        self._last_submit_wall_ms: float = -1e9
        self._last_sync_wall_ms: Optional[float] = None
        self._busy: bool = False
        self._stop = False
        self._thread = threading.Thread(target=self._run_loop, name="AsyncGroundingWorker", daemon=True)
        self._thread.start()

    def _run_loop(self) -> None:
        while True:
            with self._cond:
                while self._pending is None and not self._stop:
                    self._cond.wait(timeout=0.1)
                if self._stop:
                    return
                frame_copy, prompt, ts_ms = self._pending
                self._pending = None
                self._busy = True

            result = self.grounder.ground(frame_copy, prompt, ts_ms)
            result.source_frame_rgb = frame_copy
            now_ms = time.perf_counter() * 1000.0

            with self._cond:
                self._latest_result = result
                self._result_seq += 1
                self._last_sync_wall_ms = now_ms
                self._busy = False
                self._cond.notify_all()

    def wait_for_initial_result(self, timeout_s: float = 8.0) -> bool:
        """Optionally wait before a batch video loop starts for frame-0 grounding."""
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while self._result_seq == 0 and not self._stop:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return False
                self._cond.wait(timeout=rem)
            return self._result_seq > 0

    def submit_if_ready(
        self,
        frame_rgb: np.ndarray,
        prompt: str,
        timestamp_ms: float,
        force: bool = False,
    ) -> bool:
        """Non-blocking submission of a keyframe for async VLM grounding."""
        now_ms = time.perf_counter() * 1000.0
        with self._cond:
            if self._busy and not force:
                return False
            if not force and (now_ms - self._last_submit_wall_ms) < self.min_interval_ms:
                return False
            self._pending = (frame_rgb.copy(), prompt, timestamp_ms)
            self._last_submit_wall_ms = now_ms
            self._cond.notify()
            return True

    def poll_new_result(self) -> Optional[GroundingResult]:
        """Return newest unconsumed GroundingResult if one arrived, else None."""
        with self._lock:
            if self._result_seq > self._consumed_seq and self._latest_result is not None:
                self._consumed_seq = self._result_seq
                return self._latest_result
            return None

    def sync_age_ms(self) -> Optional[float]:
        with self._lock:
            if self._last_sync_wall_ms is None:
                return None
            return round(time.perf_counter() * 1000.0 - self._last_sync_wall_ms, 2)

    def stop(self) -> None:
        with self._cond:
            self._stop = True
            self._cond.notify_all()
        self._thread.join(timeout=1.0)
