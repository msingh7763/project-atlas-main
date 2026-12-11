"""
PROJECT ATLAS (Level 3) — High-FPS Local Segmentation, Mask Processing & Tracking

Operates purely on CPU via NumPy + SciPy + Pillow (>= 15 FPS, typically 100+ FPS at 640x480).
Computes every spatial metric (centroid, AABB, OBB, orientation angle, area) directly from
the cleaned binary segmentation mask — never copied from a raw bounding box.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Optional

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

from grounder import AsyncGroundingWorker, GroundingResult, VisionGrounder


def _rgb_to_opponent(rgb: np.ndarray) -> np.ndarray:
    """
    Fast vectorized RGB -> opponent color space [L, C1, C2] in roughly [-1, 1] / [0, 1].
    Decorrelates luminance from red-green and yellow-blue chrominance.
    """
    arr = rgb.astype(np.float32) * (1.0 / 255.0)
    r = arr[..., 0]
    g = arr[..., 1]
    b = arr[..., 2]
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    c1 = (r - g) * 0.5 + 0.5  # [0, 1]
    c2 = (0.5 * (r + g) - b) * 0.5 + 0.5  # [0, 1]
    return np.stack([lum, c1, c2], axis=-1)


def extract_mask_geometry(mask: np.ndarray) -> dict[str, Any]:
    """
    Extract exact spatial geometry directly from a 2D boolean segmentation mask.

    Returns:
      area_px, area_pct, centroid_px, centroid_norm, bbox [x, y, w, h],
      orientation_deg (principal axis in (-90, 90]), obb {center, size, angle_deg, corners}.
    """
    h, w = mask.shape
    ys, xs = np.nonzero(mask)
    area_px = int(ys.size)
    if area_px == 0:
        return {
            "area_px": 0,
            "area_pct": 0.0,
            "centroid_px": None,
            "centroid_norm": None,
            "bbox": [0, 0, 0, 0],
            "orientation_deg": None,
            "obb": None,
        }

    xs_f = xs.astype(np.float64)
    ys_f = ys.astype(np.float64)
    cx = float(xs_f.mean())
    cy = float(ys_f.mean())

    x_min = int(xs.min())
    x_max = int(xs.max())
    y_min = int(ys.min())
    y_max = int(ys.max())
    bbox = [x_min, y_min, x_max - x_min + 1, y_max - y_min + 1]

    # 2nd-order central moments for principal axis orientation
    dx = xs_f - cx
    dy = ys_f - cy
    mu20 = float((dx * dx).mean())
    mu02 = float((dy * dy).mean())
    mu11 = float((dx * dy).mean())

    # Orientation of major axis in image coordinates (x right, y down)
    if abs(mu20 - mu02) < 1e-9 and abs(mu11) < 1e-9:
        theta_rad = 0.0
    else:
        theta_rad = 0.5 * math.atan2(2.0 * mu11, mu20 - mu02)

    orientation_deg = round(math.degrees(theta_rad), 3)

    # Oriented Bounding Box (OBB) along principal eigenvectors
    ct = math.cos(theta_rad)
    st = math.sin(theta_rad)
    u = dx * ct + dy * st
    v = -dx * st + dy * ct
    u_min, u_max = float(u.min()) - 0.5, float(u.max()) + 0.5
    v_min, v_max = float(v.min()) - 0.5, float(v.max()) + 0.5

    u_mid = 0.5 * (u_min + u_max)
    v_mid = 0.5 * (v_min + v_max)
    obb_cx = cx + u_mid * ct - v_mid * st
    obb_cy = cy + u_mid * st + v_mid * ct
    major_len = max(1.0, u_max - u_min)
    minor_len = max(1.0, v_max - v_min)

    local_corners = [
        (u_min, v_min),
        (u_max, v_min),
        (u_max, v_max),
        (u_min, v_max),
    ]
    corners = [
        [round(cx + cu * ct - cv * st, 2), round(cy + cu * st + cv * ct, 2)]
        for cu, cv in local_corners
    ]

    return {
        "area_px": area_px,
        "area_pct": round(100.0 * area_px / float(max(1, h * w)), 4),
        "centroid_px": [round(cx, 2), round(cy, 2)],
        "centroid_norm": [round(cx / float(w), 5), round(cy / float(h), 5)],
        "bbox": bbox,
        "orientation_deg": orientation_deg,
        "obb": {
            "center": [round(obb_cx, 2), round(obb_cy, 2)],
            "size": [round(major_len, 2), round(minor_len, 2)],
            "angle_deg": orientation_deg,
            "corners": corners,
        },
    }


@dataclass
class AppearanceModel:
    fg_mean: np.ndarray  # (3,) in opponent space
    fg_std: np.ndarray   # (3,)
    bg_mean: np.ndarray  # (3,)
    bg_std: np.ndarray   # (3,)
    chroma_llr: np.ndarray  # (16, 16) 2D C1-C2 log-likelihood ratio table
    ref_area_px: float
    ref_w: float
    ref_h: float

    @classmethod
    def fit(cls, frame_rgb: np.ndarray, bbox_xywh: list[int], fg_mask_hint: Optional[np.ndarray] = None) -> "AppearanceModel":
        h, w = frame_rgb.shape[:2]
        bx, by, bw, bh = bbox_xywh
        x1 = max(0, bx)
        y1 = max(0, by)
        x2 = min(w, bx + max(4, bw))
        y2 = min(h, by + max(4, bh))

        pad_x = max(16, int(0.55 * bw))
        pad_y = max(16, int(0.55 * bh))
        rx1 = max(0, x1 - pad_x)
        ry1 = max(0, y1 - pad_y)
        rx2 = min(w, x2 + pad_x)
        ry2 = min(h, y2 + pad_y)

        roi_opp = _rgb_to_opponent(frame_rgb[ry1:ry2, rx1:rx2])
        rh, rw = roi_opp.shape[:2]

        if fg_mask_hint is not None and fg_mask_hint[ry1:ry2, rx1:rx2].sum() >= 16:
            fg_sel = fg_mask_hint[ry1:ry2, rx1:rx2]
            bg_sel = ~ndimage.binary_dilation(fg_sel, structure=np.ones((7, 7), dtype=bool))
        else:
            # Elliptical core inside grounded bbox for foreground; surrounding ring for background
            yy, xx = np.mgrid[ry1:ry2, rx1:rx2]
            cx = 0.5 * (x1 + x2)
            cy = 0.5 * (y1 + y2)
            rx = max(2.0, 0.36 * (x2 - x1))
            ry = max(2.0, 0.36 * (y2 - y1))
            ell = ((xx - cx) / rx) ** 2 + ((yy - cy) / ry) ** 2
            fg_sel = ell <= 1.0
            bg_sel = (xx < x1 - 3) | (xx > x2 + 3) | (yy < y1 - 3) | (yy > y2 + 3)

        fg_pts = roi_opp[fg_sel]
        if fg_pts.shape[0] < 8:
            fg_pts = roi_opp[max(0, y1 - ry1):max(1, y2 - ry1), max(0, x1 - rx1):max(1, x2 - rx1)].reshape(-1, 3)
        bg_pts = roi_opp[bg_sel]
        if bg_pts.shape[0] < 16:
            bg_pts = roi_opp.reshape(-1, 3)

        fg_mean = fg_pts.mean(axis=0)
        fg_std = np.maximum(fg_pts.std(axis=0), np.array([0.055, 0.035, 0.035], dtype=np.float32))
        bg_mean = bg_pts.mean(axis=0)
        bg_std = np.maximum(bg_pts.std(axis=0), np.array([0.075, 0.045, 0.045], dtype=np.float32))

        # 16x16 C1-C2 chromaticity histogram log-likelihood ratio
        bins = 16
        fg_c1 = np.clip((fg_pts[:, 1] * bins).astype(np.int32), 0, bins - 1)
        fg_c2 = np.clip((fg_pts[:, 2] * bins).astype(np.int32), 0, bins - 1)
        bg_c1 = np.clip((bg_pts[:, 1] * bins).astype(np.int32), 0, bins - 1)
        bg_c2 = np.clip((bg_pts[:, 2] * bins).astype(np.int32), 0, bins - 1)

        fg_hist = np.ones((bins, bins), dtype=np.float32) * 0.5
        bg_hist = np.ones((bins, bins), dtype=np.float32) * 0.5
        np.add.at(fg_hist, (fg_c1, fg_c2), 1.0)
        np.add.at(bg_hist, (bg_c1, bg_c2), 1.0)
        fg_hist /= fg_hist.sum()
        bg_hist /= bg_hist.sum()
        chroma_llr = np.clip(np.log(fg_hist / bg_hist), -2.5, 3.5).astype(np.float32)

        return cls(
            fg_mean=fg_mean,
            fg_std=fg_std,
            bg_mean=bg_mean,
            bg_std=bg_std,
            chroma_llr=chroma_llr,
            ref_area_px=float(max(25, bw * bh * 0.65)),
            ref_w=float(max(8, bw)),
            ref_h=float(max(8, bh)),
        )

    def score_roi(self, roi_rgb: np.ndarray) -> np.ndarray:
        """Return per-pixel foreground-vs-background log-likelihood score map."""
        opp = _rgb_to_opponent(roi_rgb)
        # Gaussian Mahalanobis difference across [L, C1, C2]
        df = (opp - self.fg_mean) / self.fg_std
        db = (opp - self.bg_mean) / self.bg_std
        d2_fg = 0.45 * df[..., 0] ** 2 + df[..., 1] ** 2 + df[..., 2] ** 2
        d2_bg = 0.45 * db[..., 0] ** 2 + db[..., 1] ** 2 + db[..., 2] ** 2
        gauss_llr = 0.5 * (d2_bg - d2_fg)

        c1_idx = np.clip((opp[..., 1] * 16.0).astype(np.int32), 0, 15)
        c2_idx = np.clip((opp[..., 2] * 16.0).astype(np.int32), 0, 15)
        hist_llr = self.chroma_llr[c1_idx, c2_idx]

        return 0.65 * gauss_llr + 0.55 * hist_llr


class SegmenterTracker:
    """
    Hybrid non-blocking plain-English segmentation & tracking pipeline.
    Exposes `process_frame(frame_rgb, timestamp_ms, description) -> (result_dict, mask)`.
    """

    STRUCT_3 = np.ones((3, 3), dtype=bool)
    STRUCT_5 = np.ones((5, 5), dtype=bool)

    def __init__(
        self,
        grounder: Optional[VisionGrounder] = None,
        keyframe_interval_ms: float = 1500.0,
        grace_frames: int = 4,
    ) -> None:
        self.grounder = grounder or VisionGrounder()
        self.worker = AsyncGroundingWorker(self.grounder, min_interval_ms=min(800.0, keyframe_interval_ms))
        self.keyframe_interval_ms = keyframe_interval_ms
        self.grace_frames = grace_frames

        self.status = "REACQUIRING"  # TRACKING | REACQUIRING | LOST
        self.appearance: Optional[AppearanceModel] = None
        self.prev_centroid: Optional[tuple[float, float]] = None
        self.velocity_px_per_frame: tuple[float, float] = (0.0, 0.0)
        self.prev_bbox: Optional[list[int]] = None
        self.ema_area: Optional[float] = None
        self.miss_streak: int = 0
        self.reacquire_streak: int = 0
        self.frame_idx: int = 0
        self.last_ground_submit_ms: float = -1e9
        self.last_prompt: str = ""
        self._last_fps: float = 0.0

    def close(self) -> None:
        self.worker.stop()

    def _clean_and_pick_component(
        self,
        score_map: np.ndarray,
        pred_center_local: Optional[tuple[float, float]],
        expected_area: float,
        min_area_px: int,
        threshold: float = 0.45,
        spatial_sigma: Optional[float] = None,
    ) -> tuple[np.ndarray, float]:
        """Threshold, apply morphological open/close/fill_holes, and pick best connected component."""
        rh, rw = score_map.shape
        if pred_center_local is not None and spatial_sigma is not None:
            yy, xx = np.mgrid[0:rh, 0:rw]
            dist2 = (xx - pred_center_local[0]) ** 2 + (yy - pred_center_local[1]) ** 2
            prior = np.exp(-0.5 * dist2 / (spatial_sigma ** 2))
            combined = score_map + 0.9 * (prior - 0.35)
        else:
            combined = score_map

        raw_bin = combined > threshold
        if int(raw_bin.sum()) < min_area_px:
            return np.zeros((rh, rw), dtype=bool), 0.0

        cleaned = ndimage.binary_opening(raw_bin, structure=self.STRUCT_3)
        cleaned = ndimage.binary_closing(cleaned, structure=self.STRUCT_5)
        cleaned = ndimage.binary_fill_holes(cleaned)

        labeled, n_comp = ndimage.label(cleaned)
        if n_comp == 0:
            return np.zeros((rh, rw), dtype=bool), 0.0

        slices = ndimage.find_objects(labeled)
        best_rank = -1e9
        best_idx = -1
        best_score = 0.0

        for idx, sl in enumerate(slices, start=1):
            if sl is None:
                continue
            sub_mask = (labeled[sl] == idx)
            area = int(sub_mask.sum())
            if area < min_area_px:
                continue
            # Guard against extreme area explosion
            if expected_area > 0 and area > max(4.5 * expected_area, 0.65 * rh * rw):
                continue

            fg_conf = float(score_map[sl][sub_mask].mean())
            if fg_conf < 0.25:
                continue

            cy_loc = 0.5 * (sl[0].start + sl[0].stop)
            cx_loc = 0.5 * (sl[1].start + sl[1].stop)

            area_ratio = min(area, expected_area) / max(1.0, max(area, expected_area)) if expected_area > 0 else 1.0
            dist_penalty = 1.0
            if pred_center_local is not None:
                d = math.hypot(cx_loc - pred_center_local[0], cy_loc - pred_center_local[1])
                dist_penalty = math.exp(-d / max(45.0, math.sqrt(max(16.0, expected_area))))

            rank = fg_conf * (0.4 + 0.6 * area_ratio) * dist_penalty
            if rank > best_rank:
                best_rank = rank
                best_idx = idx
                best_score = fg_conf

        if best_idx < 0:
            return np.zeros((rh, rw), dtype=bool), 0.0

        return (labeled == best_idx), best_score

    def _segment_from_grounding(self, frame_rgb: np.ndarray, gr: GroundingResult) -> Optional[tuple[np.ndarray, list[int]]]:
        ref_frame = gr.source_frame_rgb if gr.source_frame_rgb is not None else frame_rgb
        rh, rw = ref_frame.shape[:2]
        h, w = frame_rgb.shape[:2]
        assert gr.bbox_norm is not None
        x1 = max(0, min(rw - 2, int(round(gr.bbox_norm[0] * rw))))
        y1 = max(0, min(rh - 2, int(round(gr.bbox_norm[1] * rh))))
        x2 = max(x1 + 2, min(rw, int(round(gr.bbox_norm[2] * rw))))
        y2 = max(y1 + 2, min(rh, int(round(gr.bbox_norm[3] * rh))))
        bbox_ref = [x1, y1, x2 - x1, y2 - y1]

        # Fit appearance model on the EXACT frame the VLM grounded (handles moving objects across API latency)
        model = AppearanceModel.fit(ref_frame, bbox_ref)

        pad_x = max(20, int(0.35 * bbox_ref[2]))
        pad_y = max(20, int(0.35 * bbox_ref[3]))
        rx1 = max(0, x1 - pad_x)
        ry1 = max(0, y1 - pad_y)
        rx2 = min(rw, x2 + pad_x)
        ry2 = min(rh, y2 + pad_y)

        ref_roi_scores = model.score_roi(ref_frame[ry1:ry2, rx1:rx2])
        cx_loc = 0.5 * (x1 + x2) - rx1
        cy_loc = 0.5 * (y1 + y2) - ry1
        sigma = max(18.0, 0.65 * max(bbox_ref[2], bbox_ref[3]))
        min_area = max(20, int(0.08 * bbox_ref[2] * bbox_ref[3]))

        ref_roi_mask, _ = self._clean_and_pick_component(
            ref_roi_scores,
            pred_center_local=(cx_loc, cy_loc),
            expected_area=float(bbox_ref[2] * bbox_ref[3] * 0.72),
            min_area_px=min_area,
            threshold=0.35,
            spatial_sigma=sigma,
        )
        if ref_roi_mask.sum() >= min_area:
            ref_full_mask = np.zeros((rh, rw), dtype=bool)
            ref_full_mask[ry1:ry2, rx1:rx2] = ref_roi_mask
            ref_geom = extract_mask_geometry(ref_full_mask)
            model = AppearanceModel.fit(ref_frame, ref_geom["bbox"], fg_mask_hint=ref_full_mask)
            model.ref_area_px = float(ref_geom["area_px"])
            model.ref_w = float(ref_geom["bbox"][2])
            model.ref_h = float(ref_geom["bbox"][3])

        self.appearance = model

        # Locate the segmented object in the CURRENT frame (local ROI first, then full-frame scan if moved)
        cx1 = max(0, min(w - 2, int(round(gr.bbox_norm[0] * w))))
        cy1 = max(0, min(h - 2, int(round(gr.bbox_norm[1] * h))))
        cx2 = max(cx1 + 2, min(w, int(round(gr.bbox_norm[2] * w))))
        cy2 = max(cy1 + 2, min(h, int(round(gr.bbox_norm[3] * h))))
        crx1 = max(0, cx1 - pad_x)
        cry1 = max(0, cy1 - pad_y)
        crx2 = min(w, cx2 + pad_x)
        cry2 = min(h, cy2 + pad_y)

        cur_scores = model.score_roi(frame_rgb[cry1:cry2, crx1:crx2])
        cur_mask, _ = self._clean_and_pick_component(
            cur_scores,
            pred_center_local=(0.5 * (cx1 + cx2) - crx1, 0.5 * (cy1 + cy2) - cry1),
            expected_area=model.ref_area_px,
            min_area_px=min_area,
            threshold=0.35,
            spatial_sigma=sigma,
        )
        if cur_mask.sum() >= min_area:
            full_mask = np.zeros((h, w), dtype=bool)
            full_mask[cry1:cry2, crx1:crx2] = cur_mask
            geom = extract_mask_geometry(full_mask)
            return full_mask, geom["bbox"]

        # Object moved during VLM latency: locate via full-frame appearance scan on current frame
        moved_mask = self._full_frame_appearance_scan(frame_rgb)
        if moved_mask is not None:
            geom = extract_mask_geometry(moved_mask)
            return moved_mask, geom["bbox"]
        return None

    def _track_local_roi(self, frame_rgb: np.ndarray) -> Optional[np.ndarray]:
        if self.appearance is None or self.prev_centroid is None or self.prev_bbox is None:
            return None

        h, w = frame_rgb.shape[:2]
        cx_pred = max(0.0, min(w - 1.0, self.prev_centroid[0] + self.velocity_px_per_frame[0]))
        cy_pred = max(0.0, min(h - 1.0, self.prev_centroid[1] + self.velocity_px_per_frame[1]))

        bw, bh = self.prev_bbox[2], self.prev_bbox[3]
        half_w = max(72, int(1.35 * max(bw, bh)))
        half_h = max(72, int(1.35 * max(bw, bh)))

        rx1 = max(0, int(cx_pred) - half_w)
        ry1 = max(0, int(cy_pred) - half_h)
        rx2 = min(w, int(cx_pred) + half_w)
        ry2 = min(h, int(cy_pred) + half_h)
        if rx2 <= rx1 + 8 or ry2 <= ry1 + 8:
            return None

        roi_scores = self.appearance.score_roi(frame_rgb[ry1:ry2, rx1:rx2])
        exp_area = self.ema_area or self.appearance.ref_area_px
        min_area = max(20, int(0.15 * exp_area))
        sigma = max(28.0, 0.9 * max(bw, bh))

        roi_mask, _ = self._clean_and_pick_component(
            roi_scores,
            pred_center_local=(cx_pred - rx1, cy_pred - ry1),
            expected_area=exp_area,
            min_area_px=min_area,
            threshold=0.45,
            spatial_sigma=sigma,
        )
        if roi_mask.sum() < min_area:
            return None

        full_mask = np.zeros((h, w), dtype=bool)
        full_mask[ry1:ry2, rx1:rx2] = roi_mask
        return full_mask

    def _full_frame_appearance_scan(self, frame_rgb: np.ndarray) -> Optional[np.ndarray]:
        """Fast 2x-downsampled full-frame scan for re-acquiring a previously seen object."""
        if self.appearance is None:
            return None
        h, w = frame_rgb.shape[:2]
        small = frame_rgb[::2, ::2]
        sh, sw = small.shape[:2]
        scores = self.appearance.score_roi(small)
        exp_area = (self.ema_area or self.appearance.ref_area_px) * 0.25
        min_area = max(8, int(0.15 * exp_area))

        small_mask, conf = self._clean_and_pick_component(
            scores,
            pred_center_local=None,
            expected_area=exp_area,
            min_area_px=min_area,
            threshold=0.65,
            spatial_sigma=None,
        )
        if small_mask.sum() < min_area or conf < 0.65:
            return None

        # Refine in full-res ROI around detected small bbox
        ys, xs = np.nonzero(small_mask)
        x1 = max(0, int(xs.min()) * 2 - 24)
        y1 = max(0, int(ys.min()) * 2 - 24)
        x2 = min(w, int(xs.max()) * 2 + 26)
        y2 = min(h, int(ys.max()) * 2 + 26)

        roi_scores = self.appearance.score_roi(frame_rgb[y1:y2, x1:x2])
        roi_mask, _ = self._clean_and_pick_component(
            roi_scores,
            pred_center_local=(0.5 * (x2 - x1), 0.5 * (y2 - y1)),
            expected_area=self.ema_area or self.appearance.ref_area_px,
            min_area_px=max(20, int(0.15 * (self.ema_area or self.appearance.ref_area_px))),
            threshold=0.50,
            spatial_sigma=max(32.0, 0.8 * max(self.appearance.ref_w, self.appearance.ref_h)),
        )
        if roi_mask.sum() < 20:
            return None
        full_mask = np.zeros((h, w), dtype=bool)
        full_mask[y1:y2, x1:x2] = roi_mask
        return full_mask

    def process_frame(
        self,
        frame_rgb: np.ndarray,
        timestamp_ms: float,
        description: str,
    ) -> tuple[dict[str, Any], np.ndarray]:
        """
        Core unified frame-processing API for both complete videos and live streams.
        Returns `(track_record_dict, binary_mask_bool_2d)`.
        """
        t_start = time.perf_counter()
        h, w = frame_rgb.shape[:2]

        if description != self.last_prompt:
            self.last_prompt = description
            self.status = "REACQUIRING"
            self.appearance = None
            self.prev_centroid = None
            self.ema_area = None
            self.worker.submit_if_ready(frame_rgb, description, timestamp_ms, force=True)

        # Submit async grounding on startup (if not already pre-grounded), when lost/reacquiring, or on keyframes
        need_startup = self.frame_idx == 0 and self.worker.sync_age_ms() is None
        need_reacquire = self.status in ("LOST", "REACQUIRING")
        need_refresh = (timestamp_ms - self.last_ground_submit_ms) >= self.keyframe_interval_ms
        if need_startup or need_reacquire or need_refresh:
            if self.worker.submit_if_ready(frame_rgb, description, timestamp_ms, force=need_startup):
                self.last_ground_submit_ms = timestamp_ms

        # Poll async grounding result (non-blocking)
        # Note: for offline/mock grounder on frame 0 only, allow tiny 15ms yield if needed so frame 0 initializes immediately
        new_grounding = self.worker.poll_new_result()
        if new_grounding is None and self.frame_idx == 0 and not self.grounder.is_live_api_configured:
            time.sleep(0.012)
            new_grounding = self.worker.poll_new_result()

        active_mask = np.zeros((h, w), dtype=bool)
        used_grounding = False

        if new_grounding is not None:
            if new_grounding.present and new_grounding.bbox_norm is not None:
                seg = self._segment_from_grounding(frame_rgb, new_grounding)
                if seg is not None:
                    active_mask, _ = seg
                    used_grounding = True
                    self.miss_streak = 0
                    self.status = "TRACKING"
            elif self.status != "TRACKING":
                # Grounder confirmed absent while not tracking locally
                self.status = "LOST"
                self.prev_centroid = None
                self.velocity_px_per_frame = (0.0, 0.0)
                self.miss_streak = self.grace_frames + 1

        if not used_grounding:
            if self.status == "TRACKING" or (self.status == "REACQUIRING" and self.miss_streak <= self.grace_frames and self.appearance is not None):
                local_mask = self._track_local_roi(frame_rgb)
                if local_mask is not None:
                    geom_cand = extract_mask_geometry(local_mask)
                    cx, cy = geom_cand["centroid_px"]
                    jump_ok = True
                    if self.prev_centroid is not None and self.prev_bbox is not None:
                        jump = math.hypot(cx - self.prev_centroid[0], cy - self.prev_centroid[1])
                        max_jump = max(90.0, 2.4 * max(self.prev_bbox[2], self.prev_bbox[3]))
                        if jump > max_jump:
                            jump_ok = False
                    area_ok = True
                    if self.ema_area is not None and self.ema_area > 0:
                        if geom_cand["area_px"] < 0.12 * self.ema_area or geom_cand["area_px"] > 4.5 * self.ema_area:
                            area_ok = False

                    if jump_ok and area_ok:
                        active_mask = local_mask
                        self.miss_streak = 0
                        self.status = "TRACKING"
                    else:
                        local_mask = None

                if local_mask is None:
                    self.miss_streak += 1
                    if self.miss_streak <= self.grace_frames:
                        self.status = "REACQUIRING"
                    else:
                        self.status = "LOST"
                        self.prev_centroid = None
                        self.velocity_px_per_frame = (0.0, 0.0)
            else:
                # Currently LOST (or REACQUIRING after grace): try fast full-frame re-acquisition
                reacq_mask = self._full_frame_appearance_scan(frame_rgb)
                if reacq_mask is not None:
                    active_mask = reacq_mask
                    self.reacquire_streak += 1
                    self.miss_streak = 0
                    self.status = "TRACKING" if self.reacquire_streak >= 2 else "REACQUIRING"
                else:
                    self.reacquire_streak = 0
                    self.status = "LOST"

        geom = extract_mask_geometry(active_mask)

        # Update temporal state & compute displacement/velocity
        disp_px = [0.0, 0.0]
        speed_px_s = 0.0
        if geom["area_px"] > 0 and geom["centroid_px"] is not None:
            cx, cy = geom["centroid_px"]
            if self.prev_centroid is not None:
                dx = cx - self.prev_centroid[0]
                dy = cy - self.prev_centroid[1]
                disp_px = [round(dx, 2), round(dy, 2)]
                # Damped alpha-beta velocity update
                vx_prev, vy_prev = self.velocity_px_per_frame
                self.velocity_px_per_frame = (
                    max(-45.0, min(45.0, 0.55 * dx + 0.45 * vx_prev)),
                    max(-45.0, min(45.0, 0.55 * dy + 0.45 * vy_prev)),
                )
                dt_s = max(1e-3, 1.0 / max(1.0, self._last_fps or 30.0))
                speed_px_s = round(math.hypot(dx, dy) / dt_s, 2)
            self.prev_centroid = (cx, cy)
            self.prev_bbox = geom["bbox"]
            self.ema_area = (
                float(geom["area_px"])
                if self.ema_area is None
                else 0.8 * self.ema_area + 0.2 * float(geom["area_px"])
            )
            if self.status == "TRACKING":
                self.reacquire_streak = 0

        elapsed_s = max(1e-6, time.perf_counter() - t_start)
        fps_inst = round(1.0 / elapsed_s, 2)
        self._last_fps = fps_inst

        record = {
            "frame_idx": self.frame_idx,
            "timestamp_ms": round(float(timestamp_ms), 2),
            "status": self.status,
            "centroid_px": geom["centroid_px"],
            "centroid_norm": geom["centroid_norm"],
            "bbox": geom["bbox"],
            "orientation_deg": geom["orientation_deg"],
            "obb": geom["obb"],
            "area_px": geom["area_px"],
            "area_pct": geom["area_pct"],
            "displacement_px": disp_px,
            "velocity_px_s": speed_px_s,
            "fps_instant": fps_inst,
            "vlm_sync_age_ms": self.worker.sync_age_ms(),
        }

        self.frame_idx += 1
        return record, active_mask


def render_overlay(frame_rgb: np.ndarray, record: dict[str, Any], mask: np.ndarray) -> np.ndarray:
    """
    Draw semi-transparent segmentation mask, cleaned contour, centroid crosshair,
    principal-axis orientation arrow, OBB/AABB, status badge, and live FPS counter.
    """
    out = frame_rgb.copy()
    status = record["status"]

    if status == "TRACKING":
        tint = np.array([30, 220, 110], dtype=np.float32)
        badge_rgb = (24, 175, 85)
    elif status == "REACQUIRING":
        tint = np.array([245, 180, 40], dtype=np.float32)
        badge_rgb = (210, 145, 20)
    else:
        tint = np.array([235, 65, 65], dtype=np.float32)
        badge_rgb = (195, 45, 45)

    if mask is not None and mask.any():
        # Semi-transparent mask fill
        out[mask] = np.clip(out[mask].astype(np.float32) * 0.58 + tint * 0.42, 0, 255).astype(np.uint8)
        # Cleaned binary contour via morphological erosion difference
        eroded = ndimage.binary_erosion(mask, structure=np.ones((3, 3), dtype=bool))
        contour = mask & (~eroded)
        out[contour] = (255, 255, 255)

    img = Image.fromarray(out, mode="RGB")
    draw = ImageDraw.Draw(img)

    if record["area_px"] > 0 and record["centroid_px"] is not None:
        bx, by, bw, bh = record["bbox"]
        draw.rectangle([bx, by, bx + bw, by + bh], outline=(0, 230, 255), width=2)

        obb = record.get("obb")
        if obb and obb.get("corners"):
            pts = [tuple(c) for c in obb["corners"]]
            draw.polygon(pts, outline=(255, 220, 40), width=2)

        cx, cy = record["centroid_px"]
        draw.line([(cx - 10, cy), (cx + 10, cy)], fill=(255, 60, 60), width=2)
        draw.line([(cx, cy - 10), (cx, cy + 10)], fill=(255, 60, 60), width=2)
        draw.ellipse([(cx - 4, cy - 4), (cx + 4, cy + 4)], outline=(255, 255, 255), width=2)

        if record["orientation_deg"] is not None:
            ang = math.radians(record["orientation_deg"])
            arrow_len = max(24.0, 0.45 * max(bw, bh))
            ex = cx + arrow_len * math.cos(ang)
            ey = cy + arrow_len * math.sin(ang)
            draw.line([(cx, cy), (ex, ey)], fill=(255, 240, 60), width=3)
            # Arrowhead
            for side in (-2.5, 2.5):
                hx = ex + 8.0 * math.cos(ang + side)
                hy = ey + 8.0 * math.sin(ang + side)
                draw.line([(ex, ey), (hx, hy)], fill=(255, 240, 60), width=2)

    # Status badge + live FPS HUD
    sync_txt = f"{record['vlm_sync_age_ms']:.0f}ms" if record["vlm_sync_age_ms"] is not None else "pending"
    hud = (
        f" {status} | FPS: {record['fps_instant']:.1f} | "
        f"Area: {record['area_px']}px | VLM age: {sync_txt} "
    )
    draw.rectangle([8, 8, min(img.width - 8, 8 + len(hud) * 6 + 12), 30], fill=badge_rgb)
    draw.text((14, 13), hud, fill=(255, 255, 255))

    return np.asarray(img)
