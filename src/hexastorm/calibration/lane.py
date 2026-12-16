"""Automated flatbed-scan lane, scale, and bidirectional alignment calibration."""

from __future__ import annotations

import json
import logging
import math
from collections import deque
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import fire
import matplotlib
import numpy as np
from PIL import Image

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from ..config import DEFAULT_LANE_CALIBRATION, PlatformConfig
from ..exposure.esp32_client import (
    Esp32WebClient,
    format_lane_calibration_summary,
)

logger = logging.getLogger(__name__)


def _resolve_dpi(im: Image.Image, dpi: float | None) -> float:
    if dpi is not None:
        val = float(dpi)
        if val <= 0:
            raise ValueError(f"dpi must be positive, got {dpi}")
        return val
    raw_dpi = im.info.get("dpi")
    if isinstance(raw_dpi, (tuple, list)) and len(raw_dpi) >= 1:
        val = float(raw_dpi[0])
        if val > 0:
            return val
    elif isinstance(raw_dpi, (int, float)) and raw_dpi > 0:
        return float(raw_dpi)
    raise ValueError(
        "Scan image has no DPI metadata; pass dpi=... explicitly (e.g. --dpi=2400)"
    )


def _box_sum_2d(arr: np.ndarray, radius: int) -> np.ndarray:
    """Fast 2D box sum over (2*radius+1)^2 window via cumulative sums."""
    h, w = arr.shape
    r = max(0, int(radius))
    if r == 0:
        return arr.astype(np.float64, copy=True)
    padded = np.pad(arr.astype(np.float64), ((r, r), (r, r)), mode="edge")
    cs = np.zeros((padded.shape[0] + 1, padded.shape[1] + 1), dtype=np.float64)
    np.cumsum(padded, axis=0, out=cs[1:, 1:])
    np.cumsum(cs[1:, 1:], axis=1, out=cs[1:, 1:])
    k = 2 * r + 1
    return cs[k : k + h, k : k + w] - cs[:h, k : k + w] - cs[k : k + h, :w] + cs[:h, :w]


def _largest_component_mask(binary: np.ndarray) -> np.ndarray:
    """Return boolean mask of the largest 4-connected True region."""
    h, w = binary.shape
    visited = np.zeros((h, w), dtype=bool)
    best_pixels: list[tuple[int, int]] = []

    ys, xs = np.where(binary)
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if visited[sy, sx]:
            continue
        visited[sy, sx] = True
        q = deque([(sy, sx)])
        comp: list[tuple[int, int]] = []
        while q:
            y, x = q.popleft()
            comp.append((y, x))
            if y > 0 and binary[y - 1, x] and not visited[y - 1, x]:
                visited[y - 1, x] = True
                q.append((y - 1, x))
            if y + 1 < h and binary[y + 1, x] and not visited[y + 1, x]:
                visited[y + 1, x] = True
                q.append((y + 1, x))
            if x > 0 and binary[y, x - 1] and not visited[y, x - 1]:
                visited[y, x - 1] = True
                q.append((y, x - 1))
            if x + 1 < w and binary[y, x + 1] and not visited[y, x + 1]:
                visited[y, x + 1] = True
                q.append((y, x + 1))
        if len(comp) > len(best_pixels):
            best_pixels = comp

    out = np.zeros((h, w), dtype=bool)
    if best_pixels:
        idx = np.array(best_pixels, dtype=np.intp)
        out[idx[:, 0], idx[:, 1]] = True
    return out


def _compute_substrate_mask(r_ds: np.ndarray, mm_per_px_ds: float) -> np.ndarray:
    """Isolate interior of blue photoresist paper when scanned on a white bed."""
    bright_frac = float(np.mean(r_ds > 225.0))
    sub_frac = float(np.mean(r_ds < 215.0))
    if bright_frac < 0.03 or sub_frac < 0.05:
        return np.ones_like(r_ds, dtype=bool)

    h, w = r_ds.shape
    sub_ds = max(1, int(math.ceil(max(h, w) / 280.0)))
    r_coarse = r_ds[::sub_ds, ::sub_ds]
    comp_coarse = _largest_component_mask(r_coarse < 215.0)
    if not np.any(comp_coarse):
        return np.ones_like(r_ds, dtype=bool)

    comp_up = np.repeat(np.repeat(comp_coarse, sub_ds, axis=0), sub_ds, axis=1)[:h, :w]
    mask = comp_up & (r_ds < 220.0)
    erode_r = max(1, int(round(0.45 / mm_per_px_ds)))
    win_area = float((2 * erode_r + 1) ** 2)
    eroded = _box_sum_2d(mask.astype(np.float64), erode_r) >= (win_area - 0.5)
    return eroded if np.any(eroded) else mask


def detect_circles(
    image_or_path: str | Path | Image.Image | np.ndarray,
    dpi: float | None = None,
    circle_diameter_mm: float = 0.8,
    origin_diameter_mm: float = 1.4,
) -> dict[str, Any]:
    """Detect exposed calibration circles in a scan image to sub-pixel precision."""
    if isinstance(image_or_path, (str, Path)):
        im = Image.open(image_or_path)
        eff_dpi = _resolve_dpi(im, dpi)
        arr = np.asarray(im.convert("RGB"), dtype=np.float64)
    elif isinstance(image_or_path, Image.Image):
        eff_dpi = _resolve_dpi(image_or_path, dpi)
        arr = np.asarray(image_or_path.convert("RGB"), dtype=np.float64)
    else:
        if dpi is None:
            raise ValueError("dpi must be provided when passing a numpy array")
        eff_dpi = float(dpi)
        raw_arr = np.asarray(image_or_path, dtype=np.float64)
        arr = raw_arr if raw_arr.ndim == 3 else np.repeat(raw_arr[:, :, None], 3, axis=2)

    r = arr[:, :, 0]
    h, w = r.shape
    mm_per_px = 25.4 / eff_dpi

    ds = max(1, int(round(eff_dpi / 800.0)))
    h_ds, w_ds = h // ds, w // ds
    if ds > 1:
        r_ds = r[: h_ds * ds, : w_ds * ds].reshape(h_ds, ds, w_ds, ds).mean(axis=(1, 3))
    else:
        r_ds = r.copy()
    mm_per_px_ds = mm_per_px * ds

    sub_mask = _compute_substrate_mask(r_ds, mm_per_px_ds)
    bg_rad = max(8, int(round(1.6 / mm_per_px_ds)))

    valid = sub_mask.astype(np.float64)
    cnt = np.maximum(_box_sum_2d(valid, bg_rad), 1.0)
    local_bg = _box_sum_2d(r_ds * valid, bg_rad) / cnt
    dark = np.clip(local_bg - r_ds, 0.0, None) * sub_mask

    # Second pass removes dark circle pixels from local background estimate
    sub_vals = dark[sub_mask]
    p995 = float(np.percentile(sub_vals, 99.5)) if sub_vals.size else 0.0
    if p995 > 4.0:
        clean = sub_mask & (dark < 0.25 * p995)
        cnt2 = _box_sum_2d(clean.astype(np.float64), bg_rad)
        bg2 = _box_sum_2d(r_ds * clean, bg_rad) / np.maximum(cnt2, 1.0)
        local_bg = np.where(cnt2 > 10.0, bg2, local_bg)
        dark = np.clip(local_bg - r_ds, 0.0, None) * sub_mask
        sub_vals = dark[sub_mask]
        p995 = float(np.percentile(sub_vals, 99.5)) if sub_vals.size else 0.0

    thr = max(5.0, 0.35 * p995)
    binary = (dark > thr) & sub_mask

    min_area_mm2 = 0.20 * math.pi * (0.5 * circle_diameter_mm) ** 2
    max_area_mm2 = 3.0 * math.pi * (0.5 * origin_diameter_mm) ** 2
    min_blob_px = max(4, int(round(min_area_mm2 / (mm_per_px_ds**2))))
    max_blob_px = max(min_blob_px + 10, int(round(max_area_mm2 / (mm_per_px_ds**2))))

    visited = np.zeros_like(binary, dtype=bool)
    ys, xs = np.where(binary)
    candidates: list[tuple[float, float, float]] = []
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if visited[sy, sx]:
            continue
        visited[sy, sx] = True
        q = deque([(sy, sx)])
        pts_y: list[int] = []
        pts_x: list[int] = []
        while q:
            y, x = q.popleft()
            pts_y.append(y)
            pts_x.append(x)
            if y > 0 and binary[y - 1, x] and not visited[y - 1, x]:
                visited[y - 1, x] = True
                q.append((y - 1, x))
            if y + 1 < h_ds and binary[y + 1, x] and not visited[y + 1, x]:
                visited[y + 1, x] = True
                q.append((y + 1, x))
            if x > 0 and binary[y, x - 1] and not visited[y, x - 1]:
                visited[y, x - 1] = True
                q.append((y, x - 1))
            if x + 1 < w_ds and binary[y, x + 1] and not visited[y, x + 1]:
                visited[y, x + 1] = True
                q.append((y, x + 1))

        n_px = len(pts_y)
        if n_px < min_blob_px or n_px > max_blob_px:
            continue
        bw = (max(pts_x) - min(pts_x) + 1)
        bh = (max(pts_y) - min(pts_y) + 1)
        aspect = max(bw, bh) / max(1, min(bw, bh))
        if aspect > 2.2:
            continue
        cx_ds = float(np.mean(pts_x))
        cy_ds = float(np.mean(pts_y))
        est_r_mm = math.sqrt((n_px * (mm_per_px_ds**2)) / math.pi)
        candidates.append(((cx_ds + 0.5) * ds, (cy_ds + 0.5) * ds, est_r_mm))

    # Full-resolution sub-pixel refinement
    detections: list[dict[str, float]] = []
    for cx_init, cy_init, est_r_mm in candidates:
        half_px = max(8, int(round(1.65 * max(est_r_mm, 0.45) / mm_per_px)))
        x0 = max(0, int(round(cx_init)) - half_px)
        x1 = min(w, int(round(cx_init)) + half_px + 1)
        y0 = max(0, int(round(cy_init)) - half_px)
        y1 = min(h, int(round(cy_init)) + half_px + 1)
        patch = r[y0:y1, x0:x1]
        if patch.shape[0] < 6 or patch.shape[1] < 6:
            continue

        border = np.concatenate(
            [patch[0, :], patch[-1, :], patch[1:-1, 0], patch[1:-1, -1]]
        )
        bg_ring = float(np.median(border))
        p_dark = np.clip(bg_ring - patch, 0.0, None)
        peak = float(np.percentile(p_dark, 98.0))
        if peak < 5.0:
            continue

        weights = np.clip(p_dark - 0.30 * peak, 0.0, None)
        w_sum = float(np.sum(weights))
        if w_sum <= 0.0:
            continue
        py, px = np.mgrid[y0:y1, x0:x1]
        cx_px = float(np.sum(px * weights) / w_sum)
        cy_px = float(np.sum(py * weights) / w_sum)
        area_mm2 = float(np.sum(p_dark > 0.42 * peak)) * (mm_per_px**2)
        if area_mm2 < min_area_mm2 or area_mm2 > max_area_mm2:
            continue
        diam_mm = 2.0 * math.sqrt(area_mm2 / math.pi)
        detections.append(
            {
                "x_mm": cx_px * mm_per_px,
                "y_mm": cy_px * mm_per_px,
                "cx_px": cx_px,
                "cy_px": cy_px,
                "area_mm2": area_mm2,
                "diam_mm": diam_mm,
                "peak_dark": peak,
            }
        )

    # Deduplicate detections closer than 0.5 * circle_diameter_mm
    min_sep = 0.5 * circle_diameter_mm
    deduped: list[dict[str, float]] = []
    for det in sorted(detections, key=lambda d: d["area_mm2"], reverse=True):
        if all(
            math.hypot(det["x_mm"] - k["x_mm"], det["y_mm"] - k["y_mm"]) >= min_sep
            for k in deduped
        ):
            deduped.append(det)

    return {
        "detections": deduped,
        "dpi": eff_dpi,
        "mm_per_px": mm_per_px,
        "image_size": (w, h),
        "r_channel": r,
    }


def _estimate_lattice_phase(vals: np.ndarray, step: float) -> float:
    """Find robust start coordinate offset modulo ``step``."""
    rems = np.mod(vals, step)
    ang = (2.0 * math.pi / step) * rems
    mean_ang = math.atan2(float(np.mean(np.sin(ang))), float(np.mean(np.cos(ang))))
    if mean_ang < 0:
        mean_ang += 2.0 * math.pi
    phase = mean_ang * step / (2.0 * math.pi)
    shifted = np.rint((vals - phase) / step) * step + phase
    residuals = vals - shifted
    phase += float(np.median(residuals))
    idx_min = int(np.min(np.rint((vals - phase) / step)))
    return phase + idx_min * step


def index_circle_grid(
    detections: list[dict[str, float]],
    num_lanes: int = 5,
    rows: int = 4,
    nominal_lanewidth_mm: float = 5.5975,
    row_spacing_mm: float = 5.0,
) -> dict[str, Any]:
    """Rotate arbitrary-angle detections into stage-aligned (col, row) coordinates."""
    if len(detections) < 6:
        raise ValueError(
            f"Too few circles detected ({len(detections)}); expected ~{2 * num_lanes * rows}"
        )

    # Right-handed Cartesian coordinates (y upward) so 2D scan rotation is proper SO(2)
    pts = np.array([[d["x_mm"], -d["y_mm"]] for d in detections], dtype=np.float64)
    areas = np.array([d["area_mm2"] for d in detections], dtype=np.float64)

    # 1. Estimate scan-axis angle from intra/inter-lane horizontal neighbor vectors (~0.5*L)
    du_nom = 0.5 * nominal_lanewidth_mm
    d_lo = 0.30 * nominal_lanewidth_mm
    d_hi = 0.70 * nominal_lanewidth_mm
    diff_mat = pts[None, :, :] - pts[:, None, :]
    dists = np.hypot(diff_mat[:, :, 0], diff_mat[:, :, 1])
    mask_u = (dists > d_lo) & (dists < d_hi)
    if np.sum(mask_u) >= 4:
        vecs = diff_mat[mask_u]
        angles = np.arctan2(vecs[:, 1], vecs[:, 0])
        theta_u = 0.5 * math.atan2(
            float(np.sum(np.sin(2.0 * angles))), float(np.sum(np.cos(2.0 * angles)))
        )
    else:
        # Fallback: 4-fold lattice orientation from nearest neighbors
        np.fill_diagonal(dists, 1e9)
        nn_idx = np.argmin(dists, axis=1)
        vecs = pts[nn_idx] - pts
        angles = np.arctan2(vecs[:, 1], vecs[:, 0])
        theta_u = 0.25 * math.atan2(
            float(np.sum(np.sin(4.0 * angles))), float(np.sum(np.cos(4.0 * angles)))
        )

    def _rotate(xy: np.ndarray, angle_rad: float) -> np.ndarray:
        c, s = math.cos(angle_rad), math.sin(angle_rad)
        return np.column_stack((c * xy[:, 0] - s * xy[:, 1], s * xy[:, 0] + c * xy[:, 1]))

    def _try_assign(ang: float) -> tuple[dict[tuple[int, int], int], np.ndarray, float]:
        rot = _rotate(pts, -ang)
        u_vals, v_vals = rot[:, 0], rot[:, 1]

        # Estimate actual column pitch around du_nom
        u_diffs = np.abs(u_vals[None, :] - u_vals[:, None])
        u_near = u_diffs[(u_diffs > 0.65 * du_nom) & (u_diffs < 1.35 * du_nom)]
        du_est = float(np.median(u_near)) if u_near.size else du_nom

        v_diffs = np.abs(v_vals[None, :] - v_vals[:, None])
        v_near = v_diffs[
            (v_diffs > 0.65 * row_spacing_mm) & (v_diffs < 1.35 * row_spacing_mm)
        ]
        dv_est = float(np.median(v_near)) if v_near.size else row_spacing_mm

        u0 = _estimate_lattice_phase(u_vals, du_est)
        v0 = _estimate_lattice_phase(v_vals, dv_est)

        cols_i = np.rint((u_vals - u0) / du_est).astype(int)
        rows_i = np.rint((v_vals - v0) / dv_est).astype(int)
        tol = 0.30 * min(du_est, dv_est)

        matched: dict[tuple[int, int], int] = {}
        best_dist: dict[tuple[int, int], float] = {}
        n_cols = 2 * num_lanes
        for idx in range(len(detections)):
            c_i, r_i = int(cols_i[idx]), int(rows_i[idx])
            if not (0 <= c_i < n_cols and 0 <= r_i < rows):
                continue
            err = math.hypot(
                u_vals[idx] - (u0 + c_i * du_est), v_vals[idx] - (v0 + r_i * dv_est)
            )
            if err <= tol:
                key = (c_i, r_i)
                if key not in best_dist or err < best_dist[key]:
                    best_dist[key] = err
                    matched[key] = idx
        score = float(len(matched)) - 0.01 * sum(best_dist.values())
        return matched, rot, score

    # Try theta_u and theta_u + 90 deg in case aspect/spacing swapped axes
    cand_a = _try_assign(theta_u)
    cand_b = _try_assign(theta_u + 0.5 * math.pi)
    if cand_b[2] > cand_a[2]:
        matched, rot_pts, _ = cand_b
        base_angle = theta_u + 0.5 * math.pi
    else:
        matched, rot_pts, _ = cand_a
        base_angle = theta_u

    n_cols = 2 * num_lanes
    expected_total = n_cols * rows
    if len(matched) < max(6, expected_total // 2):
        raise ValueError(
            f"Could only index {len(matched)}/{expected_total} circles onto {n_cols}x{rows} grid"
        )

    # 2. Disambiguate 0 vs 180 deg using the enlarged origin fiducial
    largest_key = max(matched, key=lambda k: areas[matched[k]])
    med_area = float(np.median([areas[i] for i in matched.values()]))
    if areas[matched[largest_key]] < 1.35 * med_area:
        raise ValueError(
            "Origin fiducial circle is not clearly distinguishable from standard circles"
        )

    if largest_key == (0, 0):
        pass
    elif largest_key == (n_cols - 1, rows - 1):
        rot_pts = -rot_pts
        base_angle += math.pi
        matched = {
            (n_cols - 1 - c_i, rows - 1 - r_i): idx
            for (c_i, r_i), idx in matched.items()
        }
    elif largest_key in ((0, rows - 1), (n_cols - 1, 0)):
        raise ValueError(
            f"Origin fiducial detected at mirrored corner {largest_key}; scan appears flipped"
        )
    else:
        raise ValueError(
            f"Origin fiducial detected at interior node {largest_key}; grid indexing misaligned"
        )

    # 3. Align strictly to the physical stage axis (+V) by fitting column slopes
    dv_sum = 0.0
    du_dv_sum = 0.0
    dv2_sum = 0.0
    for c_i in range(n_cols):
        col_indices = [matched[(c_i, r_i)] for r_i in range(rows) if (c_i, r_i) in matched]
        if len(col_indices) < 2:
            continue
        col_xy = rot_pts[col_indices]
        du_c = col_xy[:, 0] - np.mean(col_xy[:, 0])
        dv_c = col_xy[:, 1] - np.mean(col_xy[:, 1])
        du_dv_sum += float(np.sum(du_c * dv_c))
        dv2_sum += float(np.sum(dv_c * dv_c))
        dv_sum += float(np.ptp(col_xy[:, 1]))

    if dv2_sum <= 1e-9 or dv_sum <= 0.0:
        raise ValueError("Failed to determine stage-axis orientation from grid columns")

    m_stage = du_dv_sum / dv2_sum
    phi_stage = math.atan(m_stage)
    aligned_pts = _rotate(rot_pts, phi_stage)
    total_rot_rad = base_angle - phi_stage

    grid_uv = {
        key: (float(aligned_pts[idx, 0]), float(aligned_pts[idx, 1]))
        for key, idx in matched.items()
    }
    return {
        "grid_uv": grid_uv,
        "matched": matched,
        "num_lanes": num_lanes,
        "rows": rows,
        "rotation_deg": math.degrees(total_rot_rad) % 360.0,
    }


def fit_lane_calibration(
    grid_uv: dict[tuple[int, int], tuple[float, float]],
    num_lanes: int = 5,
    rows: int = 4,
    nominal_lanewidth_mm: float = 5.5975,
    row_spacing_mm: float = 5.0,
    prior_lanes: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Fit all 5 lane/scale/tilt/bidirectional errors and compute updated calibration."""
    prior = dict(DEFAULT_LANE_CALIBRATION)
    if prior_lanes:
        for key in DEFAULT_LANE_CALIBRATION:
            if key in prior_lanes:
                prior[key] = float(prior_lanes[key])

    n_cols = 2 * num_lanes

    # 1. Stage step scale from column slopes V vs v_nom
    col_slopes: list[float] = []
    for c_i in range(n_cols):
        pts_c = [
            ((r_i + 1) * row_spacing_mm, grid_uv[(c_i, r_i)][1])
            for r_i in range(rows)
            if (c_i, r_i) in grid_uv
        ]
        if len(pts_c) >= 2:
            v_nom_c = np.array([p[0] for p in pts_c], dtype=np.float64)
            v_meas_c = np.array([p[1] for p in pts_c], dtype=np.float64)
            vn = v_nom_c - np.mean(v_nom_c)
            vm = v_meas_c - np.mean(v_meas_c)
            col_slopes.append(float(np.sum(vn * vm) / np.sum(vn * vn)))
    if not col_slopes:
        raise ValueError("Insufficient rows to estimate stage step scale")
    step_scale_err = float(np.median(col_slopes))

    # 2. Optical scan scale & intra-lane tilt from pairs within each lane
    du_intra: list[float] = []
    intra_slopes: list[float] = []
    for lane in range(num_lanes):
        c0, c1 = 2 * lane, 2 * lane + 1
        for r_i in range(rows):
            if (c0, r_i) in grid_uv and (c1, r_i) in grid_uv:
                u0, v0 = grid_uv[(c0, r_i)]
                u1, v1 = grid_uv[(c1, r_i)]
                du = u1 - u0
                if abs(du) > 1e-6:
                    du_intra.append(du)
                    intra_slopes.append((v1 - v0) / du)
    if not du_intra:
        raise ValueError("Insufficient intra-lane pairs to estimate optical scan scale")

    scan_scale_err = float(np.median(du_intra)) / (0.5 * nominal_lanewidth_mm)
    l_opt_phys = scan_scale_err * nominal_lanewidth_mm
    m_intra = float(np.median(intra_slopes))
    delta_tilt_deg = math.degrees(math.atan(m_intra))

    # 3. Lane-to-lane seam gap (positive = gap between lanes, negative = overlap)
    du_inter: list[float] = []
    for lane in range(num_lanes - 1):
        c_right = 2 * lane + 1
        c_next_left = 2 * (lane + 1)
        for r_i in range(rows):
            if (c_right, r_i) in grid_uv and (c_next_left, r_i) in grid_uv:
                du_inter.append(
                    grid_uv[(c_next_left, r_i)][0] - grid_uv[(c_right, r_i)][0]
                )
    if not du_inter:
        raise ValueError("Insufficient inter-lane pairs to estimate seam offset")
    du_inter_med = float(np.median(du_inter))
    seam_gap_mm = du_inter_med - 0.5 * l_opt_phys
    stage_step_phys = du_inter_med + 0.5 * l_opt_phys
    stage_step_err_mm = stage_step_phys - (
        nominal_lanewidth_mm + prior["seam_offset_mm"]
    )

    # 4. Bidirectional V offset between even (forward) and odd (backward) lanes
    lane_indices: list[int] = []
    lane_res_v: list[float] = []
    for lane in range(num_lanes):
        vals: list[float] = []
        for sub in (0, 1):
            c_i = 2 * lane + sub
            u_local_nom = (sub - 0.5) * 0.5 * l_opt_phys
            for r_i in range(rows):
                if (c_i, r_i) in grid_uv:
                    v_nom = (r_i + 1) * row_spacing_mm
                    v_meas = grid_uv[(c_i, r_i)][1]
                    vals.append(
                        v_meas - step_scale_err * v_nom - m_intra * u_local_nom
                    )
        if vals:
            lane_indices.append(lane)
            lane_res_v.append(float(np.mean(vals)))

    if len(lane_indices) < 3:
        raise ValueError("Need at least 3 lanes to separate bidirectional Y offset")
    k_arr = np.array(lane_indices, dtype=np.float64)
    A = np.column_stack([np.ones_like(k_arr), k_arr, np.mod(k_arr, 2.0)])
    coef, *_ = np.linalg.lstsq(A, np.array(lane_res_v, dtype=np.float64), rcond=None)
    bidir_v_err_mm = float(coef[2])

    # 5. Compute residual error of every circle against the nominal target grid
    keys = sorted(grid_uv.keys())
    nom_pts = np.array(
        [
            [
                ((c_i // 2) + (0.25 if (c_i % 2) == 0 else 0.75)) * nominal_lanewidth_mm,
                (r_i + 1) * row_spacing_mm,
            ]
            for c_i, r_i in keys
        ],
        dtype=np.float64,
    )
    meas_pts = np.array([grid_uv[k] for k in keys], dtype=np.float64)
    shift = np.mean(meas_pts - nom_pts, axis=0)
    err_vecs_mm = meas_pts - (nom_pts + shift)
    err_mags_um = np.hypot(err_vecs_mm[:, 0], err_vecs_mm[:, 1]) * 1000.0
    rms_error_um = float(np.sqrt(np.mean(err_mags_um**2)))
    max_error_um = float(np.max(err_mags_um))

    # Pass/fail verdict against production tolerances
    passed = (
        abs(scan_scale_err - 1.0) <= 0.003
        and abs(step_scale_err - 1.0) <= 0.003
        and abs(seam_gap_mm) <= 0.025
        and abs(bidir_v_err_mm) <= 0.025
        and abs(delta_tilt_deg) <= 0.10
        and rms_error_um <= 35.0
        and len(grid_uv) >= int(0.85 * n_cols * rows)
    )

    recommended_lanes = {
        "scan_scale": prior["scan_scale"] * scan_scale_err,
        "step_scale": prior["step_scale"] * step_scale_err,
        "seam_offset_mm": -stage_step_err_mm,
        "bidir_v_offset_mm": prior["bidir_v_offset_mm"] + bidir_v_err_mm,
        "tilt_deg": prior["tilt_deg"] + delta_tilt_deg,
    }

    return {
        "passed": bool(passed),
        "matched_count": len(grid_uv),
        "expected_count": n_cols * rows,
        "rms_error_um": rms_error_um,
        "max_error_um": max_error_um,
        "measured_errors": {
            "scan_scale_factor": scan_scale_err,
            "step_scale_factor": step_scale_err,
            "seam_gap_mm": seam_gap_mm,
            "stage_step_err_mm": stage_step_err_mm,
            "bidir_v_err_mm": bidir_v_err_mm,
            "delta_tilt_deg": delta_tilt_deg,
        },
        "prior_lanes": prior,
        "recommended_lanes": recommended_lanes,
        "nominal_pts_mm": nom_pts,
        "aligned_pts_mm": meas_pts - shift,
        "err_vecs_mm": err_vecs_mm,
        "keys": keys,
    }


def save_lane_diagnostic_plot(
    result: dict[str, Any], out_path: str | Path
) -> Path:
    """Save a diagnostic plot showing nominal grid, measured centroids, and 10x error vectors."""
    out = Path(out_path)
    nom = result["nominal_pts_mm"]
    err = result["err_vecs_mm"]

    fig, ax = plt.subplots(figsize=(8.0, 6.4), dpi=160)
    ax.scatter(
        nom[:, 0], nom[:, 1], s=40, facecolors="none", edgecolors="#2874A6", label="Target"
    )
    ax.scatter(
        result["aligned_pts_mm"][:, 0],
        result["aligned_pts_mm"][:, 1],
        s=18,
        color="#1A1A1A",
        label="Measured",
    )
    scale_vis = 10.0
    ax.quiver(
        nom[:, 0],
        nom[:, 1],
        err[:, 0] * scale_vis,
        err[:, 1] * scale_vis,
        angles="xy",
        scale_units="xy",
        scale=1.0,
        color="#C0392B",
        width=0.004,
        label=f"{int(scale_vis)}x error vectors",
    )

    m = result["measured_errors"]
    verdict = "PASS" if result["passed"] else "FAIL - CALIBRATION RECOMMENDED"
    color = "#1E8449" if result["passed"] else "#C0392B"
    summary = (
        f"{verdict}\n"
        f"Matched: {result['matched_count']}/{result['expected_count']} | "
        f"RMS: {result['rms_error_um']:.1f} um (max {result['max_error_um']:.1f} um)\n"
        f"scan_scale={m['scan_scale_factor']:.4f} ({(m['scan_scale_factor']-1)*100:+.2f}%) | "
        f"step_scale={m['step_scale_factor']:.4f} ({(m['step_scale_factor']-1)*100:+.2f}%)\n"
        f"seam_gap={m['seam_gap_mm']*1000:+.1f} um | "
        f"bidir_v={m['bidir_v_err_mm']*1000:+.1f} um | "
        f"tilt_err={m['delta_tilt_deg']:+.2f} deg"
    )
    ax.set_title(summary, fontsize=9.5, color=color, pad=10)
    ax.set_xlabel("Scan axis u [mm]")
    ax.set_ylabel("Stage axis v [mm]")
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def analyze_lane_scan(
    image_or_path: str | Path | Image.Image | np.ndarray,
    dpi: float | None = None,
    num_lanes: int = 5,
    rows: int = 4,
    nominal_lanewidth_mm: float | None = None,
    row_spacing_mm: float = 5.0,
    circle_diameter_mm: float = 0.8,
    origin_diameter_mm: float = 1.4,
    prior_lanes: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Full pipeline: detect circles -> index arbitrary-angle grid -> fit 5 lane errors."""
    if nominal_lanewidth_mm is None:
        cfg = PlatformConfig(test=False)
        params = cfg.get_optical_params(
            correction={"lanes": prior_lanes} if prior_lanes else False
        )
        nominal_lanewidth_mm = float(params["lanewidth"])

    det = detect_circles(
        image_or_path,
        dpi=dpi,
        circle_diameter_mm=circle_diameter_mm,
        origin_diameter_mm=origin_diameter_mm,
    )
    idx_res = index_circle_grid(
        det["detections"],
        num_lanes=num_lanes,
        rows=rows,
        nominal_lanewidth_mm=nominal_lanewidth_mm,
        row_spacing_mm=row_spacing_mm,
    )
    fit = fit_lane_calibration(
        idx_res["grid_uv"],
        num_lanes=num_lanes,
        rows=rows,
        nominal_lanewidth_mm=nominal_lanewidth_mm,
        row_spacing_mm=row_spacing_mm,
        prior_lanes=prior_lanes,
    )
    fit["dpi"] = det["dpi"]
    fit["detected_count"] = len(det["detections"])
    fit["rotation_deg"] = idx_res["rotation_deg"]
    return fit


def _load_lane_spec(spec_path: str | Path | None, cfg: PlatformConfig) -> dict[str, Any]:
    candidate: Path | None = None
    if spec_path is not None:
        candidate = Path(spec_path)
        if not candidate.is_file():
            raise FileNotFoundError(f"Lane calibration spec not found: {candidate}")
    else:
        default_spec = cfg.paths["svgs"] / "lane_calibration_spec.json"
        if default_spec.is_file():
            candidate = default_spec

    if candidate is not None:
        return json.loads(candidate.read_text(encoding="utf-8"))

    params = cfg.get_optical_params(correction=False)
    return {
        "num_lanes": 5,
        "rows": 4,
        "lanewidth_mm": float(params["lanewidth"]),
        "row_spacing_mm": 5.0,
        "circle_diameter_mm": 0.8,
        "origin_diameter_mm": 1.4,
        "applied_lanes": dict(DEFAULT_LANE_CALIBRATION),
    }


def _cli(
    scan_image: str,
    dpi: float | None = None,
    spec: str | None = None,
    apply: bool = False,
    esp32: str | None = None,
    password: str | None = None,
    plot: bool = True,
    zero_lanewidth_correction: bool = True,
) -> dict[str, Any]:
    """Analyze a scanned lane-calibration image and optionally save/upload corrections."""
    from ..log_setup import configure_logging

    configure_logging(logging.INFO)
    cfg = PlatformConfig(test=False)
    spec_data = _load_lane_spec(spec, cfg)

    result = analyze_lane_scan(
        scan_image,
        dpi=dpi,
        num_lanes=int(spec_data.get("num_lanes", 5)),
        rows=int(spec_data.get("rows", 4)),
        nominal_lanewidth_mm=float(spec_data["lanewidth_mm"]),
        row_spacing_mm=float(spec_data.get("row_spacing_mm", 5.0)),
        circle_diameter_mm=float(spec_data.get("circle_diameter_mm", 0.8)),
        origin_diameter_mm=float(spec_data.get("origin_diameter_mm", 1.4)),
        prior_lanes=spec_data.get("applied_lanes"),
    )

    m = result["measured_errors"]
    verdict = "PASS" if result["passed"] else "FAIL (corrections computed)"
    logger.info("Lane calibration check: %s", verdict)
    logger.info(
        "  Matched %d/%d circles | rot=%.1f deg | RMS=%.1f um | max=%.1f um",
        result["matched_count"],
        result["expected_count"],
        result["rotation_deg"],
        result["rms_error_um"],
        result["max_error_um"],
    )
    logger.info(
        "  Measured errors: scan_scale=%.4f (%+.2f%%), step_scale=%.4f (%+.2f%%), "
        "seam_gap=%+.1f um, bidir_v=%+.1f um, delta_tilt=%+.2f deg",
        m["scan_scale_factor"],
        (m["scan_scale_factor"] - 1.0) * 100.0,
        m["step_scale_factor"],
        (m["step_scale_factor"] - 1.0) * 100.0,
        m["seam_gap_mm"] * 1000.0,
        m["bidir_v_err_mm"] * 1000.0,
        m["delta_tilt_deg"],
    )
    logger.info(
        "  Recommended calibration: %s",
        format_lane_calibration_summary(result["recommended_lanes"]),
    )

    if plot:
        scan_p = Path(scan_image)
        diag_path = scan_p.with_name(f"{scan_p.stem}_lane_analysis.png")
        save_lane_diagnostic_plot(result, diag_path)
        logger.info("Saved diagnostic plot to %s", diag_path)

    if apply:
        cal_path = cfg.paths["calibration"] / "lane_calibration.json"
        record = {
            "timestamp": datetime.now(UTC).isoformat(),
            "passed": result["passed"],
            "rms_error_um": result["rms_error_um"],
            "measured_errors": m,
            "lanes": result["recommended_lanes"],
        }
        cal_path.write_text(json.dumps(record, indent=2), encoding="utf-8")
        logger.info("Saved lane calibration to %s", cal_path)

        if esp32 is not None:
            client = Esp32WebClient(
                str(esp32), password=None if password is None else str(password)
            )
            resp = client.save_lane_calibration(
                result["recommended_lanes"],
                zero_lanewidth_correction=zero_lanewidth_correction,
            )
            logger.info("Saved lane calibration to ESP32 (%s): %s", client.base_url, resp)

    return {
        "passed": result["passed"],
        "rms_error_um": result["rms_error_um"],
        "max_error_um": result["max_error_um"],
        "measured_errors": m,
        "recommended_lanes": result["recommended_lanes"],
    }


def main() -> None:
    fire.Fire(_cli)


if __name__ == "__main__":
    main()
