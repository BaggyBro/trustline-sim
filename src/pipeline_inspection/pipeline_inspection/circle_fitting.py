"""
circle_fitting.py
=================
RANSAC + Kasa LSQ circle fitting for 2D points (Y, Z).

Public API
----------
ransac_circle(points, ...)  ->  (cy, cz, r, inlier_mask) | None
refine_circle_lsq(points)   ->  (cy, cz, r)
"""

from __future__ import annotations
import numpy as np


# ── Analytical 3-point circle ──────────────────────────────────────────────────

def _circle_from_3pts(p1, p2, p3):
    """
    Return (cy, cz, r) of the unique circle through p1, p2, p3.
    Returns None if points are collinear.
    """
    (y1, z1), (y2, z2), (y3, z3) = p1, p2, p3
    A = np.array([[2*(y2-y1), 2*(z2-z1)],
                  [2*(y3-y2), 2*(z3-z2)]], dtype=np.float64)
    b = np.array([y2**2 - y1**2 + z2**2 - z1**2,
                  y3**2 - y2**2 + z3**2 - z2**2], dtype=np.float64)
    if abs(np.linalg.det(A)) < 1e-10:
        return None
    try:
        c = np.linalg.solve(A, b)
    except np.linalg.LinAlgError:
        return None
    cy, cz = c
    r = np.sqrt((y1 - cy)**2 + (z1 - cz)**2)
    return cy, cz, r


# ── Kasa (linear) LSQ refinement ──────────────────────────────────────────────

def refine_circle_lsq(points: np.ndarray):
    """
    Kasa algebraic least-squares circle fit.
    points : (N, 2) array of (Y, Z) coordinates.
    Returns (cy, cz, r).
    """
    y, z = points[:, 0], points[:, 1]
    A = np.column_stack([y, z, np.ones(len(y))])
    b = -(y**2 + z**2)
    params, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    cy = -params[0] / 2.0
    cz = -params[1] / 2.0
    r  = np.sqrt(cy**2 + cz**2 - params[2])
    return cy, cz, r


# ── RANSAC ─────────────────────────────────────────────────────────────────────

def ransac_circle(
    points: np.ndarray,
    max_iter: int = 300,
    inlier_thr: float = 0.008,   # 8 mm
    min_inliers: int = 30,
    rng_seed: int | None = None,
) -> tuple | None:
    """
    RANSAC circle fitting.

    Parameters
    ----------
    points      : (N, 2) float array of (Y, Z) scan points
    max_iter    : RANSAC iterations
    inlier_thr  : distance threshold for inlier classification (metres)
    min_inliers : reject fits with fewer inliers
    rng_seed    : optional seed for reproducibility

    Returns
    -------
    (cy, cz, r, inlier_mask) where inlier_mask is boolean (N,)
    or None if no valid circle found.
    """
    if len(points) < 6:
        return None

    rng = np.random.default_rng(rng_seed)
    n = len(points)
    best_count   = -1
    best_circle  = None
    best_mask    = None

    for _ in range(max_iter):
        idx = rng.choice(n, 3, replace=False)
        result = _circle_from_3pts(points[idx[0]], points[idx[1]], points[idx[2]])
        if result is None:
            continue
        cy, cz, r = result
        if r < 0.05 or r > 0.35:
            continue  # outside plausible pipe range

        dists = np.sqrt((points[:, 0] - cy)**2 + (points[:, 1] - cz)**2)
        mask  = np.abs(dists - r) < inlier_thr
        count = np.sum(mask)
        if count > best_count:
            best_count  = count
            best_circle = (cy, cz, r)
            best_mask   = mask

    if best_circle is None or best_count < min_inliers:
        return None

    # LSQ refinement on all inliers
    cy, cz, r = refine_circle_lsq(points[best_mask])
    # Recompute mask with refined circle
    dists = np.sqrt((points[:, 0] - cy)**2 + (points[:, 1] - cz)**2)
    final_mask = np.abs(dists - r) < inlier_thr

    return cy, cz, r, final_mask


# ── Deviation statistics ───────────────────────────────────────────────────────

def compute_deviations(points: np.ndarray, cy: float, cz: float, r: float):
    """
    Per-point signed deviation from fitted circle (positive = outside, negative = inside).
    Returns dict with max_mm, mean_mm, rms_mm, and raw array.
    """
    dists = np.sqrt((points[:, 0] - cy)**2 + (points[:, 1] - cz)**2)
    signed = dists - r
    abs_mm = np.abs(signed) * 1000.0
    return {
        'max_mm':  float(np.max(abs_mm)),
        'mean_mm': float(np.mean(abs_mm)),
        'rms_mm':  float(np.sqrt(np.mean(signed**2)) * 1000.0),
        'raw':     signed,
    }
