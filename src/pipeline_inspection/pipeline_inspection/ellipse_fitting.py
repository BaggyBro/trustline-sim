"""
ellipse_fitting.py
==================
Direct algebraic ellipse fitting for 2D points (Y, Z).

Method: constrained linear least squares (Bookstein-style normalization).
Solves for the general conic: A*y² + B*y*z + C*z² + D*y + E*z + F = 0,
with F fixed to -1 and checking the ellipse discriminant (B²-4AC < 0).

Public API
----------
fit_ellipse(points)  ->  dict | None
"""

from __future__ import annotations
import numpy as np


def fit_ellipse(points: np.ndarray) -> dict | None:
    """
    Algebraic ellipse fit to 2D points (Y, Z).

    Parameters
    ----------
    points : (N, 2) float array of (Y, Z) coordinates (at least 6 points)

    Returns
    -------
    dict with keys:
        cy, cz           – ellipse centre
        semi_major       – larger semi-axis (metres)
        semi_minor       – smaller semi-axis (metres)
        angle_deg        – orientation of major axis (degrees, CCW from +Y)
        ovality          – (a-b)/(a+b), dimensionless
    or None if fitting fails.
    """
    if len(points) < 8:
        return None

    y, z = points[:, 0], points[:, 1]

    # ── Build design matrix ───────────────────────────────────────────────────
    # Conic: A*y² + B*y*z + C*z² + D*y + E*z + F = 0  (F = -1)
    D = np.column_stack([y**2, y*z, z**2, y, z])
    rhs = np.ones(len(y))

    params, _, rank, _ = np.linalg.lstsq(D, rhs, rcond=None)
    if rank < 5:
        return None

    A, B, C, D_c, E = params
    F = -1.0

    # ── Ellipse discriminant check ────────────────────────────────────────────
    disc = B**2 - 4.0 * A * C
    if disc >= 0:
        return None  # hyperbola or parabola

    # ── Centre from partial derivatives ──────────────────────────────────────
    # ∂f/∂y = 2A*cy + B*cz + D = 0
    # ∂f/∂z = B*cy + 2C*cz + E = 0
    M_centre = np.array([[2*A, B], [B, 2*C]])
    rhs_c    = np.array([-D_c, -E])
    try:
        centre = np.linalg.solve(M_centre, rhs_c)
    except np.linalg.LinAlgError:
        return None
    cy, cz = centre

    # ── Semi-axes from 3×3 matrix determinant ────────────────────────────────
    # M3 = [[A, B/2, D/2],
    #        [B/2, C, E/2],
    #        [D/2, E/2, F]]
    M3 = np.array([[A,   B/2, D_c/2],
                   [B/2, C,   E/2  ],
                   [D_c/2, E/2, F  ]])

    M2 = np.array([[A,   B/2],
                   [B/2, C  ]])

    det3 = np.linalg.det(M3)
    det2 = np.linalg.det(M2)

    if det2 <= 0 or det3 == 0:
        return None

    eigvals = np.linalg.eigvalsh(M2)   # sorted ascending
    lam1, lam2 = eigvals               # lam1 ≤ lam2, both > 0 for ellipse

    if lam1 <= 0 or lam2 <= 0:
        return None

    inner1 = -det3 / (det2 * lam1)
    inner2 = -det3 / (det2 * lam2)
    if inner1 <= 0 or inner2 <= 0:
        return None

    semi1 = np.sqrt(inner1)   # corresponds to lam1 (smaller λ → larger axis)
    semi2 = np.sqrt(inner2)   # corresponds to lam2

    semi_major = max(semi1, semi2)
    semi_minor = min(semi1, semi2)
    ovality    = (semi_major - semi_minor) / (semi_major + semi_minor) \
                 if (semi_major + semi_minor) > 1e-9 else 0.0

    # ── Orientation of major axis (CCW from +Y axis) ─────────────────────────
    # The major axis direction corresponds to eigenvector of M2 for the
    # smaller eigenvalue (largest semi-axis).
    # Simplified: for the special case B≈0, major axis aligns with Y or Z.
    if abs(B) < 1e-10:
        angle_deg = 0.0 if A <= C else 90.0
    else:
        # Angle of major axis from Y axis
        angle_rad = 0.5 * np.arctan2(B, A - C)
        angle_deg = float(np.degrees(angle_rad))

    # Sanity checks
    if semi_major < 0.05 or semi_major > 0.35:
        return None
    if semi_minor < 0.05 or semi_minor > 0.35:
        return None

    return {
        'cy':        float(cy),
        'cz':        float(cz),
        'semi_major': float(semi_major),
        'semi_minor': float(semi_minor),
        'angle_deg':  float(angle_deg),
        'ovality':    float(ovality),
    }
