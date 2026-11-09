"""Trajectory evaluation against a TUM-format ground truth.

Monocular SLAM has no metric scale, so the estimate is aligned with a similarity transform (Umeyama, Sim(3)) before
the absolute trajectory error (ATE) is computed. The reported scale factor is part of the result: it shows the
SLAM map units are NOT metres.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np


def read_tum_trajectory(path: Path) -> np.ndarray:
    """Rows: t tx ty tz qx qy qz qw."""
    rows = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            rows.append([float(x) for x in line.split()[:8]])
    return np.array(rows, dtype=float).reshape(-1, 8)


def associate(t_est: np.ndarray, t_gt: np.ndarray, max_dt: float = 0.02) -> list[tuple[int, int]]:
    pairs = []
    if len(t_gt) == 0:
        return pairs
    order = np.argsort(t_gt)
    tg = t_gt[order]
    for i, t in enumerate(t_est):
        j = int(np.searchsorted(tg, t))
        best = None
        for k in (j - 1, j):
            if 0 <= k < len(tg) and (best is None or abs(tg[k] - t) < abs(tg[best] - t)):
                best = k
        if best is not None and abs(tg[best] - t) <= max_dt:
            pairs.append((i, int(order[best])))
    return pairs


def umeyama(src: np.ndarray, dst: np.ndarray, with_scale: bool = True) -> tuple[float, np.ndarray, np.ndarray]:
    """Finds s, R, t minimising || dst - (s R src + t) ||. src, dst: (N, 3)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / len(src)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    var_s = (xs ** 2).sum() / len(src)
    s = float(np.trace(np.diag(D) @ S) / var_s) if with_scale else 1.0
    t = mu_d - s * R @ mu_s
    return s, R, t


def ate(est: np.ndarray, gt: np.ndarray, max_dt: float = 0.02) -> dict:
    """est, gt: TUM rows (t, xyz, quat). Returns ATE after Sim(3) alignment."""
    pairs = associate(est[:, 0], gt[:, 0], max_dt)
    if len(pairs) < 3:
        return {"ok": False, "reason": f"only {len(pairs)} timestamp matches with ground truth", "matched": len(pairs)}
    P = est[[i for i, _ in pairs], 1:4]
    G = gt[[j for _, j in pairs], 1:4]
    s, R, t = umeyama(P, G, with_scale=True)
    aligned = (s * (R @ P.T)).T + t
    err = np.linalg.norm(aligned - G, axis=1)
    gt_len = float(np.linalg.norm(np.diff(G, axis=0), axis=1).sum())
    return {
        "ok": True,
        "alignment": "Sim(3) Umeyama (monocular: scale is unobservable, so it is estimated by the alignment)",
        "matched": len(pairs),
        "ate_rmse_m": float(np.sqrt((err ** 2).mean())),
        "ate_mean_m": float(err.mean()),
        "ate_median_m": float(np.median(err)),
        "ate_max_m": float(err.max()),
        "sim3_scale_gt_m_per_slam_unit": s,
        "gt_path_length_m": gt_len,
        "gt_extent_m": (G.max(0) - G.min(0)).tolist(),
    }


def rotmat_to_quat(R: np.ndarray) -> list[float]:
    """Returns [qx, qy, qz, qw]."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        S = np.sqrt(tr + 1.0) * 2
        qw, qx, qy, qz = 0.25 * S, (m[2, 1] - m[1, 2]) / S, (m[0, 2] - m[2, 0]) / S, (m[1, 0] - m[0, 1]) / S
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        S = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        qw, qx, qy, qz = (m[2, 1] - m[1, 2]) / S, 0.25 * S, (m[0, 1] + m[1, 0]) / S, (m[0, 2] + m[2, 0]) / S
    elif m[1, 1] > m[2, 2]:
        S = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        qw, qx, qy, qz = (m[0, 2] - m[2, 0]) / S, (m[0, 1] + m[1, 0]) / S, 0.25 * S, (m[1, 2] + m[2, 1]) / S
    else:
        S = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        qw, qx, qy, qz = (m[1, 0] - m[0, 1]) / S, (m[0, 2] + m[2, 0]) / S, (m[1, 2] + m[2, 1]) / S, 0.25 * S
    return [float(qx), float(qy), float(qz), float(qw)]


def poses_to_tum_rows(items: list[tuple[float, list[float]]]) -> np.ndarray:
    """items: (timestamp, pose_wc as 16 floats row-major) -> TUM rows."""
    rows = []
    for ts, p in items:
        M = np.array(p, dtype=float).reshape(4, 4)
        rows.append([ts, *M[:3, 3].tolist(), *rotmat_to_quat(M[:3, :3])])
    return np.array(rows, dtype=float).reshape(-1, 8)


def write_tum(path: Path, rows: np.ndarray) -> None:
    with Path(path).open("w", encoding="utf-8") as fh:
        fh.write("# timestamp tx ty tz qx qy qz qw  (camera-to-world, SLAM map units: NOT metres)\n")
        for r in rows:
            fh.write(" ".join(f"{v:.6f}" for v in r) + "\n")
