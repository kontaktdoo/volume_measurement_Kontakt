"""Cross-run scan comparison.

Given two run folders with scans at matching robot poses, the same-numbered
scans should overlap directly in marker-plate frame (no ICP needed). This
module measures how well they overlap per scan, flagging any scan that sits
in a different coordinate frame.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .io_plys import list_marker_scans, scan_index
from .preproc import MM_TO_M


def _load_scaled_downsampled(path: Path, voxel: float = 0.001) -> o3d.geometry.PointCloud:
    pcd = o3d.io.read_point_cloud(str(path))
    pcd.scale(MM_TO_M, center=np.zeros(3))
    return pcd.voxel_down_sample(voxel)


def _pair_metrics(
    ref: o3d.geometry.PointCloud,
    tgt: o3d.geometry.PointCloud,
    match_tol: float = 0.002,
) -> dict:
    """Compute overlap metrics assuming both clouds are already in the same frame."""
    ref_pts = np.asarray(ref.points)
    tgt_pts = np.asarray(tgt.points)
    if len(ref_pts) == 0 or len(tgt_pts) == 0:
        return dict(dcenter=float("nan"), median=float("nan"),
                    p95=float("nan"), pct=0.0, ref_n=len(ref_pts), tgt_n=len(tgt_pts))

    ref_center = ref_pts.mean(axis=0)
    tgt_center = tgt_pts.mean(axis=0)
    dcenter = float(np.linalg.norm(ref_center - tgt_center))

    # For each target point, distance to nearest ref point.
    tree = cKDTree(ref_pts)
    dists, _ = tree.query(tgt_pts, k=1)
    median = float(np.median(dists))
    p95 = float(np.percentile(dists, 95))
    pct = float((dists < match_tol).mean())
    return dict(
        dcenter=dcenter, median=median, p95=p95, pct=pct,
        ref_n=len(ref_pts), tgt_n=len(tgt_pts),
    )


def cross_compare(
    ref_dir: str | Path,
    target_dir: str | Path,
    voxel: float = 0.001,
    match_tol: float = 0.002,
    center_warn: float = 0.005,
    pct_warn: float = 0.3,
) -> list[dict]:
    """Compare each mark_scN.ply between two run folders."""
    ref_files = list_marker_scans(ref_dir)
    tgt_files = list_marker_scans(target_dir)
    ref_by_idx = {scan_index(f, "mark_sc"): f for f in ref_files}
    tgt_by_idx = {scan_index(f, "mark_sc"): f for f in tgt_files}
    shared = sorted(set(ref_by_idx) & set(tgt_by_idx))
    if not shared:
        raise ValueError("No matching mark_scN.ply files between the two runs.")

    print(f"\nComparing {len(shared)} scans from {target_dir} vs reference {ref_dir}")
    print(f"(scans in identical marker-plate frame should overlap at identity)\n")

    header = (
        f"{'scan':>5} | {'|Δcentroid|':>12} | {'median_d':>10} | {'p95_d':>10} "
        f"| {'overlap<{:.0f}mm':>13} | {'ref_n':>7} | {'tgt_n':>7} | status"
    ).format(match_tol * 1000)
    print(header)
    print("-" * len(header))

    rows = []
    for idx in shared:
        ref = _load_scaled_downsampled(ref_by_idx[idx], voxel)
        tgt = _load_scaled_downsampled(tgt_by_idx[idx], voxel)
        m = _pair_metrics(ref, tgt, match_tol)
        m["scan"] = idx
        ok = (m["dcenter"] < center_warn) and (m["pct"] > pct_warn)
        status = "OK" if ok else "BAD"
        flag = "" if ok else "  <-- diverges"
        print(
            f"  {idx:>3} |  {m['dcenter']*1000:>9.2f} mm "
            f"|  {m['median']*1000:>7.3f} mm "
            f"|  {m['p95']*1000:>7.3f} mm "
            f"|     {m['pct']*100:>6.2f} %  "
            f"|  {m['ref_n']:>5}  |  {m['tgt_n']:>5}  | {status}{flag}"
        )
        m["ok"] = ok
        rows.append(m)

    n_bad = sum(1 for r in rows if not r["ok"])
    n_ok = len(rows) - n_bad
    print(f"\nSummary: {n_ok} OK, {n_bad} BAD / total {len(rows)}")
    if n_bad:
        print("\nBAD scans can be replaced by copying the same-numbered scans from the")
        print("reference run over the target run's folder, e.g.:")
        for r in rows:
            if not r["ok"]:
                src = Path(ref_dir) / f"mark_sc{r['scan']}.ply"
                dst = Path(target_dir) / f"mark_sc{r['scan']}.ply"
                print(f"  cp '{src}' '{dst}'")

    return rows
