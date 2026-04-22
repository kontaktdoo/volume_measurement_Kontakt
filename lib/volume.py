"""DBSCAN largest-cluster keep + Delaunay 2D slice-sum volume.

Volume algorithm lifted from volume-calc3.py. Given a point cloud whose top
plane is at z=0 (achieved by the plane alignment step), the cavity points lie
at z<0. We project to XY, triangulate with Delaunay, and sum the signed
prism-volume (|z1+z2+z3| * triangle_area / 3) over all simplices.

DBSCAN is run on a downsampled preview (DBSCAN_PREVIEW_VOXEL) for speed AND
for consistency with tune_gui.tune_dbscan, which runs DBSCAN on the same
downsampled density. If we ran DBSCAN at a different density the cluster
assignments would shift, and what the user saw as a rejected "yellow"
cluster during tuning could silently merge into the green "largest" one.
"""
from __future__ import annotations

import numpy as np
import open3d as o3d
from scipy.spatial import Delaunay, cKDTree


# Voxel size used for DBSCAN clustering. MUST match tune_gui.DBSCAN_PREVIEW_VOXEL
# so the tune preview and the final clustering decide membership identically.
DBSCAN_PREVIEW_VOXEL = 0.002  # 2 mm — coarser than the crop GUI (1mm) but keeps
# DBSCAN bridge-breaking behavior consistent. At 1mm, bridges that were too
# sparse at 2mm become connected, merging wanted and unwanted clusters.


def auto_eps(pcd: o3d.geometry.PointCloud, multiplier: float = 2.0) -> float:
    """Derive DBSCAN eps from the cloud's median nearest-neighbor distance.

    This adapts to whatever point density the cloud has — whether 0.17 mm
    scanner native, 0.5 mm volume voxel, or 2 mm DBSCAN preview. Multiplier
    controls how generous the connectivity is (1.5 = tight, 2.0 = default,
    3.0 = loose).
    """
    pts = np.asarray(pcd.points)
    if len(pts) < 10:
        return 0.003  # fallback
    tree = cKDTree(pts)
    dists, _ = tree.query(pts, k=2)  # k=2: nearest neighbor (k=1 is self)
    nn_dists = dists[:, 1]
    median_nn = float(np.median(nn_dists))
    eps = median_nn * multiplier
    return eps


def cluster_largest(
    pcd: o3d.geometry.PointCloud,
    eps: float = 0.003,
    min_points: int = 10,
    preview_voxel: float = DBSCAN_PREVIEW_VOXEL,
    eps_auto: bool = False,
    eps_auto_mult: float = 2.0,
    reattach: bool = False,
    reattach_mult: float = 2.0,
    min_keep_fraction: float = 0.5,
) -> o3d.geometry.PointCloud:
    """Downsample → DBSCAN → find largest cluster → reattach noise → lift back.

    If ``eps_auto`` is True, eps is derived from the preview cloud's median
    nearest-neighbor distance × ``eps_auto_mult``, ignoring the passed ``eps``.

    If ``reattach`` is True (default), DBSCAN noise points (label == -1) that
    are within ``reattach_mult × eps`` of the largest cluster are re-included.
    DBSCAN labels border points as noise; many of these are legitimate cavity
    rim points. Re-attaching them recovers the full boundary and stabilizes
    the volume footprint across runs.

    ``min_keep_fraction`` is a fail-safe: if the largest cluster (after
    reattach) has fewer than this fraction of the total preview points, skip
    clustering and return the input unchanged — something went wrong.

    The lift: a full-res point is kept iff there's a largest-cluster preview
    point within (preview_voxel * 1.5).
    """
    if len(pcd.points) == 0:
        return pcd
    preview = pcd.voxel_down_sample(preview_voxel)
    preview_pts = np.asarray(preview.points)
    n_preview = len(preview_pts)

    if eps_auto:
        eps = auto_eps(preview, multiplier=eps_auto_mult)
        print(f"  [auto eps] median_nn × {eps_auto_mult} = {eps*1000:.3f} mm", flush=True)

    labels = np.asarray(
        preview.cluster_dbscan(eps=eps, min_points=min_points, print_progress=False)
    )
    if labels.size == 0 or labels.max() < 0:
        return pcd
    valid = labels[labels >= 0]
    if valid.size == 0:
        return pcd
    unique, counts = np.unique(valid, return_counts=True)
    biggest = int(unique[int(np.argmax(counts))])

    # Start with the largest cluster's preview points
    cluster_mask = labels == biggest

    # Re-attach nearby noise points — DBSCAN drops border points as noise,
    # but many are legitimate rim points of the cavity.
    if reattach:
        noise_mask = labels == -1
        n_noise = int(noise_mask.sum())
        if n_noise > 0:
            cluster_pts = preview_pts[cluster_mask]
            noise_pts = preview_pts[noise_mask]
            tree_cluster = cKDTree(cluster_pts)
            dists_to_cluster, _ = tree_cluster.query(noise_pts, k=1)
            reattach_radius = eps * reattach_mult
            close_enough = dists_to_cluster < reattach_radius
            n_reattached = int(close_enough.sum())
            if n_reattached > 0:
                # Merge reattached noise indices back into cluster_mask
                noise_indices = np.where(noise_mask)[0]
                cluster_mask[noise_indices[close_enough]] = True
                print(
                    f"  [reattach] {n_reattached:,} noise pts within "
                    f"{reattach_radius*1000:.1f}mm re-added to cluster "
                    f"(was {int(counts.max()):,}, now {int(cluster_mask.sum()):,})",
                    flush=True,
                )

    # Fail-safe: if cluster is too small, something went wrong
    n_cluster = int(cluster_mask.sum())
    if n_cluster < n_preview * min_keep_fraction:
        print(
            f"  [cluster fail-safe] cluster has {n_cluster}/{n_preview} pts "
            f"({100*n_cluster/n_preview:.0f}%) — below {min_keep_fraction*100:.0f}% threshold. "
            f"Returning input unchanged.",
            flush=True,
        )
        return pcd

    largest_preview_pts = preview_pts[cluster_mask]
    tree = cKDTree(largest_preview_pts)
    full_pts = np.asarray(pcd.points)
    dists, _ = tree.query(full_pts, k=1)
    keep = np.where(dists < preview_voxel * 1.5)[0]
    return pcd.select_by_index(keep.tolist())


def mad_filter(
    pcd: o3d.geometry.PointCloud,
    k: float,
    n_neighbors: int = 30,
) -> o3d.geometry.PointCloud:
    """Remove spike points whose Z deviates > k × MAD from their XY neighbors' median Z.

    The mould cavity is physically smooth — any point that sticks out from
    its local neighborhood is scan noise. MAD (Median Absolute Deviation) is
    robust to outliers, so the threshold adapts to the local surface roughness.
    """
    pts = np.asarray(pcd.points)
    if len(pts) < n_neighbors:
        return pcd
    xy = pts[:, :2]
    z = pts[:, 2]
    tree = cKDTree(xy)
    _, indices = tree.query(xy, k=n_neighbors)
    neighbor_z = z[indices]
    med_z = np.median(neighbor_z, axis=1)
    mad = np.maximum(np.median(np.abs(neighbor_z - med_z[:, None]), axis=1), 1e-6)
    keep = np.abs(z - med_z) / mad <= k
    n_removed = int((~keep).sum())
    if n_removed > 0:
        print(
            f"  [MAD filter k={k}] removed {n_removed:,} spikes "
            f"({100 * n_removed / len(pts):.1f}%), kept {int(keep.sum()):,}",
            flush=True,
        )
    return pcd.select_by_index(np.where(keep)[0].tolist())


def volume_grid_fusion(
    scan_paths: list,
    plane_T: np.ndarray,
    crop_min: list[float],
    crop_max: list[float],
    grid_res: float = 0.00025,
    min_scans: int = 3,
    voxel_per_scan: float = 0.0005,
    verbose: bool = True,
) -> dict:
    """Per-scan grid fusion: bypass ICP entirely, fuse scans at the grid level.

    Each scan is loaded independently in marker-plate frame, transformed by
    plane_T, cropped, and projected onto a fixed XY grid. After all scans,
    cells with data from ≥ min_scans scans get a fused Z = median of all
    per-scan Z values. Volume = Σ |z_fused| × cell_area.

    This eliminates:
    - ICP chain drift (no registration between scans)
    - Surface thickness (one Z per cell per scan, median across scans)
    - DBSCAN sensitivity (grid + crop define the region)
    - Per-run config tuning (marker frame is stable)

    Returns dict with volume in all units + coverage stats.
    """
    from .preproc import load_scaled, voxel_down

    aabb = o3d.geometry.AxisAlignedBoundingBox(crop_min, crop_max)

    # Determine grid dimensions from crop bounds
    x_lo, y_lo, z_lo = crop_min
    x_hi, y_hi, z_hi = crop_max
    nx = int(np.ceil((x_hi - x_lo) / grid_res))
    ny = int(np.ceil((y_hi - y_lo) / grid_res))
    if verbose:
        print(f"  [grid fusion] grid {nx}×{ny} cells at {grid_res*1000:.2f}mm, {len(scan_paths)} scans", flush=True)

    # Per-cell: collect Z values from each scan
    # Store as list of lists (one list per cell, each entry = one scan's median Z for that cell)
    cell_z_lists: dict[int, list[float]] = {}

    for si, spath in enumerate(scan_paths):
        pcd = load_scaled(spath)
        if voxel_per_scan > 0:
            pcd = voxel_down(pcd, voxel_per_scan)

        # Transform to plane-aligned frame
        pcd.transform(plane_T)

        # Crop
        pcd = pcd.crop(aabb)
        pts = np.asarray(pcd.points)
        if len(pts) == 0:
            if verbose:
                print(f"    scan {si+1}/{len(scan_paths)}: 0 pts after crop — skipped", flush=True)
            continue

        x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]

        # Bin into grid (relative to crop_min so indices are 0-based)
        ix = np.clip(np.floor((x - x_lo) / grid_res).astype(int), 0, nx - 1)
        iy = np.clip(np.floor((y - y_lo) / grid_res).astype(int), 0, ny - 1)
        cell_key = ix * ny + iy

        # For each cell in this scan, compute median Z (one value per cell per scan)
        unique_cells = np.unique(cell_key)
        n_cells_scan = len(unique_cells)
        for ck in unique_cells:
            mask = cell_key == ck
            cell_z_median = float(np.median(z[mask]))
            if ck not in cell_z_lists:
                cell_z_lists[ck] = []
            cell_z_lists[ck].append(cell_z_median)

        if verbose:
            print(
                f"    scan {si+1}/{len(scan_paths)} ({spath.name}): "
                f"{len(pts):,} pts → {n_cells_scan:,} cells",
                flush=True,
            )

    # Fuse: for each cell with ≥ min_scans contributions, take median
    total_cells = nx * ny
    z_fused = np.full(total_cells, np.nan)
    scan_counts = np.zeros(total_cells, dtype=int)

    for ck, z_list in cell_z_lists.items():
        scan_counts[ck] = len(z_list)
        if len(z_list) >= min_scans:
            z_fused[ck] = float(np.median(z_list))

    occupied = ~np.isnan(z_fused)
    n_occupied = int(occupied.sum())
    n_with_data = int((scan_counts > 0).sum())
    n_sufficient = n_occupied  # cells with ≥ min_scans
    coverage = 100.0 * n_sufficient / max(n_with_data, 1)
    mean_scans = float(scan_counts[scan_counts > 0].mean()) if (scan_counts > 0).any() else 0

    # Volume
    cell_area = grid_res * grid_res
    vol_m3 = float(np.nansum(np.abs(z_fused[occupied])) * cell_area)

    if verbose:
        print(
            f"  [grid fusion] {n_with_data:,} cells have data, "
            f"{n_sufficient:,} have ≥{min_scans} scans ({coverage:.1f}%), "
            f"mean {mean_scans:.1f} scans/cell",
            flush=True,
        )
        print(f"  [grid fusion] volume = {vol_m3*1e6:.4f} mL", flush=True)

    return {
        "m3": vol_m3,
        "L": vol_m3 * 1_000.0,
        "mL": vol_m3 * 1_000_000.0,
        "uL": vol_m3 * 1_000_000_000.0,
        "n_cells": n_occupied,
        "n_cells_with_data": n_with_data,
        "coverage_pct": coverage,
        "mean_scans_per_cell": mean_scans,
        "grid_res_mm": grid_res * 1000,
        "n_scans": len(scan_paths),
        "min_scans": min_scans,
    }


def reference_filter(
    pcd: o3d.geometry.PointCloud,
    reference_pcd: o3d.geometry.PointCloud,
    tol: float = 0.002,
    icp_align: bool = True,
    icp_threshold: float = 0.005,
    icp_max_iter: int = 200,
    verbose: bool = True,
) -> o3d.geometry.PointCloud:
    """Reject points whose distance to the nearest reference point exceeds ``tol``.

    If ``icp_align`` is True, runs a point-to-plane ICP between the input
    cloud and the reference first, then applies the transform to the input
    before the distance check. This handles residual drift between sessions
    (e.g. marker-plate moved by ~10–20 mm between runs_5 and runs_8).

    A reference cavity captures the "what the cavity looks like" template.
    Points from a new run that match the template survive; multipath ghosts
    and bridged artifacts that bear no resemblance to the template get cut.
    Sub-mm features like papers or shallow dents survive because they sit
    within ``tol`` of the reference surface.

    O(n log m) where m = #reference points (cKDTree single-NN query).

    Args:
        pcd: cropped cavity cloud (in plane-aligned frame).
        reference_pcd: reference cavity cloud (in plane-aligned frame).
        tol: maximum allowed distance (m) from a point to the nearest
            reference point. 2 mm typical.
        icp_align: whether to ICP-refine alignment before filtering.
        icp_threshold: ICP correspondence threshold (m). 5 mm is safe
            for cases with sub-cm residual drift.

    Returns:
        the input cloud, filtered — ALWAYS in its original frame.
        When ``icp_align=True`` the ICP transform is used only to compute
        distances to the reference; it is never applied to the cloud.
        This preserves the pipeline's plane-at-z=0 assumption, which the
        volume integral relies on.
    """
    import copy as _copy
    from scipy.spatial import cKDTree as _cKDTree

    pts = np.asarray(pcd.points)
    n = len(pts)
    if n == 0 or len(reference_pcd.points) == 0:
        return pcd

    if icp_align:
        src = _copy.deepcopy(pcd)
        tgt = _copy.deepcopy(reference_pcd)
        if not src.has_normals():
            src.estimate_normals(
                o3d.geometry.KDTreeSearchParamHybrid(radius=0.005, max_nn=30)
            )
        if not tgt.has_normals():
            tgt.estimate_normals(
                o3d.geometry.KDTreeSearchParamHybrid(radius=0.005, max_nn=30)
            )
        reg = o3d.pipelines.registration.registration_icp(
            src, tgt, icp_threshold, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(
                max_iteration=icp_max_iter
            ),
        )
        T = reg.transformation
        # Compute "what these points would be after ICP alignment" for the
        # distance check only — never actually transform the cloud.
        pts_for_distance = (T[:3, :3] @ pts.T).T + T[:3, 3]
        if verbose:
            print(
                f"  [reference-filter] ICP fitness={reg.fitness:.3f}  "
                f"rmse={reg.inlier_rmse*1000:.3f}mm  "
                f"|t|={float(np.linalg.norm(T[:3, 3]))*1000:.2f}mm  "
                f"(used for correspondence only — cloud NOT moved)",
                flush=True,
            )
    else:
        pts_for_distance = pts

    ref_pts = np.asarray(reference_pcd.points)
    tree = _cKDTree(ref_pts)
    distances, _ = tree.query(pts_for_distance, k=1)
    keep = distances <= tol
    n_keep = int(keep.sum())
    removed = n - n_keep
    if verbose and removed > 0:
        print(
            f"  [reference-filter @ tol={tol*1000:.1f}mm] removed {removed:,} "
            f"points farther from reference ({100*removed/n:.1f}%), "
            f"kept {n_keep:,}",
            flush=True,
        )
    return pcd.select_by_index(np.where(keep)[0].tolist())


def cell_median_reject(
    pcd: o3d.geometry.PointCloud,
    grid_res: float = 0.001,
    tol: float = 0.002,
    verbose: bool = True,
) -> o3d.geometry.PointCloud:
    """Reject points whose Z deviates more than ``tol`` from their cell's median Z.

    For each XY cell of size ``grid_res``, compute the median Z of all
    points in that cell. Any point whose Z is further than ``tol`` from
    that median is discarded (it's either a multipath ghost below the
    surface or a scanner spike above). Everything within ``tol`` of the
    local median is the "real" surface — including legitimate small
    features like a 0.5 mm paper or a shallow dent, as long as ``tol``
    is larger than the feature height.

    On a 24-scan merge, each 1 mm cell averages ~12 points → the median
    is rock-solid, so this is robust to quite significant noise.

    O(n log n). Does not modify the input.

    Args:
        grid_res: XY cell size (m). 1 mm default matches the preprocess
            voxel, so each cell has several independent scan samples.
        tol: |z − median_z| threshold (m). 2 mm keeps sub-mm paper /
            dent features while killing multipath ghosts and spikes.
    """
    pts = np.asarray(pcd.points)
    n = len(pts)
    if n == 0:
        return pcd
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    ix = np.floor(x / grid_res).astype(np.int64)
    iy = np.floor(y / grid_res).astype(np.int64)
    ix -= ix.min()
    iy -= iy.min()
    ny = int(iy.max()) + 1
    cell_key = ix * ny + iy

    # Group points by cell. lexsort((z, cell_key)) sorts primarily by
    # cell_key and secondarily by z — within each cell the z values
    # become contiguous and ordered.
    order = np.lexsort((z, cell_key))
    sorted_keys = cell_key[order]
    sorted_z = z[order]
    # Group boundaries: indices where cell_key changes.
    group_starts = np.r_[0, np.where(np.diff(sorted_keys) != 0)[0] + 1, n]
    n_groups = len(group_starts) - 1

    # Per-group median (O(group_size) per group, total O(n))
    medians = np.empty(n_groups)
    for i in range(n_groups):
        medians[i] = np.median(sorted_z[group_starts[i]:group_starts[i + 1]])

    # Broadcast each point's cell median back to its original position
    median_per_point_sorted = np.repeat(medians, np.diff(group_starts))
    inverse_order = np.empty(n, dtype=np.int64)
    inverse_order[order] = np.arange(n)
    median_per_point = median_per_point_sorted[inverse_order]

    keep = np.abs(z - median_per_point) <= tol
    n_keep = int(keep.sum())
    removed = n - n_keep
    if verbose and removed > 0:
        print(
            f"  [cell-median-reject @ {grid_res*1000:.1f}mm grid, "
            f"tol={tol*1000:.2f}mm] removed {removed:,} outliers "
            f"({100*removed/n:.1f}%), kept {n_keep:,}",
            flush=True,
        )
    return pcd.select_by_index(np.where(keep)[0].tolist())


def keep_topmost_per_cell(
    pcd: o3d.geometry.PointCloud,
    grid_res: float = 0.0005,
    verbose: bool = True,
) -> o3d.geometry.PointCloud:
    """For each XY grid cell, keep only the single point with the largest Z.

    Assumes the cloud is in the plane-aligned frame (plane at z=0, cavity
    at z<0). For an open cavity the surface is single-valued in Z over XY,
    so any XY location with two or more stacked points is through-wall
    ghosting / multipath — the deeper (more-negative Z) one is the artifact
    and the shallower (larger Z) one is the real surface.

    O(n log n). Does not modify the input.
    """
    pts = np.asarray(pcd.points)
    n = len(pts)
    if n == 0:
        return pcd
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    ix = np.floor(x / grid_res).astype(np.int64)
    iy = np.floor(y / grid_res).astype(np.int64)
    ix -= ix.min()
    iy -= iy.min()
    ny = int(iy.max()) + 1
    cell_key = ix * ny + iy
    # Sort by (cell_key ascending, z descending) so the first row of each
    # cell-key group is its topmost point.
    order = np.lexsort((-z, cell_key))
    sorted_keys = cell_key[order]
    _, first_of_group = np.unique(sorted_keys, return_index=True)
    keep = np.sort(order[first_of_group])
    removed = n - len(keep)
    if verbose and removed > 0:
        print(
            f"  [topmost-per-cell @ {grid_res*1000:.1f}mm] removed {removed:,} "
            f"under-surface pts ({100*removed/n:.1f}%), kept {len(keep):,}",
            flush=True,
        )
    return pcd.select_by_index(keep.tolist())


def build_cavity_heightmap(
    pcd: o3d.geometry.PointCloud,
    grid_res: float = 0.0005,
    percentile: float = 50.0,
) -> dict:
    """Fast 2.5-D heightmap of a cavity cloud on a fixed XY grid.

    Returns a dict with:
        ``z_grid``   : (nx, ny) float array of per-cell Z (median/percentile).
                       Cells that have no points hold ``np.nan``.
        ``occupied`` : (nx, ny) bool array, True where a cell has ≥1 point.
        ``count``    : (nx, ny) int array of points-per-cell.
        ``nx``, ``ny``: grid dimensions.
        ``ix_off``, ``iy_off``: the integer offsets subtracted from floor(x/res)
                       and floor(y/res) to shift indices into [0, nx)/[0, ny).
                       Useful if callers want to round-trip (ix, iy) ↔ (x, y).
        ``grid_res`` : the ``grid_res`` passed in, echoed for convenience.

    Shared by ``cavity_qc`` and ``sections.section_areas_from_heightmap``
    so both diagnostics see identical per-cell geometry and we don't pay
    the grid-construction cost twice.

    A cavity half-cylinder with ~100 k cropped points runs in ~20 ms on
    this laptop at grid_res=0.5 mm.
    """
    pts = np.asarray(pcd.points)
    if len(pts) == 0:
        return {
            "z_grid": np.zeros((0, 0)),
            "occupied": np.zeros((0, 0), dtype=bool),
            "count": np.zeros((0, 0), dtype=int),
            "nx": 0, "ny": 0,
            "ix_off": 0, "iy_off": 0,
            "grid_res": grid_res,
        }
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    ix_raw = np.floor(x / grid_res).astype(np.int64)
    iy_raw = np.floor(y / grid_res).astype(np.int64)
    ix_off = int(ix_raw.min())
    iy_off = int(iy_raw.min())
    ix = ix_raw - ix_off
    iy = iy_raw - iy_off
    nx = int(ix.max()) + 1
    ny = int(iy.max()) + 1

    cell_key = ix * ny + iy
    unique_keys, inverse = np.unique(cell_key, return_inverse=True)

    z_grid = np.full(nx * ny, np.nan)
    count_grid = np.zeros(nx * ny, dtype=int)
    # Per-unique-cell: percentile of Z + count.
    for idx, key in enumerate(unique_keys):
        mask = inverse == idx
        count_grid[key] = int(mask.sum())
        z_grid[key] = float(np.percentile(z[mask], percentile))

    z_grid2d = z_grid.reshape(nx, ny)
    count2d = count_grid.reshape(nx, ny)
    occupied = ~np.isnan(z_grid2d)
    return {
        "z_grid": z_grid2d,
        "occupied": occupied,
        "count": count2d,
        "nx": nx,
        "ny": ny,
        "ix_off": ix_off,
        "iy_off": iy_off,
        "grid_res": grid_res,
    }


def cavity_qc(
    pcd: o3d.geometry.PointCloud,
    plane_z: float = 0.0,
    grid_res: float = 0.0005,
    rim_band_mm: float = 1.0,
    heightmap: dict | None = None,
) -> dict:
    """Cheap QC diagnostics for a cropped cavity cloud.

    Independent of the volume integral — safe to call on the final Delaunay
    input without affecting the reported volume. Surfaces the same coverage
    /hole stats ``volume_heightmap`` already computes, plus a rim-density
    check (a thin XY ring just inside the picked plane) that catches scans
    where the mould lip is under-sampled or where noise spikes dominate near
    z≈plane_z.

    Args:
        pcd: point cloud in plane-aligned frame, cavity at z<plane_z.
        plane_z: the picked plane's Z in the aligned frame (normally 0).
        grid_res: XY cell size (m) used for coverage / hole measurement.
            Default 0.5 mm matches the thesis-style resolution sweep —
            larger than the 0.25 mm heightmap grid so we don't flag
            single-cell gaps as holes.
        rim_band_mm: depth (mm) below plane_z within which we consider a
            point part of the "rim". Used to compute rim point density.

    Returns a dict with:
        coverage_pct          : % of the cavity-footprint cells (after
                                 hole-fill) that have ≥1 point. 100 % means
                                 the scan fills the expected footprint;
                                 low values flag scan dropouts.
        max_hole_mm2          : largest contiguous empty region INSIDE the
                                 cavity footprint (scan dropouts only —
                                 AABB background is ignored).
        max_hole_cells        : same as above in cell count
        mean_pts_per_cell     : mean density of the occupied cells
        rim_density_per_mm2   : points per mm² of footprint in the band
                                 [plane_z - rim_band_mm, plane_z]. Under a
                                 well-cropped config this should be near 0
                                 (crop_max[2] < -rim_band_mm excludes the
                                 rim). A non-zero value means the crop is
                                 too loose and includes noisy rim points.
        z_p05_mm, z_p50_mm, z_p95_mm : Z-depth percentiles in mm. The gap
                                 p95 − p05 is roughly the cavity depth as
                                 measured from the current scan.
    """
    from scipy import ndimage as _ndi

    pts = np.asarray(pcd.points)
    if len(pts) == 0:
        return {
            "coverage_pct": 0.0,
            "max_hole_mm2": 0.0,
            "max_hole_cells": 0,
            "mean_pts_per_cell": 0.0,
            "rim_density_per_mm2": 0.0,
            "z_p05_mm": float("nan"),
            "z_p50_mm": float("nan"),
            "z_p95_mm": float("nan"),
        }

    if heightmap is None:
        heightmap = build_cavity_heightmap(pcd, grid_res=grid_res)
    # Expose the grid to callers who want to build e.g. section areas from
    # the same grid without recomputing it.
    occupied = heightmap["occupied"]
    count2d = heightmap["count"]
    grid_res = float(heightmap["grid_res"])
    z = np.asarray(pts[:, 2])

    # Coverage % is measured against the CAVITY FOOTPRINT (the occupied
    # region's convex-ish outline via binary_fill_holes), not the raw AABB
    # of the point cloud. The cavity is not rectangular — a half-cylinder
    # with a neck taper — so coverage against the AABB would bottom out at
    # ~50–60 % even on a perfect scan. Filling holes inside the occupied
    # boundary gives us the expected footprint; coverage tells us what %
    # of that footprint the scan actually filled in.
    footprint = _ndi.binary_fill_holes(occupied)
    n_footprint_cells = int(footprint.sum())
    n_cells = int(occupied.sum())
    coverage_pct = 100.0 * n_cells / max(n_footprint_cells, 1)
    occ_counts = count2d[occupied]
    mean_pts_per_cell = float(occ_counts.mean()) if n_cells else 0.0

    # "Real" holes are empty cells inside the footprint (scan dropouts or
    # occluded regions). Empty cells outside the footprint are just AABB
    # background — not interesting.
    empty_inside = footprint & ~occupied
    labeled_holes, n_holes = _ndi.label(empty_inside)
    max_hole_cells = 0
    if n_holes > 0:
        hole_sizes = _ndi.sum(empty_inside, labeled_holes, range(1, n_holes + 1))
        max_hole_cells = int(max(hole_sizes))
    max_hole_mm2 = max_hole_cells * (grid_res * 1000) * (grid_res * 1000)

    # Rim density: how well-sampled the top lip is. Under-sampling here is
    # a known failure mode on reflective mould surfaces (thesis §4.1.2 with
    # SLS, and our own inspect runs with bottleneck engravings).
    rim_mask = (z <= plane_z) & (z >= plane_z - rim_band_mm * 1e-3)
    n_rim = int(rim_mask.sum())
    # Rim area in mm² = cavity footprint in mm² (rim lives along the crop
    # boundary which is most of the cavity perimeter).
    footprint_mm2 = n_cells * (grid_res * 1000) ** 2
    rim_density = n_rim / footprint_mm2 if footprint_mm2 > 0 else 0.0

    # Z-depth percentiles — tells us the cavity's measured span this run.
    z_mm = z * 1000.0
    z_p05 = float(np.percentile(z_mm, 5))
    z_p50 = float(np.percentile(z_mm, 50))
    z_p95 = float(np.percentile(z_mm, 95))

    return {
        "coverage_pct": float(coverage_pct),
        "max_hole_mm2": float(max_hole_mm2),
        "max_hole_cells": int(max_hole_cells),
        "mean_pts_per_cell": float(mean_pts_per_cell),
        "rim_density_per_mm2": float(rim_density),
        "z_p05_mm": z_p05,
        "z_p50_mm": z_p50,
        "z_p95_mm": z_p95,
    }


def print_cavity_qc(qc: dict) -> None:
    """One-line human-readable QC summary."""
    print(
        f"  QC: coverage={qc['coverage_pct']:.1f}%  "
        f"max_hole={qc['max_hole_mm2']:.2f} mm²  "
        f"rim={qc['rim_density_per_mm2']:.1f} pts/mm²  "
        f"z=[{qc['z_p05_mm']:+.2f}..{qc['z_p95_mm']:+.2f}] mm",
        flush=True,
    )


def volume_heightmap(
    pcd: o3d.geometry.PointCloud,
    grid_res: float = 0.0005,
    percentile: float = 50.0,
    morph_kernel: int = 3,
    min_pts_per_cell: int = 1,
) -> dict:
    """Compute cavity volume via a 2.5D heightmap approach.

    Instead of Delaunay triangulation over raw 3D points, project to a fixed
    XY grid, pick one representative Z per cell (percentile), and sum
    |z| × cell_area. No DBSCAN needed, no surface thickness effect, and the
    fixed grid gives deterministic results regardless of small cloud shifts.

    Args:
        pcd: cropped point cloud with cavity at z<0 and plane at z≈0.
        grid_res: XY cell size in meters (default 0.5 mm).
        percentile: which Z percentile per cell to use.
            50 = median (robust to noise, recommended for smooth moulds).
            10 = deep floor (sensitive to noise, picks the deepest scan point).
        morph_kernel: kernel size for binary morphological closing/opening on
            the occupancy mask. Seals small gaps from scan shadows. 0 = skip.

    Returns dict with m3, L, mL, uL, n_cells, n_cells_empty, grid_res.
    """
    from scipy import ndimage

    pts = np.asarray(pcd.points)
    if len(pts) < 3:
        raise ValueError(f"Need ≥3 points; got {len(pts)}")

    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]

    # Build grid indices
    ix = np.floor(x / grid_res).astype(np.int64)
    iy = np.floor(y / grid_res).astype(np.int64)
    # Shift to 0-based
    ix -= ix.min()
    iy -= iy.min()
    nx = int(ix.max()) + 1
    ny = int(iy.max()) + 1

    # Accumulate Z values per cell
    cell_key = ix * ny + iy
    unique_keys, inverse = np.unique(cell_key, return_inverse=True)

    # For each unique cell, gather Z values, take percentile, count points
    z_grid = np.full(nx * ny, np.nan)
    count_grid = np.zeros(nx * ny, dtype=int)
    for idx, key in enumerate(unique_keys):
        mask = inverse == idx
        cnt = int(mask.sum())
        count_grid[key] = cnt
        if cnt >= min_pts_per_cell:
            z_grid[key] = np.percentile(z[mask], percentile)
        # else: stays NaN → treated as empty → morphological fill may recover it

    z_map = z_grid.reshape(nx, ny)
    occupied = ~np.isnan(z_map)

    # Morphological closing + opening to seal small gaps
    if morph_kernel > 0:
        struct = np.ones((morph_kernel, morph_kernel), dtype=bool)
        closed = ndimage.binary_closing(occupied, structure=struct)
        opened = ndimage.binary_opening(closed, structure=struct)
        # Keep the largest connected component
        labeled, n_labels = ndimage.label(opened)
        if n_labels > 0:
            sizes = ndimage.sum(opened, labeled, range(1, n_labels + 1))
            largest = int(np.argmax(sizes)) + 1
            final_mask = labeled == largest
        else:
            final_mask = opened
        # For cells that morphology added (were empty but got filled),
        # fill their Z with the mean of their occupied neighbors
        newly_filled = final_mask & ~occupied
        if newly_filled.any():
            # Use the mean Z of the surrounding occupied cells
            mean_z = ndimage.uniform_filter(
                np.where(occupied, z_map, 0), size=morph_kernel
            )
            count = ndimage.uniform_filter(
                occupied.astype(float), size=morph_kernel
            )
            count = np.maximum(count, 1e-9)
            z_map[newly_filled] = mean_z[newly_filled] / count[newly_filled]
        occupied = final_mask

    # Volume = sum of |z| × cell_area for occupied cells
    cell_area = grid_res * grid_res
    z_occupied = z_map[occupied]
    vol_m3 = float(np.sum(np.abs(z_occupied)) * cell_area)
    n_cells = int(occupied.sum())
    n_empty = int((~occupied).sum())

    # Coverage stats
    count_map = count_grid.reshape(nx, ny)
    counts_occupied = count_map[occupied]
    mean_pts_per_cell = float(counts_occupied.mean()) if n_cells > 0 else 0
    min_pts_per_cell = int(counts_occupied.min()) if n_cells > 0 else 0
    max_pts_per_cell = int(counts_occupied.max()) if n_cells > 0 else 0
    low_coverage_cells = int((counts_occupied < 3).sum())  # cells with < 3 pts
    coverage_pct = 100.0 * (n_cells - low_coverage_cells) / max(n_cells, 1)

    # Max hole size (largest contiguous empty region inside the occupied bounding box)
    from scipy import ndimage as _ndi
    empty_inside = ~occupied
    labeled_holes, n_holes = _ndi.label(empty_inside)
    max_hole = 0
    if n_holes > 0:
        hole_sizes = _ndi.sum(empty_inside, labeled_holes, range(1, n_holes + 1))
        max_hole = int(max(hole_sizes))

    return {
        "m3": vol_m3,
        "L": vol_m3 * 1_000.0,
        "mL": vol_m3 * 1_000_000.0,
        "uL": vol_m3 * 1_000_000_000.0,
        "n_cells": n_cells,
        "n_cells_empty": n_empty,
        "grid_res_mm": grid_res * 1000,
        "n_points": len(pts),
        "mean_pts_per_cell": mean_pts_per_cell,
        "min_pts_per_cell": min_pts_per_cell,
        "max_pts_per_cell": max_pts_per_cell,
        "low_coverage_cells": low_coverage_cells,
        "coverage_pct": coverage_pct,
        "max_hole_cells": max_hole,
        "max_hole_mm2": max_hole * grid_res * grid_res * 1e6,
    }


def print_volume_heightmap(v: dict) -> None:
    print("  Volume (heightmap):")
    print(f"    {v['m3']:.9f} m^3")
    print(f"    {v['L']:.6f} L")
    print(f"    {v['mL']:.4f} mL")
    print(f"    {v['uL']:.2f} uL")
    print(f"    (grid {v['grid_res_mm']:.1f}mm, {v['n_cells']:,} cells, {v['n_points']:,} input pts)")
    cov = v.get("coverage_pct")
    if cov is not None:
        low = v.get("low_coverage_cells", 0)
        mean_p = v.get("mean_pts_per_cell", 0)
        hole = v.get("max_hole_mm2", 0)
        print(
            f"    coverage: {cov:.1f}% cells with ≥3 pts  "
            f"(mean {mean_p:.1f} pts/cell, {low} sparse cells)"
        )
        if hole > 0:
            print(f"    max hole: {hole:.2f} mm²  ({v.get('max_hole_cells', 0)} cells)")


def volume_heightmap_smooth(
    pcd: o3d.geometry.PointCloud,
    grid_res: float = 0.0005,
    smooth_sigma_mm: float = 0.5,
    morph_kernel: int = 3,
    min_pts_per_cell: int = 1,
    percentile: float = 50.0,
    heightmap: dict | None = None,
) -> dict:
    """Smoothed-heightmap volume integral.

    Integrates  Σ |z_smoothed(x, y)| · cell_area  over the cavity footprint.
    Cell Z is the per-cell percentile from ``build_cavity_heightmap``;
    interior gaps are sealed by morphological closing + opening with
    neighbour-mean fill (same fill strategy as ``volume_heightmap``, which
    agrees with Delaunay to within 0.2 mL on runs_5/runs_8); Z(x, y) is
    then Gaussian-smoothed at ``smooth_sigma_mm``, clipped to stay strictly
    inside the footprint (no bleeding across the rim).

    Shape features ≳ ``smooth_sigma_mm`` survive, per-scan Z jitter
    (noise std ≈ 0.3 mm at our setup) is averaged out. At σ = 0.5 mm a
    1 mm paper dent keeps ≥ 85 % of its amplitude.

    Args:
        pcd: cropped cavity cloud (plane-aligned, cavity at z<0).
        grid_res: XY cell size (m). Default 0.5 mm.
        smooth_sigma_mm: Gaussian σ applied to Z(x, y) (mm).
            0 = no smoothing, just fill + integrate (matches volume_heightmap).
        morph_kernel: morphological closing+opening kernel size to seal small
            gaps. Same semantics as volume_heightmap. Default 3.
        min_pts_per_cell: cells with fewer points are demoted to holes.
        percentile: Z percentile per cell before smoothing (50 = median).
        heightmap: pre-built heightmap (from ``build_cavity_heightmap``) to
            reuse; built internally if None.

    Returns dict: m3 / L / mL / uL, n_cells (footprint), n_cells_occupied,
        n_filled_cells, grid_res_mm, smooth_sigma_mm, morph_kernel,
        coverage_pct, max_residual_mm (how much smoothing moved the raw
        per-cell median — scalar QC), n_points.
    """
    from scipy import ndimage as _ndi

    pts = np.asarray(pcd.points)
    if len(pts) < 3:
        raise ValueError(f"Need ≥3 points; got {len(pts)}")

    if heightmap is None:
        heightmap = build_cavity_heightmap(
            pcd, grid_res=grid_res, percentile=percentile
        )
    z_grid = heightmap["z_grid"].copy()
    occupied = heightmap["occupied"].copy()
    count = heightmap["count"]
    grid_res = float(heightmap["grid_res"])

    # min_pts_per_cell: demote sparse cells to holes (fill may recover them).
    if min_pts_per_cell > 1:
        sparse = occupied & (count < min_pts_per_cell)
        if sparse.any():
            occupied &= ~sparse
            z_grid[sparse] = np.nan

    # Morphological close+open to seal small gaps (same idiom as volume_heightmap).
    if morph_kernel > 0 and occupied.any():
        struct = np.ones((morph_kernel, morph_kernel), dtype=bool)
        closed = _ndi.binary_closing(occupied, structure=struct)
        opened = _ndi.binary_opening(closed, structure=struct)
        labeled, n_labels = _ndi.label(opened)
        if n_labels > 0:
            sizes = _ndi.sum(opened, labeled, range(1, n_labels + 1))
            largest = int(np.argmax(sizes)) + 1
            final_mask = labeled == largest
        else:
            final_mask = opened
        newly_filled = final_mask & ~occupied
        if newly_filled.any():
            # Neighbour-mean fill: for each added cell, average Z over the
            # kernel-sized window of surrounding occupied cells.
            mean_z = _ndi.uniform_filter(
                np.where(occupied, z_grid, 0.0), size=morph_kernel
            )
            w = _ndi.uniform_filter(occupied.astype(float), size=morph_kernel)
            w = np.maximum(w, 1e-9)
            z_grid = np.where(newly_filled, mean_z / w, z_grid)
        footprint = final_mask
    else:
        footprint = occupied

    n_filled = int((footprint & ~occupied).sum())

    # NaN-safe Gaussian smoothing restricted to the footprint.
    sigma_cells = float(smooth_sigma_mm) / (grid_res * 1000.0)
    if sigma_cells > 0:
        z_in = np.where(footprint, z_grid, 0.0)
        z_in = np.nan_to_num(z_in, nan=0.0)
        w_in = footprint.astype(float)
        z_blur = _ndi.gaussian_filter(z_in, sigma=sigma_cells, mode="nearest")
        w_blur = _ndi.gaussian_filter(w_in, sigma=sigma_cells, mode="nearest")
        with np.errstate(invalid="ignore", divide="ignore"):
            z_smoothed = np.where(footprint, z_blur / np.maximum(w_blur, 1e-9), np.nan)
    else:
        z_smoothed = np.where(footprint, z_grid, np.nan)

    cell_area = grid_res * grid_res
    vol_m3 = float(np.nansum(np.abs(z_smoothed[footprint])) * cell_area)

    # Scalar QC: worst |smoothed − raw| over originally-occupied cells.
    raw_z = heightmap["z_grid"]
    if occupied.any():
        delta = np.abs(z_smoothed[occupied] - raw_z[occupied])
        finite = delta[np.isfinite(delta)]
        max_residual_mm = float(finite.max() * 1000.0) if finite.size else 0.0
    else:
        max_residual_mm = 0.0

    n_cells_footprint = int(footprint.sum())
    n_cells_occupied = int(occupied.sum())
    coverage_pct = 100.0 * n_cells_occupied / max(n_cells_footprint, 1)

    return {
        "m3": vol_m3,
        "L": vol_m3 * 1_000.0,
        "mL": vol_m3 * 1_000_000.0,
        "uL": vol_m3 * 1_000_000_000.0,
        "n_cells": n_cells_footprint,
        "n_cells_occupied": n_cells_occupied,
        "n_filled_cells": n_filled,
        "grid_res_mm": grid_res * 1000.0,
        "smooth_sigma_mm": float(smooth_sigma_mm),
        "morph_kernel": int(morph_kernel),
        "coverage_pct": float(coverage_pct),
        "max_residual_mm": max_residual_mm,
        "n_points": int(len(pts)),
    }


def print_volume_heightmap_smooth(v: dict) -> None:
    print("  Volume (smoothed heightmap):")
    print(f"    {v['m3']:.9f} m^3")
    print(f"    {v['L']:.6f} L")
    print(f"    {v['mL']:.4f} mL")
    print(f"    {v['uL']:.2f} uL")
    print(
        f"    grid {v['grid_res_mm']:.2f} mm, σ {v['smooth_sigma_mm']:.2f} mm, "
        f"{v['n_cells']:,} footprint cells "
        f"({v['n_cells_occupied']:,} occupied + {v['n_filled_cells']:,} filled), "
        f"coverage {v['coverage_pct']:.1f}%, max|Δz|={v['max_residual_mm']:.3f} mm"
    )


def _triangle_volume(p1: np.ndarray, p2: np.ndarray, p3: np.ndarray) -> float:
    x1, y1, z1 = p1
    x2, y2, z2 = p2
    x3, y3, z3 = p3
    # 2*triangle_area (signed) in xy × mean_z; take absolute per triangle so
    # concavities and convexities both contribute positively. This is the
    # signed-prism integral used by volume-calc3.py:197.
    cross2 = x1 * y2 - x2 * y1 + x2 * y3 - x3 * y2 + x3 * y1 - x1 * y3
    return abs((z1 + z2 + z3) * cross2 / 6.0)


def _filter_long_triangles(
    simplices: np.ndarray,
    xy: np.ndarray,
    max_edge: float,
) -> np.ndarray:
    """Drop Delaunay simplices whose longest XY edge exceeds `max_edge`.

    These are the convex-hull-spanning triangles that bridge across
    concavities in the cavity footprint (e.g., from the bottle neck to the
    body). They add phantom volume and render as long floating strips in the
    mesh. Real surface triangles at 1 mm voxel spacing have edges ~1-2 mm;
    the spanning ones are 10-50 mm.
    """
    v0 = xy[simplices[:, 0]]
    v1 = xy[simplices[:, 1]]
    v2 = xy[simplices[:, 2]]
    e01 = np.linalg.norm(v1 - v0, axis=1)
    e12 = np.linalg.norm(v2 - v1, axis=1)
    e20 = np.linalg.norm(v0 - v2, axis=1)
    max_e = np.maximum(np.maximum(e01, e12), e20)
    return simplices[max_e <= max_edge]


# Default max triangle edge in XY (meters). Any Delaunay triangle with an
# edge longer than this in the XY projection is dropped — it's spanning
# air across a concavity, not covering real cavity surface. 10 mm is safe
# for 1 mm voxel-downsampled clouds (real edges ~1-2 mm, spanning ones
# ~10-50 mm).
DEFAULT_MAX_EDGE = 0.010


def volume_delaunay(
    pcd: o3d.geometry.PointCloud,
    max_edge: float = DEFAULT_MAX_EDGE,
) -> dict:
    pts = np.asarray(pcd.points)
    if pts.shape[0] < 3:
        raise ValueError(f"Need ≥3 points; got {pts.shape[0]}")
    xy = pts[:, :2]
    tri = Delaunay(xy)
    simplices = tri.simplices
    n_raw = len(simplices)
    if max_edge > 0:
        simplices = _filter_long_triangles(simplices, xy, max_edge)
    n_kept = len(simplices)
    vol_m3 = 0.0
    for simplex in simplices:
        vol_m3 += _triangle_volume(pts[simplex[0]], pts[simplex[1]], pts[simplex[2]])
    return {
        "m3": vol_m3,
        "L": vol_m3 * 1_000.0,
        "mL": vol_m3 * 1_000_000.0,
        "uL": vol_m3 * 1_000_000_000.0,
        "n_triangles": n_kept,
        "n_triangles_dropped": n_raw - n_kept,
        "n_points": int(pts.shape[0]),
    }


def print_volume(v: dict) -> None:
    print("  Volume:")
    print(f"    {v['m3']:.9f} m^3")
    print(f"    {v['L']:.6f} L")
    print(f"    {v['mL']:.4f} mL")
    print(f"    {v['uL']:.2f} uL")
    dropped = v.get('n_triangles_dropped', 0)
    drop_str = f", {dropped} spanning dropped" if dropped else ""
    print(f"    (from {v['n_points']} points, {v['n_triangles']} triangles{drop_str})")


def build_closed_volume_mesh(
    pcd: o3d.geometry.PointCloud,
    plane_z: float = 0.0,
    snap_tol: float = 0.001,
    max_edge: float = DEFAULT_MAX_EDGE,
) -> o3d.geometry.TriangleMesh:
    """Build a watertight mesh of the region whose volume we computed:
        - bottom surface: Delaunay 2D triangulation of the cavity points
        - top cap: same triangulation lifted to z = plane_z
        - side walls: quads along the boundary edges connecting the two layers

    Any bottom point within ``snap_tol`` of ``plane_z`` is clamped to
    ``plane_z`` so we have a clean "on the plane" boundary. Without this,
    scan noise leaves some boundary points just above the plane and some
    just below, producing an inconsistent top-cap and a non-watertight mesh.

    Winding is chosen so that outward face normals point *away* from the
    enclosed volume (cavity is below z=plane_z, so bottom normals point -z,
    top normals +z, side-wall normals point radially outward). The resulting
    mesh is watertight and ``mesh.get_volume()`` agrees with
    ``volume_delaunay(pcd)`` to within rounding.
    """
    pts = np.asarray(pcd.points, dtype=np.float64).copy()
    n = len(pts)
    if n < 3:
        return o3d.geometry.TriangleMesh()

    # Snap any bottom points within snap_tol of the plane to exactly plane_z,
    # and clamp any points above the plane back down to plane_z.
    near_plane = pts[:, 2] >= (plane_z - snap_tol)
    pts[near_plane, 2] = plane_z

    xy = pts[:, :2]
    tri = Delaunay(xy)
    simplices_all = tri.simplices.astype(np.int64)  # scipy: CCW viewed from +z

    # Drop convex-hull-spanning triangles (long XY edges bridging concavities).
    if max_edge > 0:
        simplices_all = _filter_long_triangles(simplices_all, xy, max_edge).astype(np.int64)

    # A bottom point that already sits on the top plane (post-snap) is its own
    # top-cap vertex. Only create a fresh top vertex for points strictly below.
    EPS = 1e-9
    on_plane = pts[:, 2] >= plane_z - EPS
    needs_top = ~on_plane
    n_top = int(needs_top.sum())
    top_idx = np.full(n, -1, dtype=np.int64)
    top_idx[needs_top] = np.arange(n_top) + n

    top_only_pts = np.column_stack([xy[needs_top], np.full(n_top, plane_z)])
    all_verts = np.vstack([pts, top_only_pts])

    # Vectorized "top_of": for each index, return its top-cap counterpart,
    # or itself if it's on-plane.
    def vec_top(idx: np.ndarray) -> np.ndarray:
        t = top_idx[idx]
        return np.where(t == -1, idx, t)

    # Drop simplices whose three vertices are ALL on the plane — their bottom
    # and top copies would overlap at z=plane_z with opposite winding.
    simp_on = on_plane[simplices_all]  # (N, 3) bool
    valid_mask = ~simp_on.all(axis=1)
    simplices = simplices_all[valid_mask]

    # Bottom surface (reversed winding so outward normal = -z)
    bottom_tris = simplices[:, [0, 2, 1]].astype(np.int32)

    # Top cap (keep CCW winding so outward normal = +z), remapped through vec_top
    top_tris = np.column_stack([
        vec_top(simplices[:, 0]),
        vec_top(simplices[:, 1]),
        vec_top(simplices[:, 2]),
    ]).astype(np.int32)

    # Boundary edges: directed edges that don't have a reverse partner in the
    # same triangulation. Vectorized via 64-bit integer hashing of (a, b).
    all_edges = np.vstack([
        simplices[:, [0, 1]],
        simplices[:, [1, 2]],
        simplices[:, [2, 0]],
    ]).astype(np.int64)  # (3N, 2)

    # Hash keys: use undirected sorted (min, max) pair, count occurrences.
    stride = int(n + n_top + 1)
    lo = np.minimum(all_edges[:, 0], all_edges[:, 1])
    hi = np.maximum(all_edges[:, 0], all_edges[:, 1])
    undir_key = lo * stride + hi
    unique_keys, counts = np.unique(undir_key, return_counts=True)
    boundary_key_set = unique_keys[counts == 1]
    is_boundary = np.isin(undir_key, boundary_key_set)
    boundary_dir = all_edges[is_boundary]  # directed, shape (K, 2)

    # Side-wall triangles, vectorized. Skip edges whose both endpoints are
    # already on the top plane (no wall needed).
    a = boundary_dir[:, 0]
    b = boundary_dir[:, 1]
    at = vec_top(a)
    bt = vec_top(b)
    keep_wall = ~((at == a) & (bt == b))
    a, b, at, bt = a[keep_wall], b[keep_wall], at[keep_wall], bt[keep_wall]

    side_tris = np.vstack([
        np.column_stack([at, b, bt]),   # (a_top, b_bot, b_top)
        np.column_stack([at, a, b]),    # (a_top, a_bot, b_bot)
    ]).astype(np.int32) if len(a) else np.zeros((0, 3), dtype=np.int32)

    all_tris = np.vstack([bottom_tris, top_tris, side_tris])

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(all_verts)
    mesh.triangles = o3d.utility.Vector3iVector(all_tris)

    # Cleanup: collapse vertices that ended up at (almost) the same position
    # (e.g. near the plane boundary where bottom and top copies coincide),
    # then drop degenerate / duplicate / unreferenced triangles.
    try:
        mesh.merge_close_vertices(1e-6)
    except AttributeError:
        # Older Open3D may not have merge_close_vertices — fall back.
        pass
    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()

    mesh.compute_vertex_normals()
    mesh.compute_triangle_normals()
    return mesh


def _is_watertight_fast(mesh: o3d.geometry.TriangleMesh) -> bool:
    """Open3D's built-in is_watertight() scales O(N^2) and takes minutes at
    100k vertices. This vectorized check runs in <100ms: we simply count how
    many triangles share each undirected edge; a watertight mesh has every
    edge shared by exactly 2 triangles (no boundary = 1, no non-manifold >= 3).
    """
    tris = np.asarray(mesh.triangles, dtype=np.int64)
    if len(tris) == 0:
        return False
    n_verts = max(int(tris.max()) + 1, 1)
    stride = n_verts + 1
    edges = np.vstack([
        tris[:, [0, 1]],
        tris[:, [1, 2]],
        tris[:, [2, 0]],
    ])
    lo = np.minimum(edges[:, 0], edges[:, 1])
    hi = np.maximum(edges[:, 0], edges[:, 1])
    key = lo * stride + hi
    _, counts = np.unique(key, return_counts=True)
    return bool((counts == 2).all())


def _mesh_volume_fast(mesh: o3d.geometry.TriangleMesh) -> float:
    """Volume via the divergence theorem: sum signed tetrahedra from origin.
    Same value Open3D's get_volume() produces, but vectorized (<100ms for
    200k triangles). Only meaningful if the mesh is watertight and oriented.
    """
    v = np.asarray(mesh.vertices)
    t = np.asarray(mesh.triangles)
    if len(t) == 0 or len(v) == 0:
        return 0.0
    v0 = v[t[:, 0]]
    v1 = v[t[:, 1]]
    v2 = v[t[:, 2]]
    signed = np.einsum("ij,ij->i", v0, np.cross(v1, v2)) / 6.0
    return abs(float(signed.sum()))


def verify_closed_mesh(
    mesh: o3d.geometry.TriangleMesh,
    expected_volume_m3: float,
) -> dict:
    """Sanity-check the closed mesh: watertight? volume-agrees-with-Delaunay?

    Uses fast vectorized checks (see `_is_watertight_fast`, `_mesh_volume_fast`)
    rather than Open3D's built-ins because those scale O(N^2) on 0.19.
    """
    info = {
        "watertight": _is_watertight_fast(mesh),
        "n_verts": len(mesh.vertices),
        "n_tris": len(mesh.triangles),
    }
    if info["watertight"]:
        mesh_vol = _mesh_volume_fast(mesh)
    else:
        mesh_vol = float("nan")
    info["mesh_volume_m3"] = mesh_vol
    info["delaunay_volume_m3"] = float(expected_volume_m3)
    if np.isfinite(mesh_vol) and expected_volume_m3 > 0:
        info["rel_diff"] = abs(mesh_vol - expected_volume_m3) / expected_volume_m3
    else:
        info["rel_diff"] = float("nan")
    return info
