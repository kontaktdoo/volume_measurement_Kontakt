"""Load + preprocess point clouds: mm→m scale, outliers, voxel downsample, normals."""
from __future__ import annotations

from pathlib import Path

import numpy as np
import open3d as o3d


MM_TO_M = 1.0 / 1000.0


def rebuild_at_resolution(
    run_dir: str | Path,
    transforms: list,
    voxel_size: float = 0,
    skip_indices: set | None = None,
) -> "o3d.geometry.PointCloud":
    """Re-load scans at a finer voxel size and apply pre-computed ICP transforms.

    Used when the volume computation needs more points than the ICP merge used.
    voxel_size=0 means full resolution (no downsampling).
    """
    from .io_plys import list_marker_scans, scan_index
    all_files = list_marker_scans(run_dir)
    files = [f for f in all_files if scan_index(f, "mark_sc") not in (skip_indices or set())]
    merged = o3d.geometry.PointCloud()
    for i, f in enumerate(files):
        pcd = load_scaled(f)
        if voxel_size > 0:
            pcd = voxel_down(pcd, voxel_size)
        pcd.transform(transforms[i])
        merged += pcd
    return merged


def scan1_centroid(run_dir: str | Path) -> np.ndarray:
    """Load mark_sc1.ply from a run folder, scale mm→m, return its centroid."""
    from .io_plys import list_marker_scans
    files = list_marker_scans(run_dir)
    pcd = o3d.io.read_point_cloud(str(files[0]))
    if len(pcd.points) == 0:
        raise ValueError(f"scan 1 is empty: {files[0]}")
    pcd.scale(MM_TO_M, center=np.zeros(3))
    return np.asarray(pcd.points).mean(axis=0)


def load_scaled(path: str | Path) -> o3d.geometry.PointCloud:
    pcd = o3d.io.read_point_cloud(str(path))
    if len(pcd.points) == 0:
        raise ValueError(f"Empty point cloud: {path}")
    pcd.scale(MM_TO_M, center=np.zeros(3))
    return pcd


def remove_outliers(
    pcd: o3d.geometry.PointCloud,
    nb_neighbors: int = 10,
    std_ratio: float = 2.5,
) -> o3d.geometry.PointCloud:
    cleaned, _ = pcd.remove_statistical_outlier(nb_neighbors=nb_neighbors, std_ratio=std_ratio)
    return cleaned


def voxel_down(pcd: o3d.geometry.PointCloud, voxel_size: float) -> o3d.geometry.PointCloud:
    return pcd.voxel_down_sample(voxel_size=voxel_size)


def estimate_normals(
    pcd: o3d.geometry.PointCloud,
    radius: float = 0.005,
    max_nn: int = 30,
) -> o3d.geometry.PointCloud:
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=radius, max_nn=max_nn))
    pcd.normalize_normals()
    return pcd


def preprocess(
    path: str | Path,
    voxel_size: float = 0.001,
    nb_neighbors: int = 10,
    std_ratio: float = 2.5,
    normal_radius: float = 0.005,
) -> o3d.geometry.PointCloud:
    """Load → scale → voxel-down → outlier-remove → estimate normals."""
    pcd = load_scaled(path)
    pcd = voxel_down(pcd, voxel_size)
    pcd = remove_outliers(pcd, nb_neighbors, std_ratio)
    pcd = estimate_normals(pcd, radius=normal_radius)
    return pcd
