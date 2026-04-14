"""Robot-kinematics merge.

Loads ``cam_scN.ply`` (camera-frame scans), places each into the robot base
frame using the corresponding ``aascan0N`` robtarget from a RAPID file, then
does a sequential pairwise point-to-plane ICP refinement identical to the
marker-space path.

Frame chain:
    cam_scN.ply            — points in camera frame (from scanner)
    aascan0N  (RAPID)      — camera pose in base frame (the ABB tool is
                             `t3dcam` which already bakes in the hand-eye
                             calibration; matrix_calib_3D.txt translation ==
                             t3dcam tool translation, confirmed)
    P_base = aascan0N @ P_cam

So the raw transform from pozicije.txt takes cam_scN.ply directly into the
robot's base frame. ICP afterward corrects small residual calibration drift.
"""
from __future__ import annotations

import copy
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R

from .io_plys import list_camera_scans, scan_index
from .merge_marker import (
    IcpStats,
    MergeResult,
    _pairwise_icp,
    _rainbow_colors,
    _show_step,
    color_name,
)
from .preproc import preprocess
from .rapid import parse_robtargets, scan_poses


def _quat_wxyz_to_transform(xyz_mm: np.ndarray, quat_wxyz: np.ndarray) -> np.ndarray:
    """Build a 4x4 transform (meters) from an ABB (xyz_mm, quat_WXYZ) pose."""
    # scipy wants [qx, qy, qz, qw]
    quat_xyzw = np.array([quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]])
    T = np.eye(4)
    T[:3, :3] = R.from_quat(quat_xyzw).as_matrix()
    T[:3, 3] = xyz_mm / 1000.0
    return T


def _scan_num(path: Path) -> int:
    return scan_index(path, "cam_sc")


def merge_robot(
    run_dir: str | Path,
    poses_file: str | Path,
    voxel_size: float = 0.001,
    icp_threshold: float = 0.0005,
    icp_max_iteration: int = 200,
    verbose: bool = True,
    use_icp: bool = True,
    step_viz: bool = False,
    rainbow: bool = False,
    skip_indices: set[int] | None = None,
) -> MergeResult:
    """Robot-kinematics analogue of merge_marker. Returns a MergeResult."""
    skip_indices = skip_indices or set()

    rt = parse_robtargets(poses_file)
    poses = scan_poses(rt, prefix="aascan")
    if not poses:
        raise ValueError(
            f"No aascan* robtargets in {poses_file}. "
            f"(Got {sorted(rt.keys())})"
        )

    all_files = list_camera_scans(run_dir)
    files = [f for f in all_files if _scan_num(f) not in skip_indices]
    if verbose:
        print(
            f"[merge_robot] {len(files)}/{len(all_files)} scans from {run_dir} "
            f"(icp={use_icp})"
        )
        print(f"[merge_robot] {len(poses)} poses loaded from {poses_file}")
        if skip_indices:
            print(f"  skipping scan indices: {sorted(skip_indices)}")

    # Preprocess each scan + apply its robot pose
    clouds: list[o3d.geometry.PointCloud] = []
    for f in files:
        idx = _scan_num(f)
        if idx not in poses:
            raise KeyError(
                f"No robot pose found for scan {idx} (expected "
                f"aascan{idx} or aascan0{idx} in {poses_file}; "
                f"have {sorted(poses.keys())})"
            )
        if verbose:
            print(f"  loading {f.name}  applying aascan{idx:02d}")
        pcd = preprocess(f, voxel_size=voxel_size)
        T = _quat_wxyz_to_transform(*poses[idx])
        pcd.transform(T)
        clouds.append(pcd)

    # Legend (optional)
    colors = _rainbow_colors(len(clouds)) if rainbow or step_viz else None
    if colors is not None and verbose:
        print()
        print("########################################################")
        print("##  COLOR LEGEND — robot-kinematics merge            ##")
        print("########################################################")
        for i, f in enumerate(files):
            r_, g_, b_ = colors[i]
            print(
                f"  [{i}]  {f.name:<16}  rgb=({r_:.2f},{g_:.2f},{b_:.2f})  "
                f"≈ {color_name(i, len(files))}"
            )
        print("########################################################")
        print()
        from .viz import show_color_legend
        show_color_legend(
            [f.name for f in files],
            colors,
            title="Scan → Color (robot-kinematics)",
        )

    transforms = [np.eye(4)]
    stats: list[IcpStats] = []

    first = copy.deepcopy(clouds[0])
    if colors is not None:
        first.paint_uniform_color(colors[0])
    merged = first

    if step_viz:
        _show_step(
            merged, 0, len(clouds),
            name=files[0].name, note="reference (robot pose applied)",
        )

    for i in range(1, len(clouds)):
        if use_icp:
            reg = _pairwise_icp(
                clouds[i], clouds[i - 1], icp_threshold, icp_max_iteration
            )
            rel_T = reg.transformation
            fitness, rmse = reg.fitness, reg.inlier_rmse
        else:
            rel_T = np.eye(4)
            fitness, rmse = float("nan"), float("nan")

        cum_T = transforms[i - 1] @ rel_T
        transforms.append(cum_T.copy())
        stats.append(IcpStats((i, i - 1), fitness, rmse))
        if verbose:
            tag = "icp" if use_icp else "raw"
            print(
                f"  {tag} {files[i].name}->{files[i-1].name}: "
                f"fitness={fitness:.4f} rmse={rmse:.5f} "
                f"|t|={np.linalg.norm(rel_T[:3,3])*1000:.2f}mm"
            )
        moved = copy.deepcopy(clouds[i]).transform(cum_T)
        if colors is not None:
            moved.paint_uniform_color(colors[i])
        merged += moved

        if step_viz:
            _show_step(
                merged, i, len(clouds),
                name=files[i].name,
                note=(
                    f"fitness={fitness:.3f} rmse={rmse:.5f}"
                    if use_icp
                    else "raw (no ICP)"
                ),
            )

    if verbose:
        ok = [s for s in stats if not np.isnan(s.fitness)]
        if ok:
            print(
                f"[merge_robot] done: {len(merged.points)} pts, "
                f"mean_fitness={float(np.mean([s.fitness for s in ok])):.4f} "
                f"mean_rmse={float(np.mean([s.inlier_rmse for s in ok])):.5f}"
            )
        else:
            print(f"[merge_robot] done: {len(merged.points)} pts (no ICP)")

    return MergeResult(cloud=merged, transforms=transforms, icp_stats=stats)
