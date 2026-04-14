"""Marker-space merge: load mark_sc*.ply, sequential pairwise ICP refinement.

Strategy: scans are already in the calibration-plate frame, so the initial
transform between consecutive scans is close to identity. We run point-to-plane
ICP from scan i to scan i-1 to correct residual marker-detection error, then
compose cumulative transforms in the frame of scan 0.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import open3d as o3d
import matplotlib.cm as cm

from .io_plys import list_marker_scans, scan_index
from .preproc import preprocess


def _scan_num(path: Path) -> int:
    return scan_index(path, "mark_sc")


def _rainbow_colors(n: int) -> list[tuple[float, float, float]]:
    cmap = cm.get_cmap("hsv", n)
    return [tuple(cmap(i)[:3]) for i in range(n)]


_COLOR_NAMES = [
    "RED", "ORANGE", "YELLOW", "YELLOW-GREEN", "GREEN",
    "CYAN", "BLUE", "PURPLE", "MAGENTA", "PINK",
]


def color_name(index: int, total: int) -> str:
    """Approximate human-readable name for the hsv(total)[index] color."""
    # hsv cycles 0..1 over `total` steps; map to 10 bins
    hue_step_in_10 = int(round((index / max(total, 1)) * 10)) % 10
    return _COLOR_NAMES[hue_step_in_10]


@dataclass
class IcpStats:
    pair: tuple[int, int]
    fitness: float
    inlier_rmse: float


@dataclass
class MergeResult:
    cloud: o3d.geometry.PointCloud
    transforms: list[np.ndarray] = field(default_factory=list)
    icp_stats: list[IcpStats] = field(default_factory=list)

    @property
    def mean_fitness(self) -> float:
        if not self.icp_stats:
            return float("nan")
        return float(np.mean([s.fitness for s in self.icp_stats]))

    @property
    def mean_rmse(self) -> float:
        if not self.icp_stats:
            return float("nan")
        return float(np.mean([s.inlier_rmse for s in self.icp_stats]))


def _pairwise_icp(
    source: o3d.geometry.PointCloud,
    target: o3d.geometry.PointCloud,
    threshold: float,
    max_iteration: int,
) -> o3d.pipelines.registration.RegistrationResult:
    return o3d.pipelines.registration.registration_icp(
        source,
        target,
        threshold,
        np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=max_iteration),
    )


def merge_marker(
    run_dir: str | Path,
    voxel_size: float = 0.001,
    icp_threshold: float = 0.002,
    icp_max_iteration: int = 200,
    verbose: bool = True,
    use_icp: bool = True,
    step_viz: bool = False,
    rainbow: bool = False,
    skip_indices: set[int] | None = None,
) -> MergeResult:
    skip_indices = skip_indices or set()
    all_files = list_marker_scans(run_dir)
    files = [f for f in all_files if _scan_num(f) not in skip_indices]
    if verbose:
        print(f"[merge_marker] {len(files)}/{len(all_files)} scans from {run_dir} (icp={use_icp})")
        if skip_indices:
            print(f"  skipping scan indices: {sorted(skip_indices)}")
    clouds = []
    for f in files:
        if verbose:
            print(f"  loading {f.name}")
        clouds.append(preprocess(f, voxel_size=voxel_size))

    colors = _rainbow_colors(len(clouds)) if rainbow or step_viz else None
    if colors is not None and verbose:
        print("", flush=True)
        print("########################################################", flush=True)
        print("##  COLOR LEGEND (to spot a shifted scan)             ##", flush=True)
        print("########################################################", flush=True)
        for i, f in enumerate(files):
            r, g, b = colors[i]
            print(
                f"  [{i}]  {f.name:<16}  rgb=({r:.2f},{g:.2f},{b:.2f})  ≈ {color_name(i, len(files))}",
                flush=True,
            )
        print("########################################################", flush=True)
        print("", flush=True)
        # Pop a matplotlib legend window so user can see it next to the 3D viz
        from .viz import show_color_legend
        show_color_legend([f.name for f in files], colors,
                          title="Scan → Color legend (keep open)")

    transforms = [np.eye(4)]
    stats: list[IcpStats] = []

    # scan 0 is the reference
    first = copy.deepcopy(clouds[0])
    if colors is not None:
        first.paint_uniform_color(colors[0])
    merged = first

    if step_viz:
        _show_step(merged, 0, len(clouds), name=files[0].name, note="reference")

    for i in range(1, len(clouds)):
        if use_icp:
            reg = _pairwise_icp(clouds[i], clouds[i - 1], icp_threshold, icp_max_iteration)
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
                f"  {tag} {files[i].name}→{files[i-1].name}: "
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
                note=f"fitness={fitness:.3f} rmse={rmse:.5f}" if use_icp else "raw (no ICP)",
            )

    if verbose:
        ok = [s for s in stats if not np.isnan(s.fitness)]
        if ok:
            print(
                f"[merge_marker] done: {len(merged.points)} pts, "
                f"mean_fitness={float(np.mean([s.fitness for s in ok])):.4f} "
                f"mean_rmse={float(np.mean([s.inlier_rmse for s in ok])):.5f}"
            )
        else:
            print(f"[merge_marker] done: {len(merged.points)} pts (no ICP)")
    return MergeResult(cloud=merged, transforms=transforms, icp_stats=stats)


def _show_step(
    merged: o3d.geometry.PointCloud,
    step: int,
    total: int,
    name: str = "",
    note: str = "",
) -> None:
    """Visualize a single merge step — close window to continue.

    Window title embeds the scan filename so you know exactly which scan was
    added at this step. Normals are stripped for display so the per-scan
    rainbow colors render without lighting wash.
    """
    from .viz import coord_frame
    display = copy.deepcopy(merged)
    display.normals = o3d.utility.Vector3dVector()  # strip for flat color render
    geoms = [display, coord_frame(size=0.02)]
    title = f"[step {step}/{total - 1}] added {name}"
    if note:
        title += f"  ({note})"
    title += "  — close to continue"
    print(f"  step {step}/{total-1}: added {name}  {note}", flush=True)
    o3d.visualization.draw_geometries(geoms, window_name=title)
