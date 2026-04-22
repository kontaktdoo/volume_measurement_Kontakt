"""YAML config save/load for calibration results."""
from __future__ import annotations

from dataclasses import dataclass, field, asdict
from pathlib import Path

import numpy as np
import yaml


def _to_native(x):
    """Recursively convert numpy scalars/arrays to native Python types so
    yaml.safe_dump doesn't choke on np.float64 etc."""
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (list, tuple)):
        return [_to_native(v) for v in x]
    if isinstance(x, dict):
        return {k: _to_native(v) for k, v in x.items()}
    if hasattr(x, "item") and not isinstance(x, (str, bytes)):
        try:
            return x.item()
        except (ValueError, AttributeError):
            return x
    return x


@dataclass
class IcpParams:
    voxel_size: float = 0.001
    threshold: float = 0.0005
    max_iteration: int = 200
    enabled: bool = False


@dataclass
class DbscanParams:
    eps: float = 0.003
    min_points: int = 10
    # If True, eps is auto-derived from median nearest-neighbor distance
    # of the preview cloud × eps_auto_mult. The manual eps value is ignored.
    eps_auto: bool = False
    eps_auto_mult: float = 2.0


@dataclass
class VolumeParams:
    # Voxel size for the final volume computation. If smaller than
    # icp.voxel_size, the pipeline re-loads scans at this finer resolution
    # (applying the ICP transforms from the coarser merge). Set to 0 for
    # full resolution. Default matches icp.voxel_size (no rebuild).
    voxel_size: float = 0.001
    # MAD-based spike filter applied after DBSCAN, before volume integral.
    # 0 = disabled. 3.0 = removes only clear spikes. 2.5 = moderate.
    mad_k: float = 0.0
    mad_neighbors: int = 30
    # Minimum points per heightmap cell. Cells with fewer points are
    # removed before the heightmap integral. Morphological filling then
    # interpolates small gaps.
    # 1 = keep all cells (default, best std=0.10).
    # 2 = remove single-point cells (removes noise, but slightly worse std=0.15).
    min_pts_per_cell: int = 1
    # When True: right after crop and before DBSCAN, keep only the topmost
    # (max-Z) point per XY grid cell in the plane-aligned frame. Removes
    # through-wall / multipath ghosts that sit under the real cavity
    # surface (common on dense merges where ghosts become part of the
    # largest cluster). See lib.volume.keep_topmost_per_cell.
    topmost_filter: bool = False
    # Grid resolution (metres) for the topmost-per-cell filter. 0.5 mm
    # matches the heightmap grid.
    topmost_grid_res: float = 0.0005
    # Cell-median-reject filter (Approach B): for each XY cell, reject
    # points whose Z deviates more than ``cell_median_reject_tol`` from
    # that cell's median Z. See lib.volume.cell_median_reject.
    # 0 = disabled (default). 0.002 = ±2 mm tolerance is the typical
    # "preserves 0.5 mm papers / dents, rejects multipath ghosts" setting.
    cell_median_reject_tol: float = 0.0
    # XY cell size for cell_median_reject. 1 mm default — with a 24-scan
    # merge each cell averages ~12 points → median is robust.
    cell_median_reject_grid_res: float = 0.001
    # Reference-based filter (Approach A): reject points whose distance
    # to the nearest point in a saved reference cavity cloud exceeds
    # reference_filter_tol. The reference is a PLY with the cleaned
    # cavity from a known-good run (e.g. runs_5 processed with its
    # usual pipeline). See lib.volume.reference_filter.
    #
    # Master switch for the whole reference-filter step. When False the
    # step is skipped regardless of the other reference_filter_* fields.
    # Letting you turn it off without losing the PLY path (handy for A/B
    # tests or when you want to use a config as a template).
    reference_filter_enabled: bool = True
    # "" (empty string) = disabled. Otherwise a path to a PLY file.
    reference_filter_ply: str = ""
    # Tolerance in metres. 2 mm preserves sub-mm features (papers, dents)
    # while rejecting multipath ghosts and bridged artifacts.
    reference_filter_tol: float = 0.002
    # Whether to ICP-align the input to the reference before filtering.
    # Useful when marker-plate drift has moved the new scans several mm
    # relative to the reference. Set False if they're already in the
    # same frame (e.g. same session).
    reference_filter_icp: bool = True
    # ICP correspondence threshold (metres). Loose (5 mm) handles the
    # ~1–2 cm session-to-session drift we see between runs_5 and runs_8.
    reference_filter_icp_threshold: float = 0.005
    # Smoothed-heightmap volume method (opt-in).
    #   0.0  = use volume_delaunay (current default; back-compat).
    #   >0.0 = use volume_heightmap_smooth with Gaussian σ = smooth_sigma_mm.
    # At σ ≈ 0.5 mm the "stacked scans" Z jitter (~0.3 mm std) is averaged
    # out and ≥ 1 mm features (paper dents) keep ≥ 85 % of amplitude.
    smooth_sigma_mm: float = 0.0
    # Morphological kernel (cells) for closing + opening + neighbour-mean
    # fill in the smoothed heightmap. Same semantics as volume_heightmap's
    # morph_kernel; 3 matches the existing hole-seal behaviour.
    smooth_morph_kernel: int = 3


# Default cavity-section levels (metres, negative = below plane) for the
# per-run cross-section area diagnostic. Picked to cover most bottle mould
# cavities (typical depth 20–40 mm). Override per-config via
# ``section_z_levels_mm`` if the mould is shallower or deeper.
DEFAULT_SECTION_Z_LEVELS_MM: list[float] = [-2.0, -5.0, -10.0, -15.0, -20.0]


@dataclass
class CalibConfig:
    strategy: str = "marker"
    scan1_ref_centroid: list[float] | None = None
    # 3D points (in the un-transformed merged-cloud frame) picked by the user
    # on the top plane during setup. Saved so a later run can offer to reuse
    # them instead of re-picking.
    plane_points: list[list[float]] = field(default_factory=list)
    plane_transform: list[list[float]] = field(default_factory=lambda: np.eye(4).tolist())
    # RMS distance (mm) of the saved plane_points from the plane they define.
    # Low (<~0.05 mm) = user picked truly flat extremities. High = user picked
    # across a curved/grooved region; plane-to-cavity Z bias is likely.
    # None means the residual was not recorded (older configs).
    plane_fit_residual_mm: float | None = None
    crop_min: list[float] = field(default_factory=lambda: [-1.0, -1.0, -1.0])
    crop_max: list[float] = field(default_factory=lambda: [1.0, 1.0, 1.0])
    skip_scans: list[int] = field(default_factory=list)
    icp: IcpParams = field(default_factory=IcpParams)
    dbscan: DbscanParams = field(default_factory=DbscanParams)
    volume: VolumeParams = field(default_factory=VolumeParams)
    # Z-levels (millimetres, negative = below plane) at which we compute
    # cavity cross-section areas as a per-run diagnostic. Not used by the
    # volume integral itself; purely a shape-stability QC metric.
    section_z_levels_mm: list[float] = field(
        default_factory=lambda: list(DEFAULT_SECTION_Z_LEVELS_MM)
    )

    @property
    def plane_T(self) -> np.ndarray:
        return np.asarray(self.plane_transform, dtype=float)

    @property
    def crop_bounds(self) -> np.ndarray:
        return np.array([self.crop_min, self.crop_max], dtype=float)


def save_config(path: str | Path, cfg: CalibConfig) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    d = _to_native({
        "strategy": cfg.strategy,
        "scan1_ref_centroid": cfg.scan1_ref_centroid,
        "plane_points": cfg.plane_points,
        "plane_transform": cfg.plane_transform,
        "plane_fit_residual_mm": cfg.plane_fit_residual_mm,
        "crop_min": list(cfg.crop_min),
        "crop_max": list(cfg.crop_max),
        "skip_scans": list(cfg.skip_scans),
        "icp": asdict(cfg.icp),
        "dbscan": asdict(cfg.dbscan),
        "volume": asdict(cfg.volume),
        "section_z_levels_mm": list(cfg.section_z_levels_mm),
    })
    with open(p, "w") as f:
        yaml.safe_dump(d, f, sort_keys=False, default_flow_style=False)


def load_config(path: str | Path) -> CalibConfig:
    with open(path) as f:
        d = yaml.safe_load(f)
    raw_centroid = d.get("scan1_ref_centroid")
    raw_residual = d.get("plane_fit_residual_mm")
    raw_sections = d.get("section_z_levels_mm")
    return CalibConfig(
        strategy=d.get("strategy", "marker"),
        scan1_ref_centroid=list(raw_centroid) if raw_centroid else None,
        plane_points=[list(p) for p in d.get("plane_points", [])],
        plane_transform=d["plane_transform"],
        plane_fit_residual_mm=(
            float(raw_residual) if raw_residual is not None else None
        ),
        crop_min=d["crop_min"],
        crop_max=d["crop_max"],
        skip_scans=list(d.get("skip_scans", [])),
        icp=IcpParams(**d.get("icp", {})),
        dbscan=DbscanParams(**d.get("dbscan", {})),
        volume=VolumeParams(**d.get("volume", {})),
        section_z_levels_mm=(
            [float(z) for z in raw_sections]
            if raw_sections is not None
            else list(DEFAULT_SECTION_Z_LEVELS_MM)
        ),
    )
