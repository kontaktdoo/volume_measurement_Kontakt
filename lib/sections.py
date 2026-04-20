"""Cavity cross-section areas at fixed Z levels.

Diagnostic only — not used by the volume integral. The idea is: if the
volume changes run-to-run, a cross-section area profile tells us *where*
along the cavity depth the change lives. This is the thesis's ring-gauge-at-
-3/-5/-10-mm idea applied to mould halves.

Implementation uses the **same fixed XY grid** that ``cavity_qc`` /
``volume_heightmap`` build — specifically
``lib.volume.build_cavity_heightmap``. At each z_level we count the cells
whose per-cell heightmap Z is at or below z_level; area = n_cells ×
cell_area. This is mathematically the 2D region enclosed by the z=z_level
contour of the cavity surface — exactly what "section area at depth Z"
should mean — without the slab-thickness tuning, convex-hull inflation on
concave outlines, or degenerate-hull failure modes of a point-cloud slab
approach.

Not safe on geometries with overhangs / multi-valued Z. For our half-cavity
(single-valued depth function over XY, same assumption the Delaunay volume
makes) this is exact.
"""
from __future__ import annotations

import numpy as np
import open3d as o3d

from .volume import build_cavity_heightmap


MM_TO_M = 1.0 / 1000.0

# Grid resolution for the heightmap used as section-area backbone. Matches
# the default in ``cavity_qc`` so a single grid serves both diagnostics.
DEFAULT_GRID_RES_M = 0.0005


def section_areas_from_heightmap(
    heightmap: dict,
    z_levels_mm: list[float],
) -> dict[float, float]:
    """Compute section areas given an already-built heightmap.

    Args:
        heightmap: dict as returned by :func:`lib.volume.build_cavity_heightmap`.
            Expected keys: ``z_grid`` (float array with NaN where empty),
            ``occupied`` (bool array), ``grid_res`` (cell size in metres).
        z_levels_mm: list of z-levels in millimetres (negative = below plane).

    Returns:
        dict ``{z_level_mm: area_m2}``. Missing cells (NaN in z_grid) do not
        contribute; section area at a given z is cell_area × number of
        occupied cells whose Z is ≤ z_level.
    """
    z_grid = heightmap.get("z_grid")
    occupied = heightmap.get("occupied")
    grid_res = float(heightmap.get("grid_res", DEFAULT_GRID_RES_M))
    cell_area_m2 = grid_res * grid_res
    out: dict[float, float] = {}
    if z_grid is None or occupied is None or z_grid.size == 0:
        return {float(z): 0.0 for z in z_levels_mm}

    # z_grid has NaN in empty cells. A NaN comparison yields False, which
    # correctly excludes empties from both branches below.
    for z_mm in z_levels_mm:
        z_m = float(z_mm) * MM_TO_M
        mask = occupied & (z_grid <= z_m)
        n = int(mask.sum())
        out[float(z_mm)] = float(n) * cell_area_m2
    return out


def section_areas(
    pcd: o3d.geometry.PointCloud,
    z_levels_mm: list[float],
    grid_res_m: float = DEFAULT_GRID_RES_M,
    heightmap: dict | None = None,
) -> dict[float, float]:
    """Compute cavity cross-section areas at each z_level.

    Thin wrapper that builds a heightmap if one isn't supplied. Callers
    that already have a heightmap (e.g. because they just called
    ``cavity_qc`` with the same grid) should pass it in to avoid the
    second grid build.

    Args:
        pcd: point cloud in the plane-aligned frame (top plane at z=0,
            cavity at z<0), already cropped to the cavity region.
        z_levels_mm: list of z-levels in millimetres. Negative = below plane.
        grid_res_m: grid cell size in metres. Matches ``cavity_qc``'s default.
        heightmap: optional pre-built heightmap (from build_cavity_heightmap).

    Returns:
        dict ``{z_level_mm: area_m2}`` — keys match the input z_levels_mm,
        values are areas in m². Empty-cavity input → all-zero dict.
    """
    if heightmap is None:
        heightmap = build_cavity_heightmap(pcd, grid_res=grid_res_m)
    return section_areas_from_heightmap(heightmap, z_levels_mm)


def section_area_key(z_mm: float) -> str:
    """Column-name suffix for a z_level. z=-5 → 'z-5'. Used in CSV headers
    and cache keys so a float z_level round-trips through YAML/CSV/JSON
    without ``.`` or ``-`` parsing ambiguity."""
    if float(z_mm).is_integer():
        return f"z{int(z_mm):+d}"
    return f"z{z_mm:+.2f}"
