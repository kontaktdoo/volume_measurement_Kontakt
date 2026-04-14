"""Interactive AABB crop with a prompt→visualize→iterate loop."""
from __future__ import annotations

import copy

import numpy as np
import open3d as o3d

from .viz import coord_frame


def _format_bounds(b: np.ndarray) -> str:
    return (
        f"x:[{b[0, 0]:+.4f},{b[1, 0]:+.4f}]  "
        f"y:[{b[0, 1]:+.4f},{b[1, 1]:+.4f}]  "
        f"z:[{b[0, 2]:+.4f},{b[1, 2]:+.4f}]"
    )


def _parse_six(text: str) -> np.ndarray | None:
    try:
        vals = [float(x) for x in text.replace(",", " ").split()]
    except ValueError:
        return None
    if len(vals) != 6:
        return None
    return np.array([[vals[0], vals[2], vals[4]],
                     [vals[1], vals[3], vals[5]]])


def _visualize_crop(pcd: o3d.geometry.PointCloud, bounds: np.ndarray) -> None:
    full = copy.deepcopy(pcd).paint_uniform_color([0.7, 0.7, 0.7])
    aabb = o3d.geometry.AxisAlignedBoundingBox(bounds[0], bounds[1])
    aabb.color = (1.0, 0.0, 0.0)
    kept = pcd.crop(aabb)
    kept.paint_uniform_color([0.1, 0.6, 0.1])
    o3d.visualization.draw_geometries(
        [full, kept, aabb, coord_frame(size=0.02)],
        window_name=f"Crop preview — {len(kept.points)} kept of {len(pcd.points)} "
                    f"({100*len(kept.points)/max(len(pcd.points),1):.1f}%)",
    )


def crop_interactive(
    pcd: o3d.geometry.PointCloud,
    initial: np.ndarray | None = None,
) -> np.ndarray:
    """Return 2x3 array [[xmin,ymin,zmin],[xmax,ymax,zmax]]."""
    aabb = pcd.get_axis_aligned_bounding_box()
    default_bounds = np.array([aabb.min_bound, aabb.max_bound])
    bounds = initial.copy() if initial is not None else default_bounds.copy()

    print()
    print("=== Interactive crop ===")
    print(f"Cloud AABB:  {_format_bounds(default_bounds)}")
    print("Enter 6 numbers: x_min x_max y_min y_max z_min z_max  (space or comma separated)")
    print("  v = visualize current crop")
    print("  r = reset to full AABB")
    print("  a = accept current bounds and continue")
    print()

    while True:
        print(f"Current:   {_format_bounds(bounds)}")
        user = input("> ").strip()
        if user == "a":
            return bounds
        if user == "v":
            _visualize_crop(pcd, bounds)
            continue
        if user == "r":
            bounds = default_bounds.copy()
            continue
        parsed = _parse_six(user)
        if parsed is None:
            print("  (parse error — need 6 numbers, or v/r/a)")
            continue
        bounds = parsed
        _visualize_crop(pcd, bounds)
