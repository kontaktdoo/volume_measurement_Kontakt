"""Visualization helpers.

The color legend is rendered to a PNG and opened with the system image viewer.
Going through the OS image viewer (xdg-open / open) avoids matplotlib's Qt
event loop fighting Open3D's event loop — matplotlib Qt windows freeze when
draw_geometries takes over the GUI thread.
"""
from __future__ import annotations

import os
import subprocess
import tempfile
from pathlib import Path
from typing import Sequence

import matplotlib
matplotlib.use("Agg", force=True)  # headless rendering; no GUI needed for PNG
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d


_LEGEND_PNG = Path(tempfile.gettempdir()) / "volumen_legend.png"
_legend_proc: subprocess.Popen | None = None


def coord_frame(size: float = 0.02) -> o3d.geometry.TriangleMesh:
    return o3d.geometry.TriangleMesh.create_coordinate_frame(size=size)


def show(
    *geoms: o3d.geometry.Geometry,
    window_name: str = "preview",
    add_frame: bool = True,
    frame_size: float = 0.02,
) -> None:
    items = list(geoms)
    if add_frame:
        items.append(coord_frame(frame_size))
    o3d.visualization.draw_geometries(items, window_name=window_name)


def _render_legend_png(
    names: Sequence[str],
    colors: Sequence[tuple[float, float, float]],
    title: str,
    out_path: Path,
) -> None:
    n = len(names)
    fig, ax = plt.subplots(figsize=(4.2, max(2.0, 0.35 * n + 0.4)))
    for i, (name, c) in enumerate(zip(names, colors)):
        y = n - 1 - i  # top-to-bottom
        ax.barh(y, 1.0, color=c, edgecolor="black", linewidth=0.5)
        luminance = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]
        text_color = "white" if luminance < 0.55 else "black"
        ax.text(0.5, y, f"[{i}] {name}", ha="center", va="center",
                color=text_color, fontsize=10, fontweight="bold")
    ax.set_xlim(0, 1)
    ax.set_ylim(-0.5, n - 0.5)
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title(title, fontsize=11)
    for spine in ax.spines.values():
        spine.set_visible(False)
    fig.tight_layout()
    fig.savefig(str(out_path), dpi=140, bbox_inches="tight")
    plt.close(fig)


def _open_with_viewer(path: Path) -> str | None:
    """Spawn a system image viewer as an independent process. Returns the
    opener command used, or None if none worked.
    """
    global _legend_proc
    for opener in ("xdg-open", "open"):
        try:
            _legend_proc = subprocess.Popen(
                [opener, str(path)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,  # detach from our process group
            )
            return opener
        except FileNotFoundError:
            continue
        except Exception:
            continue
    return None


def show_color_legend(
    names: Sequence[str],
    colors: Sequence[tuple[float, float, float]],
    title: str = "Scan → Color legend",
) -> None:
    """Render the legend to a PNG and open it with the system image viewer.

    Uses a detached subprocess so the viewer's event loop does NOT interact
    with Open3D's event loop. Safe to call even while an Open3D window is up.
    """
    try:
        _render_legend_png(names, colors, title, _LEGEND_PNG)
    except Exception as e:
        print(f"[legend] could not render PNG: {e}", flush=True)
        return
    print(f"[legend] written to {_LEGEND_PNG}", flush=True)

    opener = _open_with_viewer(_LEGEND_PNG)
    if opener:
        print(f"[legend] opened via '{opener}'.  (if no window: open the file manually)", flush=True)
    else:
        print(f"[legend] no image viewer found — open the PNG manually.", flush=True)


def close_color_legend() -> None:
    """Kill the spawned viewer process, if any. Safe to call multiple times."""
    global _legend_proc
    if _legend_proc is not None and _legend_proc.poll() is None:
        try:
            _legend_proc.terminate()
        except Exception:
            pass
    _legend_proc = None
