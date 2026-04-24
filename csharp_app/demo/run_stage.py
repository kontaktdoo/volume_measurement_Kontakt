"""Per-stage demo helper invoked by the C# Avalonia app (VolumenRunner).

Runs the volumen pipeline up to the requested stage and saves a single
matplotlib PNG for display in the app.

Usage:
    uv run python csharp_app/demo/run_stage.py \
        --run <scans_folder> \
        --stage {merge,align,ref,dbscan,mad,volume,all} \
        --config configs/run8_config.yaml

Output:
    csharp_app/demo/out/<stage>.png
    Volume printed as "V = <value> mL" on stdout when --stage is 'volume' or 'all'.
    Last line "[viz] <path>" points the caller at the image to display.
"""
from __future__ import annotations

import argparse
import copy
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg", force=True)
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d


ROOT = Path(__file__).resolve().parents[2]  # repo root (two up from this file)
OUT_DIR = ROOT / "csharp_app" / "demo" / "out"
OUT_DIR.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(ROOT))

from lib.config import load_config  # noqa: E402
from lib.merge_marker import merge_marker  # noqa: E402
from lib.preproc import scan1_centroid  # noqa: E402
from lib.volume import (  # noqa: E402
    cluster_largest, mad_filter, reference_filter, volume_delaunay,
)


STAGE_TITLES = {
    "merge":  "1. Merged scans (marker frame, no ICP)",
    "align":  "2. Plane-aligned + cropped",
    "ref":    "3. After reference-shape filter",
    "dbscan": "4. After DBSCAN largest cluster",
    "mad":    "5. After MAD spike filter",
    "volume": "6. Final cavity (volume integrated)",
    "all":    "Full pipeline — final cavity",
}


def render_top_down(pts: np.ndarray, title: str, out_png: Path, extra: str | None = None) -> None:
    """Simple top-down (x, y) scatter with z as a colour, saved to PNG."""
    if len(pts) == 0:
        fig = plt.figure(figsize=(9, 6))
        plt.text(0.5, 0.5, "(empty cloud)", ha="center", va="center", fontsize=16, color="#999")
        plt.axis("off")
        plt.title(title, fontsize=12, fontweight="bold")
        fig.savefig(out_png, dpi=110, bbox_inches="tight")
        plt.close(fig)
        return

    fig, (ax_xy, ax_xz) = plt.subplots(1, 2, figsize=(12, 6))
    fig.suptitle(title, fontsize=14, fontweight="bold")

    # Top-down scatter — Z as colour
    idx = np.random.default_rng(0).choice(len(pts), size=min(40000, len(pts)), replace=False)
    sub = pts[idx]
    s0 = ax_xy.scatter(sub[:, 0] * 1000, sub[:, 1] * 1000, c=sub[:, 2] * 1000,
                       cmap="viridis", s=1.2)
    ax_xy.set_xlabel("x (mm)"); ax_xy.set_ylabel("y (mm)")
    ax_xy.set_title("Top-down (x, y), coloured by z")
    ax_xy.set_aspect("equal")
    plt.colorbar(s0, ax=ax_xy, label="z (mm)")

    # Side view (x, z)
    ax_xz.scatter(sub[:, 0] * 1000, sub[:, 2] * 1000, c=sub[:, 1] * 1000,
                  cmap="plasma", s=1.2)
    ax_xz.set_xlabel("x (mm)"); ax_xz.set_ylabel("z (mm)")
    ax_xz.set_title("Side (x, z), coloured by y")
    ax_xz.axhline(0, color="k", ls="--", lw=0.7, alpha=0.4)

    text = f"{len(pts):,} points"
    if extra:
        text += "\n" + extra
    fig.text(0.02, 0.02, text, fontsize=10, family="monospace",
             color="#333", verticalalignment="bottom")

    plt.tight_layout(rect=[0, 0.03, 1, 0.96])
    fig.savefig(out_png, dpi=110, bbox_inches="tight")
    plt.close(fig)


def extract_through(stage: str, run_dir: Path, cfg) -> tuple[o3d.geometry.PointCloud, str]:
    """Run the pipeline up to ``stage`` and return the resulting cloud + a one-line extra-info string."""
    # 1. merge
    res = merge_marker(
        str(run_dir), voxel_size=cfg.icp.voxel_size, icp_threshold=cfg.icp.threshold,
        icp_max_iteration=cfg.icp.max_iteration, use_icp=cfg.icp.enabled,
        verbose=False, skip_indices=set(cfg.skip_scans),
    )
    merged = res.cloud
    if stage == "merge":
        return merged, f"merged {len(res.transforms)} scans in marker frame"

    # 2. align + crop
    if cfg.scan1_ref_centroid is not None:
        merged.translate(np.asarray(cfg.scan1_ref_centroid) - scan1_centroid(str(run_dir)))
    aligned = copy.deepcopy(merged).transform(cfg.plane_T)
    cropped = aligned.crop(o3d.geometry.AxisAlignedBoundingBox(cfg.crop_min, cfg.crop_max))
    if stage == "align":
        return cropped, f"cropped to {cfg.crop_min * 1000} .. {cfg.crop_max * 1000} mm"

    # 3. reference filter
    post = cropped
    if cfg.volume.reference_filter_enabled and cfg.volume.reference_filter_ply:
        p = ROOT / cfg.volume.reference_filter_ply
        if p.is_file():
            ref = o3d.io.read_point_cloud(str(p))
            post = reference_filter(
                post, ref, tol=cfg.volume.reference_filter_tol,
                icp_align=cfg.volume.reference_filter_icp,
                icp_threshold=cfg.volume.reference_filter_icp_threshold, verbose=False,
            )
    if stage == "ref":
        return post, f"ref_filter tol={cfg.volume.reference_filter_tol*1000:.1f} mm"

    # 4. DBSCAN
    largest = cluster_largest(
        post, eps=cfg.dbscan.eps, min_points=cfg.dbscan.min_points,
        eps_auto=cfg.dbscan.eps_auto, eps_auto_mult=cfg.dbscan.eps_auto_mult,
    )
    if stage == "dbscan":
        return largest, f"DBSCAN eps={cfg.dbscan.eps*1000:.1f} mm"

    # 5. MAD
    final = largest
    if cfg.volume.mad_k > 0:
        final = mad_filter(final, k=cfg.volume.mad_k, n_neighbors=cfg.volume.mad_neighbors)
    return final, f"mad_k={cfg.volume.mad_k}"


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--run", required=True)
    p.add_argument("--stage", default="all",
                   choices=list(STAGE_TITLES.keys()))
    p.add_argument("--config", default="configs/run8_config.yaml")
    args = p.parse_args()

    cfg = load_config(args.config if Path(args.config).is_absolute() else ROOT / args.config)
    run_dir = Path(args.run)
    stage_effective = "mad" if args.stage in ("volume", "all") else args.stage

    cloud, extra = extract_through(stage_effective, run_dir, cfg)
    pts = np.asarray(cloud.points)

    title = STAGE_TITLES.get(args.stage, args.stage)
    out_png = OUT_DIR / f"{args.stage}.png"

    volume_line = ""
    if args.stage in ("volume", "all") and len(pts) >= 3:
        v = volume_delaunay(cloud)["mL"]
        volume_line = f"V = {v:.3f} mL"
        print(volume_line, flush=True)
        extra = (extra + "   " if extra else "") + volume_line

    render_top_down(pts, title, out_png, extra=extra)
    print(f"[viz] {out_png}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
