"""volumen — cylindrical-mould cavity volume measurement from multi-view 3D scans.

Subcommands:
    setup      Interactive one-time configuration per mould:
               merge → pick top plane → fine-tune angles → set XYZ crop →
               volume → save YAML.  (Aliases: calibrate)
    measure    Non-interactive: reads saved YAML, runs same merge, applies
               saved plane + crop + DBSCAN + volume. Reproducible per run.
    inspect    Diagnostic: merge + rainbow colors, no plane/crop/volume.
"""
from __future__ import annotations

import argparse
import copy
from pathlib import Path

import numpy as np
import open3d as o3d

from lib.config import CalibConfig, DbscanParams, IcpParams, load_config, save_config
from lib.crop import crop_interactive
from lib.diag_cross import cross_compare
from lib.merge_marker import merge_marker
from lib.plane import (
    adjust_rotation_interactive,
    pick_plane_interactive,
    plane_from_points,
)
from lib.tune_gui import tune_dbscan, tune_tilt_and_crop
from lib.viz import coord_frame, show
from lib.volume import (
    build_closed_volume_mesh,
    cluster_largest,
    print_volume,
    verify_closed_mesh,
    volume_delaunay,
)


# ----------------------------------------------------------------------- helpers


def _strategy_merger(strategy: str):
    if strategy == "marker":
        return merge_marker
    raise NotImplementedError(f"strategy={strategy!r} lands in a later milestone")


def _parse_skip(raw: str | None) -> set[int]:
    if not raw:
        return set()
    return {int(x) for x in raw.replace(",", " ").split()}


def _run_merge(cfg: CalibConfig, run_dir: str):
    merger = _strategy_merger(cfg.strategy)
    return merger(
        run_dir,
        voxel_size=cfg.icp.voxel_size,
        icp_threshold=cfg.icp.threshold,
        icp_max_iteration=cfg.icp.max_iteration,
        verbose=True,
        use_icp=cfg.icp.enabled,
        skip_indices=set(cfg.skip_scans),
    )


def _apply_plane_crop(
    merged: o3d.geometry.PointCloud, cfg: CalibConfig
) -> o3d.geometry.PointCloud:
    aligned = copy.deepcopy(merged).transform(cfg.plane_T)
    aabb = o3d.geometry.AxisAlignedBoundingBox(cfg.crop_min, cfg.crop_max)
    return aligned.crop(aabb)


# ----------------------------------------------------------------------- setup


def _prompt_yn(question: str, default_yes: bool = True) -> bool:
    hint = "[Y/n]" if default_yes else "[y/N]"
    while True:
        ans = input(f"{question} {hint} ").strip().lower()
        if ans == "":
            return default_yes
        if ans in ("y", "yes"):
            return True
        if ans in ("n", "no"):
            return False


def _load_prior_config(path: str) -> CalibConfig | None:
    p = Path(path)
    if not p.is_file():
        return None
    try:
        return load_config(p)
    except Exception as e:
        print(f"[setup] could not read existing {p}: {e}")
        return None


def cmd_setup(args: argparse.Namespace) -> None:
    """Interactive one-time configuration. Produces a YAML usable by `measure`.

    If the output YAML already exists, offer to reuse saved plane points and
    seed the tune GUI with the saved tilt+crop so the user only has to confirm
    or adjust — no need to re-pick from scratch.
    """
    skip = _parse_skip(args.skip)
    prior = _load_prior_config(args.out)

    cfg = CalibConfig(
        strategy=args.strategy,
        skip_scans=sorted(skip),
        icp=IcpParams(
            voxel_size=args.voxel_size,
            threshold=args.icp_threshold,
            max_iteration=args.icp_iter,
            enabled=not args.no_icp,
        ),
        dbscan=DbscanParams(eps=args.dbscan_eps, min_points=args.dbscan_min_points),
    )

    print("\n" + "=" * 72)
    print(f"  SETUP  strategy={cfg.strategy}  icp={cfg.icp.enabled}  skip={cfg.skip_scans or 'none'}")
    if prior is not None:
        print(f"  existing config loaded from {args.out}")
        print(f"    plane_points : {len(prior.plane_points)}")
        print(f"    crop_min/max : {prior.crop_min} .. {prior.crop_max}")
    print("=" * 72)

    # 1. merge
    result = _run_merge(cfg, args.run)
    merged = result.cloud
    print(f"\nMerged cloud: {len(merged.points)} points. Close window to continue.")
    display = copy.deepcopy(merged)
    display.normals = o3d.utility.Vector3dVector()
    show(display, window_name="Merged cloud — close to continue")

    # 2. plane points: reuse from prior config if available + user accepts
    saved_plane_points: np.ndarray | None = None
    reuse_plane = False
    if prior is not None and len(prior.plane_points) >= 3:
        saved_plane_points = np.asarray(prior.plane_points, dtype=float)
        print(f"\nFound {len(saved_plane_points)} saved plane points in {args.out}.")
        # Visualize them on the merged cloud so user can decide
        spheres = []
        for p in saved_plane_points:
            s = o3d.geometry.TriangleMesh.create_sphere(radius=0.003)
            s.translate(p)
            s.paint_uniform_color([1.0, 0.2, 0.2])
            spheres.append(s)
        viz_cloud = copy.deepcopy(merged)
        viz_cloud.normals = o3d.utility.Vector3dVector()
        print("Opening preview — red spheres = saved plane points. Close to continue.")
        o3d.visualization.draw_geometries(
            [viz_cloud] + spheres,
            window_name="Saved plane points (red) — close to continue",
        )
        reuse_plane = _prompt_yn("Reuse these saved plane points?", default_yes=True)

    if reuse_plane:
        print("[setup] reusing saved plane points (no picker).")
        T_plane = plane_from_points(saved_plane_points, np.asarray(merged.points))
        picked_pts = saved_plane_points
    else:
        print("\n--- pick top plane ---")
        print("Shift+click ≥3 points on the TOP flat surface of the mould, then press Q.")
        T_plane, picked_pts = pick_plane_interactive(merged)
    cfg.plane_points = [list(map(float, p)) for p in picked_pts]

    aligned = copy.deepcopy(merged).transform(T_plane)
    aligned.normals = o3d.utility.Vector3dVector()

    # 3. live GUI: fine-tune tilt + crop together with sliders/numedits/buttons
    print("\n--- interactive tune ---")
    seed_tilt = None
    seed_crop = None
    if prior is not None:
        # Seed tilt: prior.plane_T includes the old T_plane ∘ T_tilt, so
        # T_tilt_prior = prior.plane_T @ inv(T_plane_new). That assumes the new
        # plane pick is close to the old one — reasonable if the user accepted
        # the saved points.
        try:
            prior_T = np.asarray(prior.plane_transform, dtype=float)
            T_tilt_prior = prior_T @ np.linalg.inv(T_plane)
            # Only keep rotation part; discard the (small) residual translation
            T_tilt_only = np.eye(4)
            T_tilt_only[:3, :3] = T_tilt_prior[:3, :3]
            seed_tilt = T_tilt_only
        except Exception:
            seed_tilt = None
        seed_crop = np.array([prior.crop_min, prior.crop_max], dtype=float)

    if args.no_gui:
        T_tilt = adjust_rotation_interactive(aligned)
        aligned_final = copy.deepcopy(aligned).transform(T_tilt)
        aligned_final.normals = o3d.utility.Vector3dVector()
        print("\n--- set crop bounds ---")
        bounds = crop_interactive(aligned_final)
    else:
        print("Drag sliders / type exact values / nudge with -/+/--/++ buttons.")
        print("Green = kept, gray = removed. Click Accept when happy.")
        T_tilt, bounds = tune_tilt_and_crop(
            aligned,
            initial_tilt=seed_tilt,
            initial_crop=seed_crop,
        )
        aligned_final = copy.deepcopy(aligned).transform(T_tilt)

    T_final = T_tilt @ T_plane
    cfg.plane_transform = T_final.tolist()
    cfg.crop_min = [float(x) for x in bounds[0]]
    cfg.crop_max = [float(x) for x in bounds[1]]
    cropped = aligned_final.crop(o3d.geometry.AxisAlignedBoundingBox(bounds[0], bounds[1]))
    print(f"After crop: {len(cropped.points)} points")

    # 4. DBSCAN tune (live) — isolate the cavity cluster
    print("\n--- tune DBSCAN (cluster isolation) ---")
    seed_eps = prior.dbscan.eps if prior is not None else cfg.dbscan.eps
    seed_min = prior.dbscan.min_points if prior is not None else cfg.dbscan.min_points
    if args.no_gui:
        print(f"(no-gui) using eps={seed_eps}, min_points={seed_min}")
        cfg.dbscan.eps = seed_eps
        cfg.dbscan.min_points = seed_min
    else:
        print("Tune eps / min_points live. Green = largest cluster (→ volume).")
        eps, min_pts = tune_dbscan(cropped, initial_eps=seed_eps, initial_min_points=seed_min)
        cfg.dbscan.eps = eps
        cfg.dbscan.min_points = min_pts

    # 5. DBSCAN largest cluster (consistent with what tune_dbscan showed)
    print("\n--- DBSCAN largest cluster ---")
    largest = cluster_largest(cropped, eps=cfg.dbscan.eps, min_points=cfg.dbscan.min_points)
    print(f"Largest cluster: {len(largest.points)} points")
    largest_disp = copy.deepcopy(largest)
    largest_disp.normals = o3d.utility.Vector3dVector()
    largest_disp.paint_uniform_color([0.20, 0.85, 0.30])
    show(largest_disp, window_name="Largest cluster (fed to volume calc) — close to continue")

    # 6. volume
    print("\n--- volume ---")
    v = volume_delaunay(largest)
    print_volume(v)

    # 7. closed-volume visualization + sanity check
    # Downsample for the mesh itself — 100k-vertex meshes stall Open3D's viewer
    # and aren't needed visually. Volume calc above already used full res.
    import time
    t0 = time.time()
    mesh_cloud = largest.voxel_down_sample(0.0015)  # 1.5 mm for viz mesh
    print(
        f"\nBuilding closed volume mesh on {len(mesh_cloud.points)} pts "
        f"(from full-res {len(largest.points)})...",
        flush=True,
    )
    closed_mesh = build_closed_volume_mesh(mesh_cloud, plane_z=0.0)
    t_build = time.time() - t0
    print(f"  built in {t_build:.2f}s — verifying...", flush=True)
    t0 = time.time()
    check = verify_closed_mesh(closed_mesh, expected_volume_m3=v["m3"])
    print(f"  verified in {time.time()-t0:.2f}s", flush=True)
    print(
        f"\n--- closed mesh sanity check ---\n"
        f"  watertight     : {check['watertight']}\n"
        f"  verts/tris     : {check['n_verts']} / {check['n_tris']}\n"
        f"  delaunay volume: {check['delaunay_volume_m3']*1e6:.4f} cm³\n"
        f"  mesh volume    : {check['mesh_volume_m3']*1e6:.4f} cm³  (should match)\n"
        f"  relative diff  : {check['rel_diff']*100:.3f} %"
    )
    closed_mesh.paint_uniform_color([0.25, 0.55, 0.95])
    show(
        closed_mesh,
        window_name=f"Closed volume: {v['mL']:.2f} mL  ({v['m3']*1e6:.2f} cm³) — close to continue",
    )

    # 7. save config
    save_config(args.out, cfg)
    print(f"\nSaved config to {args.out}")
    print(f"Re-measure this run (or any other run) non-interactively with:")
    print(f"  uv run python volumen.py measure --run <run_folder> --config {args.out}")


# ----------------------------------------------------------------------- measure


def cmd_measure(args: argparse.Namespace) -> None:
    """Non-interactive replay of a saved setup."""
    cfg = load_config(args.config)
    print("\n" + "=" * 72)
    print(f"  MEASURE  run={args.run}  config={args.config}")
    print(f"           strategy={cfg.strategy}  icp={cfg.icp.enabled}  skip={cfg.skip_scans or 'none'}")
    print("=" * 72)

    result = _run_merge(cfg, args.run)
    merged = result.cloud

    # Sanity: show the merged AABB so we can tell if it's in the same frame
    # the config was calibrated in.
    mab = merged.get_axis_aligned_bounding_box()
    print(
        f"Merged AABB:\n"
        f"  min = [{mab.min_bound[0]:+.4f}, {mab.min_bound[1]:+.4f}, {mab.min_bound[2]:+.4f}]\n"
        f"  max = [{mab.max_bound[0]:+.4f}, {mab.max_bound[1]:+.4f}, {mab.max_bound[2]:+.4f}]"
    )

    aligned = copy.deepcopy(merged).transform(cfg.plane_T)
    aab = aligned.get_axis_aligned_bounding_box()
    print(
        f"After plane transform:\n"
        f"  min = [{aab.min_bound[0]:+.4f}, {aab.min_bound[1]:+.4f}, {aab.min_bound[2]:+.4f}]\n"
        f"  max = [{aab.max_bound[0]:+.4f}, {aab.max_bound[1]:+.4f}, {aab.max_bound[2]:+.4f}]\n"
        f"Config crop expects:\n"
        f"  min = {cfg.crop_min}\n"
        f"  max = {cfg.crop_max}"
    )
    aligned_cropped = aligned.crop(
        o3d.geometry.AxisAlignedBoundingBox(cfg.crop_min, cfg.crop_max)
    )
    print(f"After plane+crop: {len(aligned_cropped.points)} points")

    if len(aligned_cropped.points) < 10:
        print(
            "\n[!] Cropped cloud is empty or nearly so. The merged cloud does not\n"
            "    land inside the saved crop region. Likely causes:\n"
            "      - this run's scans are not in the same frame as the setup run\n"
            "      - ICP failed inside this run (check the per-pair fitness above)\n"
            "      - the marker plate physically moved between runs\n"
            f"    Run diagnosis:  uv run python volumen.py inspect --run {args.run} --no-icp\n"
            "    If the rainbow scans look scattered, this run's marker frame is\n"
            "    different from the setup run's. You'll need to re-run `setup`\n"
            "    against this run to derive its own crop region."
        )
        return

    largest = cluster_largest(aligned_cropped, eps=cfg.dbscan.eps, min_points=cfg.dbscan.min_points)
    print(f"Largest cluster: {len(largest.points)} points")

    if len(largest.points) < 10:
        print("[!] No cluster found after DBSCAN; cannot compute volume.")
        return

    v = volume_delaunay(largest)
    print_volume(v)

    if args.show:
        closed_mesh = build_closed_volume_mesh(largest, plane_z=0.0)
        closed_mesh.paint_uniform_color([0.25, 0.55, 0.95])
        show(
            closed_mesh,
            window_name=f"{Path(args.run).name}: {v['mL']:.2f} mL — close to continue",
        )


# ----------------------------------------------------------------------- inspect


def cmd_diagnose(args: argparse.Namespace) -> None:
    """Cross-check that each mark_scN.ply in --target is in the same marker-plate
    frame as the corresponding scan in --ref. Flags scans that diverged."""
    cross_compare(
        ref_dir=args.ref,
        target_dir=args.target,
        voxel=args.voxel,
        match_tol=args.match_tol,
    )


def cmd_inspect(args: argparse.Namespace) -> None:
    """Diagnostic: rainbow-colored merge with optional step-by-step viz."""
    skip = _parse_skip(args.skip)
    print("=" * 72, flush=True)
    print("  volumen INSPECT  (build tag: inspect-v2, with color legend + skip)", flush=True)
    print("=" * 72, flush=True)
    print(f"  run            : {args.run}", flush=True)
    print(f"  strategy       : {args.strategy}", flush=True)
    print(f"  use_icp        : {not args.no_icp}", flush=True)
    print(f"  step_viz       : {args.step_viz}", flush=True)
    print(f"  skip           : {sorted(skip) or 'none'}", flush=True)
    print(f"  icp_threshold  : {args.icp_threshold}", flush=True)
    print(f"  voxel_size     : {args.voxel_size}", flush=True)
    print(flush=True)

    merger = _strategy_merger(args.strategy)
    result = merger(
        args.run,
        voxel_size=args.voxel_size,
        icp_threshold=args.icp_threshold,
        icp_max_iteration=args.icp_iter,
        verbose=True,
        use_icp=not args.no_icp,
        step_viz=args.step_viz,
        rainbow=True,
        skip_indices=skip,
    )
    print("\n--- per-pair stats ---")
    print(f"{'pair':>8}  {'fitness':>8}  {'rmse':>10}  note")
    for s in result.icp_stats:
        flag = ""
        if not np.isnan(s.fitness):
            if s.fitness < 0.5:
                flag = " <-- low fitness"
            elif s.inlier_rmse > 0.002:
                flag = " <-- high rmse"
        print(f"  {s.pair[0]:>2}→{s.pair[1]:<2}  {s.fitness:>8.4f}  {s.inlier_rmse:>10.5f} {flag}")
    print("\nFinal merged cloud — close window to exit.")
    display = copy.deepcopy(result.cloud)
    display.normals = o3d.utility.Vector3dVector()
    show(display, window_name="Final merge — rainbow by scan index")


# ----------------------------------------------------------------------- cli


def _add_icp_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--voxel-size", type=float, default=0.001, help="ICP voxel size (m); default 1 mm")
    p.add_argument("--icp-threshold", type=float, default=0.0005, help="ICP correspondence threshold (m); default 0.5 mm")
    p.add_argument("--icp-iter", type=int, default=200, help="ICP max iterations per pair")
    p.add_argument("--no-icp", action="store_true", help="Skip ICP; trust marker alignment alone")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="volumen")
    sub = p.add_subparsers(dest="cmd", required=True)

    # setup (alias: calibrate)
    s = sub.add_parser(
        "setup",
        aliases=["calibrate"],
        help="Interactive one-time configuration → saves YAML",
    )
    s.add_argument("--run", required=True, help="Run folder with mark_sc*.ply")
    s.add_argument("--strategy", choices=["marker"], default="marker")
    s.add_argument("--out", default="configs/calib.yaml", help="YAML config output path")
    s.add_argument("--skip", help="Comma/space-separated scan numbers to exclude (1-based)")
    s.add_argument("--dbscan-eps", type=float, default=0.003, help="DBSCAN eps (m)")
    s.add_argument("--dbscan-min-points", type=int, default=10, help="DBSCAN min points")
    s.add_argument("--no-gui", action="store_true", help="Use terminal prompts for tilt/crop instead of the GUI")
    _add_icp_args(s)
    s.set_defaults(func=cmd_setup)

    # measure
    m = sub.add_parser(
        "measure",
        help="Non-interactive: reads YAML, applies saved setup, prints volume",
    )
    m.add_argument("--run", required=True, help="Run folder with mark_sc*.ply")
    m.add_argument("--config", required=True, help="YAML config from `setup`")
    m.add_argument("--show", action="store_true", help="Pop a final window with the measured cavity")
    m.set_defaults(func=cmd_measure)

    # diagnose — cross-run scan-by-scan comparison
    g = sub.add_parser(
        "diagnose",
        help="Compare each scan N between a known-good reference run and a suspect run",
    )
    g.add_argument("--ref", required=True, help="Reference run folder (trusted)")
    g.add_argument("--target", required=True, help="Run folder being diagnosed")
    g.add_argument("--voxel", type=float, default=0.001, help="Voxel size for downsample (m)")
    g.add_argument("--match-tol", type=float, default=0.002, help="Overlap threshold (m); default 2 mm")
    g.set_defaults(func=cmd_diagnose)

    # inspect
    d = sub.add_parser(
        "inspect",
        help="Diagnostic merge: step-by-step viz, rainbow colors, per-pair stats",
    )
    d.add_argument("--run", required=True)
    d.add_argument("--strategy", choices=["marker"], default="marker")
    d.add_argument("--step-viz", action="store_true", help="Pop a window after each scan is added")
    d.add_argument("--skip", help="Comma/space-separated scan numbers to exclude (1-based)")
    _add_icp_args(d)
    d.set_defaults(func=cmd_inspect)

    return p


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
