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

from lib.cache import cache_path, load_cached_result, save_cached_result
from lib.config import CalibConfig, DbscanParams, IcpParams, VolumeParams, load_config, save_config
from lib.crop import crop_interactive
from lib.diag_cross import cross_compare
from lib.merge_marker import merge_marker
from lib.merge_robot import merge_robot
from lib.preproc import rebuild_at_resolution, scan1_centroid
from lib.matrix import run_matrix
from lib.report import generate_report
from lib.plane import (
    adjust_rotation_interactive,
    pick_plane_interactive,
    plane_from_points,
)
from lib.sections import section_area_key, section_areas
from lib.tune_gui import tune_dbscan, tune_tilt_and_crop
from lib.viz import coord_frame, show
from lib.volume import (
    build_closed_volume_mesh,
    cavity_qc,
    cell_median_reject,
    cluster_largest,
    keep_topmost_per_cell,
    mad_filter,
    print_cavity_qc,
    print_volume,
    print_volume_heightmap_smooth,
    reference_filter,
    verify_closed_mesh,
    volume_delaunay,
    volume_heightmap_smooth,
)


def _compute_volume(largest, cfg) -> dict:
    """Route to the volume method the config selects.

    ``volume_heightmap_smooth`` (opt-in via ``volume.smooth_sigma_mm > 0``)
    returns a superset-compatible dict. Callers that look up ``mL/m3/L/uL/
    n_points`` keep working. Fields unique to each method (``n_triangles``
    for Delaunay, ``n_filled_cells``/``max_residual_mm`` for smoothed) fall
    through as 0 / None on the other branch.
    """
    if cfg.volume.smooth_sigma_mm > 0:
        grid_res = cfg.volume.voxel_size if cfg.volume.voxel_size > 0 else 0.0005
        return volume_heightmap_smooth(
            largest,
            grid_res=grid_res,
            smooth_sigma_mm=cfg.volume.smooth_sigma_mm,
            morph_kernel=cfg.volume.smooth_morph_kernel,
            min_pts_per_cell=cfg.volume.min_pts_per_cell,
        )
    return volume_delaunay(largest)


def _print_volume_result(v: dict) -> None:
    """Dispatch to the right printer based on which method produced ``v``."""
    if "smooth_sigma_mm" in v:
        print_volume_heightmap_smooth(v)
    else:
        print_volume(v)


def _load_reference_cavity(
    path: str,
) -> o3d.geometry.PointCloud | None:
    """Load a saved reference cavity PLY. Returns None if path is empty
    or the file is missing / unreadable (downstream silently skips the
    filter in that case, the same as disabled)."""
    if not path:
        return None
    p = Path(path)
    if not p.is_file():
        print(f"[ref-filter] reference PLY not found: {p} — filter disabled", flush=True)
        return None
    try:
        pcd = o3d.io.read_point_cloud(str(p))
    except Exception as e:
        print(f"[ref-filter] failed to read {p}: {e} — filter disabled", flush=True)
        return None
    if len(pcd.points) == 0:
        print(f"[ref-filter] {p} is empty — filter disabled", flush=True)
        return None
    return pcd


# Warn when the picked plane points diverge from a true plane by more than
# this RMS (millimetres). ~0.05 mm is about 3× our laser scanner's native
# p2p spacing — anything tighter is noise-limited; looser means the user
# clicked on a curve. Thesis p 57 recommends picking at extremities.
PLANE_RESIDUAL_WARN_MM = 0.05

# Warn when crop_max[2] is within this many mm of the picked plane. The
# rim region is where noise dominates (thesis §4.2.4, our own open issue in
# docs/OPEN_ISSUES.md). crop_max[2] = -0.001 (i.e. 1 mm below plane) is our
# typical good value; anything tighter than 0.3 mm flags.
PLANE_SAFETY_OFFSET_WARN_MM = 0.3


# ----------------------------------------------------------------------- helpers


def _parse_skip(raw: str | None) -> set[int]:
    if not raw:
        return set()
    return {int(x) for x in raw.replace(",", " ").split()}


def _run_merge(cfg: CalibConfig, run_dir: str, poses_file: str | None = None):
    common = dict(
        voxel_size=cfg.icp.voxel_size,
        icp_threshold=cfg.icp.threshold,
        icp_max_iteration=cfg.icp.max_iteration,
        verbose=True,
        use_icp=cfg.icp.enabled,
        skip_indices=set(cfg.skip_scans),
    )
    if cfg.strategy == "marker":
        return merge_marker(run_dir, **common)
    if cfg.strategy == "robot":
        if not poses_file:
            raise ValueError(
                "strategy='robot' requires --poses path/to/pozicije.txt"
            )
        return merge_robot(run_dir, poses_file=poses_file, **common)
    raise NotImplementedError(f"strategy={cfg.strategy!r}")


def _correct_scan1_drift(
    merged: o3d.geometry.PointCloud,
    run_dir: str,
    cfg: CalibConfig,
) -> o3d.geometry.PointCloud:
    """Shift merged cloud so scan 1's centroid matches the setup run's."""
    if cfg.scan1_ref_centroid is None:
        return merged
    ref = np.asarray(cfg.scan1_ref_centroid)
    current = scan1_centroid(run_dir)
    delta = ref - current
    mag_mm = float(np.linalg.norm(delta)) * 1000
    if mag_mm > 0.01:
        print(
            f"  [drift correction] scan1 Δ = [{delta[0]*1000:+.3f}, {delta[1]*1000:+.3f}, {delta[2]*1000:+.3f}] mm  "
            f"(|Δ| = {mag_mm:.3f} mm)",
            flush=True,
        )
    merged.translate(delta)
    return merged


def _maybe_rebuild_finer(
    result,
    run_dir: str,
    cfg: CalibConfig,
) -> o3d.geometry.PointCloud:
    """If volume.voxel_size is finer than icp.voxel_size, re-load scans at
    the finer resolution and apply the ICP transforms. Otherwise return the
    merge output directly."""
    vol_voxel = cfg.volume.voxel_size
    icp_voxel = cfg.icp.voxel_size
    if vol_voxel > 0 and vol_voxel >= icp_voxel:
        return result.cloud  # same or coarser — no rebuild
    print(
        f"  [rebuild] re-loading scans at {'full-res' if vol_voxel == 0 else f'{vol_voxel*1000:.1f}mm'} "
        f"for volume (ICP was at {icp_voxel*1000:.1f}mm)...",
        flush=True,
    )
    rebuilt = rebuild_at_resolution(
        run_dir,
        result.transforms,
        voxel_size=vol_voxel,
        skip_indices=set(cfg.skip_scans),
    )
    print(f"  [rebuild] {len(rebuilt.points):,} pts", flush=True)
    return rebuilt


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


def _resolve_seed_config(args: argparse.Namespace) -> tuple[CalibConfig | None, str | None]:
    """Pick the config to pre-load into setup.

    Precedence: --from > existing --out > none. Returns (cfg_or_None, path_used).
    """
    seed_from = getattr(args, "from_", None)
    if seed_from:
        cfg = _load_prior_config(seed_from)
        if cfg is None:
            raise SystemExit(f"--from {seed_from!r} not found or unreadable")
        print(f"[setup] seeding from {seed_from} (will save to {args.out})")
        return cfg, seed_from
    return _load_prior_config(args.out), args.out


def cmd_setup(args: argparse.Namespace) -> None:
    """Interactive one-time configuration. Produces a YAML usable by `measure`.

    If --from is given (or the --out YAML already exists), the tilt/crop GUI,
    DBSCAN params, and plane points are pre-loaded so you only confirm or
    adjust.
    """
    skip = _parse_skip(args.skip)
    prior, prior_path = _resolve_seed_config(args)

    # Volume params: inherit from prior config if available (so --from seeds
    # mad_k + volume_voxel + topmost_filter), but CLI args override if the
    # user explicitly passed non-default values. dataclasses.replace keeps
    # the inherited fields intact when overriding just one at a time.
    import dataclasses as _dc
    if prior is not None:
        vol = prior.volume
        if args.volume_voxel != 0.001:
            vol = _dc.replace(vol, voxel_size=args.volume_voxel)
        if args.mad_k != 0.0:
            vol = _dc.replace(vol, mad_k=args.mad_k)
        if args.no_mad:
            vol = _dc.replace(vol, mad_k=0.0)
        if args.topmost_filter:
            vol = _dc.replace(vol, topmost_filter=True, topmost_grid_res=args.topmost_grid_res)
        if args.cell_median_reject_tol > 0:
            vol = _dc.replace(
                vol,
                cell_median_reject_tol=args.cell_median_reject_tol,
                cell_median_reject_grid_res=args.cell_median_reject_grid_res,
            )
        if args.reference_filter_ply:
            vol = _dc.replace(
                vol,
                reference_filter_ply=args.reference_filter_ply,
                reference_filter_tol=args.reference_filter_tol,
                reference_filter_icp=not args.reference_filter_no_icp,
                reference_filter_icp_threshold=args.reference_filter_icp_threshold,
                reference_filter_enabled=not args.no_reference_filter,
            )
        elif args.reference_filter_no_icp:
            # Override just the icp flag without touching the inherited ply/tol.
            vol = _dc.replace(vol, reference_filter_icp=False)
        if args.no_reference_filter:
            # Master-switch override — skip the whole ref-filter step
            # regardless of inherited ply/icp/tol settings.
            vol = _dc.replace(vol, reference_filter_enabled=False)
        if args.smooth_sigma_mm != 0.0:
            vol = _dc.replace(vol, smooth_sigma_mm=args.smooth_sigma_mm)
        if args.no_smooth:
            vol = _dc.replace(vol, smooth_sigma_mm=0.0)
    else:
        vol = VolumeParams(
            voxel_size=args.volume_voxel,
            mad_k=args.mad_k,
            topmost_filter=args.topmost_filter,
            topmost_grid_res=args.topmost_grid_res,
            cell_median_reject_tol=args.cell_median_reject_tol,
            cell_median_reject_grid_res=args.cell_median_reject_grid_res,
            reference_filter_ply=args.reference_filter_ply,
            reference_filter_tol=args.reference_filter_tol,
            reference_filter_icp=not args.reference_filter_no_icp,
            reference_filter_icp_threshold=args.reference_filter_icp_threshold,
            reference_filter_enabled=not args.no_reference_filter,
            smooth_sigma_mm=0.0 if args.no_smooth else args.smooth_sigma_mm,
        )

    cfg = CalibConfig(
        strategy=args.strategy,
        skip_scans=sorted(skip),
        icp=IcpParams(
            voxel_size=args.voxel_size,
            threshold=args.icp_threshold,
            max_iteration=args.icp_iter,
            enabled=getattr(args, 'use_icp', False),
        ),
        dbscan=DbscanParams(eps=args.dbscan_eps, min_points=args.dbscan_min_points),
        volume=vol,
    )

    print("\n" + "=" * 72)
    print(f"  SETUP  strategy={cfg.strategy}  icp={cfg.icp.enabled}  skip={cfg.skip_scans or 'none'}")
    if prior is not None:
        print(f"  seed config loaded from {prior_path}")
        print(f"    plane_points : {len(prior.plane_points)}")
        print(f"    crop_min/max : {prior.crop_min} .. {prior.crop_max}")
        if prior_path != args.out:
            print(f"  (will save to {args.out})")
    print("=" * 72)

    # 1. merge + drift correction
    result = _run_merge(cfg, args.run, poses_file=args.poses)
    merged = result.cloud

    if prior is not None and prior.scan1_ref_centroid is not None:
        # Prior config has a saved reference — apply drift correction so this
        # run's cloud aligns with the setup run's position. Keep the prior's
        # reference centroid in the new config.
        merged = _correct_scan1_drift(merged, args.run, prior)
        cfg.scan1_ref_centroid = list(prior.scan1_ref_centroid)
    else:
        # First-time setup: save this run's scan1 centroid as the reference.
        ref_c = scan1_centroid(args.run)
        cfg.scan1_ref_centroid = [float(x) for x in ref_c]
        print(f"  scan1 reference centroid (m): [{ref_c[0]:.6f}, {ref_c[1]:.6f}, {ref_c[2]:.6f}]")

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
        T_plane, plane_residual = plane_from_points(saved_plane_points, np.asarray(merged.points))
        picked_pts = saved_plane_points
    else:
        print("\n--- pick top plane ---")
        print(
            "Shift+click 4–6 points at the CORNERS/EXTREMITIES of the top flat face."
        )
        print(
            "AVOID grooves, cooling marks, chamfers, and the cavity rim — they bias"
        )
        print("the plane height and therefore the reported volume (thesis p 57).")
        print("Press Q when done.")
        T_plane, picked_pts, plane_residual = pick_plane_interactive(merged)
    cfg.plane_points = [list(map(float, p)) for p in picked_pts]
    cfg.plane_fit_residual_mm = plane_residual * 1000.0
    print(
        f"[setup] plane-fit residual (RMS): {cfg.plane_fit_residual_mm:.3f} mm "
        f"over {len(cfg.plane_points)} points",
        flush=True,
    )
    if cfg.plane_fit_residual_mm > PLANE_RESIDUAL_WARN_MM:
        print(
            f"[setup] WARNING: residual {cfg.plane_fit_residual_mm:.3f} mm > "
            f"{PLANE_RESIDUAL_WARN_MM:.3f} mm threshold. Your plane points are "
            f"not coplanar enough — you likely clicked across a curved/grooved\n"
            f"          region. Re-running setup and picking only the FLATTEST "
            f"corners of the top face should shrink this.",
            flush=True,
        )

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
        print("Only points inside the crop are shown (green). Click Accept when happy.")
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

    # Topmost-per-cell filter: drops through-wall / multipath ghosts that
    # sit under the real cavity surface. Runs here (after crop, before
    # DBSCAN tune) so the operator sees the cleaned cloud in the DBSCAN
    # tuner and the same cleaned cloud feeds cluster_largest + volume.
    if cfg.volume.topmost_filter:
        cropped = keep_topmost_per_cell(
            cropped, grid_res=cfg.volume.topmost_grid_res
        )
    # Cell-median reject: kills anything > tol from the local median Z
    # per cell. Preserves small legitimate features (papers, dents) up
    # to ±tol, strips multipath ghosts and spikes beyond it.
    if cfg.volume.cell_median_reject_tol > 0:
        cropped = cell_median_reject(
            cropped,
            grid_res=cfg.volume.cell_median_reject_grid_res,
            tol=cfg.volume.cell_median_reject_tol,
        )
    # Reference-based filter: match the cropped cloud against a saved
    # reference cavity PLY, optionally ICP-align first, drop points too
    # far from any reference point. Preserves features ≤ tol, kills
    # multipath / bridged-artifact noise beyond it. Skipped when either
    # reference_filter_enabled is False or the PLY path is empty/missing.
    if cfg.volume.reference_filter_enabled:
        ref_pcd = _load_reference_cavity(cfg.volume.reference_filter_ply)
        if ref_pcd is not None:
            cropped = reference_filter(
                cropped, ref_pcd,
                tol=cfg.volume.reference_filter_tol,
                icp_align=cfg.volume.reference_filter_icp,
                icp_threshold=cfg.volume.reference_filter_icp_threshold,
            )

    # Safety offset: how far below the plane does the crop actually start?
    # crop_max[2] is in metres and should be negative (cavity is at z<0).
    plane_margin_mm = -1000.0 * float(cfg.crop_max[2])
    if plane_margin_mm < PLANE_SAFETY_OFFSET_WARN_MM:
        print(
            f"[setup] WARNING: crop_max[2] = {cfg.crop_max[2]:+.4f} m leaves only "
            f"{plane_margin_mm:.2f} mm of safety offset below the picked plane.\n"
            f"          Rim/chamfer noise will dominate Z variance. Consider "
            f"tightening crop_max[2] to at most -0.0005 (0.5 mm below plane).",
            flush=True,
        )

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
    largest = cluster_largest(cropped, eps=cfg.dbscan.eps, min_points=cfg.dbscan.min_points, eps_auto=cfg.dbscan.eps_auto, eps_auto_mult=cfg.dbscan.eps_auto_mult)
    print(f"Largest cluster: {len(largest.points)} points")
    largest_disp = copy.deepcopy(largest)
    largest_disp.normals = o3d.utility.Vector3dVector()
    largest_disp.paint_uniform_color([0.20, 0.85, 0.30])
    show(largest_disp, window_name="Largest cluster — close to continue")

    # 5.5. MAD smoothing (if enabled) + show the smoothened result
    if cfg.volume.mad_k > 0:
        largest = mad_filter(largest, k=cfg.volume.mad_k, n_neighbors=cfg.volume.mad_neighbors)
        smooth_disp = copy.deepcopy(largest)
        smooth_disp.normals = o3d.utility.Vector3dVector()
        smooth_disp.paint_uniform_color([0.15, 0.70, 0.90])
        show(smooth_disp, window_name=f"Smoothened (MAD k={cfg.volume.mad_k}, {len(largest.points):,} pts) — close to continue")

    # 6. volume
    print("\n--- volume ---")
    v = _compute_volume(largest, cfg)
    _print_volume_result(v)

    # 6.5. QC diagnostics + section profile (non-reporting; just show them)
    qc = cavity_qc(largest, plane_z=0.0)
    print_cavity_qc(qc)
    sections = section_areas(largest, cfg.section_z_levels_mm)
    if sections:
        print("  Section areas (cavity XY footprint at fixed Z):")
        for z_mm, area_m2 in sections.items():
            area_cm2 = area_m2 * 1e4
            tag = "" if area_m2 > 0 else "  <-- empty (adjust section_z_levels_mm)"
            print(f"    z={z_mm:+6.1f} mm  area={area_cm2:>7.3f} cm²{tag}")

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

    # Cache check. Same run folder + same effective config → previously
    # computed result is reused instead of re-running merge + ICP + volume.
    if not args.recompute:
        cached = load_cached_result(args.run, cfg)
        if cached:
            print(f"\n[cache hit] {cache_path(args.run, cfg)}")
            print(f"  (measured {cached.get('timestamp', '?')})")
            print_volume({
                "m3": cached.get("volume_m3", float("nan")),
                "L": cached.get("volume_m3", float("nan")) * 1_000.0,
                "mL": cached.get("volume_mL", float("nan")),
                "uL": cached.get("volume_mL", float("nan")) * 1_000.0,
                "n_points": cached.get("cluster_pts", 0),
                "n_triangles": cached.get("n_triangles", 0),
            })
            cached_qc = cached.get("cavity_qc")
            if cached_qc:
                print_cavity_qc(cached_qc)
            cached_sections = cached.get("section_areas_m2") or {}
            if cached_sections:
                print("  Cached section areas (cm²):")
                for z_str, area_m2 in sorted(
                    cached_sections.items(), key=lambda kv: -float(kv[0])
                ):
                    print(f"    z={float(z_str):+6.1f} mm  area={float(area_m2) * 1e4:>7.3f} cm²")
            print("\n(use --recompute to force a fresh measurement)")
            return

    result = _run_merge(cfg, args.run, poses_file=args.poses)
    merged = _maybe_rebuild_finer(result, args.run, cfg)
    merged = _correct_scan1_drift(merged, args.run, cfg)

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

    if cfg.volume.topmost_filter:
        aligned_cropped = keep_topmost_per_cell(
            aligned_cropped, grid_res=cfg.volume.topmost_grid_res
        )
    if cfg.volume.cell_median_reject_tol > 0:
        aligned_cropped = cell_median_reject(
            aligned_cropped,
            grid_res=cfg.volume.cell_median_reject_grid_res,
            tol=cfg.volume.cell_median_reject_tol,
        )
    if cfg.volume.reference_filter_enabled:
        _ref = _load_reference_cavity(cfg.volume.reference_filter_ply)
        if _ref is not None:
            aligned_cropped = reference_filter(
                aligned_cropped, _ref,
                tol=cfg.volume.reference_filter_tol,
                icp_align=cfg.volume.reference_filter_icp,
                icp_threshold=cfg.volume.reference_filter_icp_threshold,
            )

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

    largest = cluster_largest(aligned_cropped, eps=cfg.dbscan.eps, min_points=cfg.dbscan.min_points, eps_auto=cfg.dbscan.eps_auto, eps_auto_mult=cfg.dbscan.eps_auto_mult)
    print(f"Largest cluster: {len(largest.points)} points")

    if len(largest.points) < 10:
        print("[!] No cluster found after DBSCAN; cannot compute volume.")
        return

    if cfg.volume.mad_k > 0:
        largest = mad_filter(largest, k=cfg.volume.mad_k, n_neighbors=cfg.volume.mad_neighbors)

    if args.save_reference:
        ref_path = Path(args.save_reference)
        ref_path.parent.mkdir(parents=True, exist_ok=True)
        o3d.io.write_point_cloud(str(ref_path), largest)
        print(f"[ref-save] wrote cleaned cavity ({len(largest.points):,} pts) → {ref_path}", flush=True)

    v = _compute_volume(largest, cfg)
    _print_volume_result(v)

    qc = cavity_qc(largest, plane_z=0.0)
    print_cavity_qc(qc)
    sections = section_areas(largest, cfg.section_z_levels_mm)

    # Save to cache for future runs.
    saved_to = save_cached_result(
        args.run, cfg,
        {
            "volume_mL": v["mL"],
            "volume_m3": v["m3"],
            "merged_pts": len(merged.points),
            "cluster_pts": len(largest.points),
            "n_triangles": v.get("n_triangles", 0),
            "icp_mean_fitness": result.mean_fitness,
            "icp_mean_rmse": result.mean_rmse,
            "status": "ok",
            "plane_residual_mm": cfg.plane_fit_residual_mm,
            "cavity_qc": qc,
            "section_areas_m2": {str(k): v for k, v in sections.items()},
        },
        config_path=args.config,
    )
    print(f"\n[cache] saved result → {saved_to}")

    if args.show:
        # Window 1: the point cloud that feeds the Delaunay integral.
        # Painted green so it's visually distinct from the blue closed mesh.
        cloud_disp = copy.deepcopy(largest)
        cloud_disp.normals = o3d.utility.Vector3dVector()
        cloud_disp.paint_uniform_color([0.20, 0.85, 0.30])
        show(
            cloud_disp,
            window_name=(
                f"{Path(args.run).name}: cavity point cloud ({len(largest.points):,} pts) "
                f"— close to see closed mesh"
            ),
        )
        # Window 2: the watertight closed-volume mesh (blue).
        closed_mesh = build_closed_volume_mesh(largest, plane_z=0.0)
        closed_mesh.paint_uniform_color([0.25, 0.55, 0.95])
        show(
            closed_mesh,
            window_name=f"{Path(args.run).name}: {v['mL']:.2f} mL — close to continue",
        )


# ----------------------------------------------------------------------- compare


def _measure_one(
    cfg: CalibConfig,
    run_dir: str,
    poses_file: str | None,
    config_path: str | None = None,
    recompute: bool = False,
) -> dict:
    """Run the full pipeline on one run and return a row of results.

    Uses per-run cache (``{run_dir}/.volumen_cache/``) when available unless
    ``recompute`` is True. On miss, computes and saves. The returned dict
    includes ``"_cache"`` set to ``"hit"`` or ``"miss"``.
    """
    if not recompute:
        cached = load_cached_result(run_dir, cfg)
        if cached is not None:
            cached_qc = cached.get("cavity_qc", {}) or {}
            cached_sections = cached.get("section_areas_m2", {}) or {}
            return {
                "volume_mL": cached.get("volume_mL", float("nan")),
                "volume_m3": cached.get("volume_m3", float("nan")),
                "merged_pts": int(cached.get("merged_pts", 0) or 0),
                "cluster_pts": int(cached.get("cluster_pts", 0) or 0),
                "icp_mean_fitness": cached.get("icp_mean_fitness", float("nan")),
                "icp_mean_rmse": cached.get("icp_mean_rmse", float("nan")),
                "status": cached.get("status", "ok"),
                "plane_residual_mm": cached.get("plane_residual_mm", float("nan")),
                "cavity_qc": cached_qc,
                "section_areas_m2": cached_sections,
                "_cache": "hit",
            }

    try:
        result = _run_merge(cfg, run_dir, poses_file=poses_file)
    except Exception as e:
        return {
            "volume_mL": float("nan"),
            "volume_m3": float("nan"),
            "merged_pts": 0,
            "cluster_pts": 0,
            "icp_mean_fitness": float("nan"),
            "icp_mean_rmse": float("nan"),
            "status": f"merge failed: {e}",
            "_cache": "miss",
        }

    merged = _maybe_rebuild_finer(result, run_dir, cfg)
    merged = _correct_scan1_drift(merged, run_dir, cfg)
    aligned = copy.deepcopy(merged).transform(cfg.plane_T)
    aabb = o3d.geometry.AxisAlignedBoundingBox(cfg.crop_min, cfg.crop_max)
    cropped = aligned.crop(aabb)
    if cfg.volume.topmost_filter and len(cropped.points) > 0:
        cropped = keep_topmost_per_cell(
            cropped, grid_res=cfg.volume.topmost_grid_res, verbose=False
        )
    if cfg.volume.cell_median_reject_tol > 0 and len(cropped.points) > 0:
        cropped = cell_median_reject(
            cropped,
            grid_res=cfg.volume.cell_median_reject_grid_res,
            tol=cfg.volume.cell_median_reject_tol,
            verbose=False,
        )
    if (
        cfg.volume.reference_filter_enabled
        and cfg.volume.reference_filter_ply
        and len(cropped.points) > 0
    ):
        _ref = _load_reference_cavity(cfg.volume.reference_filter_ply)
        if _ref is not None:
            cropped = reference_filter(
                cropped, _ref,
                tol=cfg.volume.reference_filter_tol,
                icp_align=cfg.volume.reference_filter_icp,
                icp_threshold=cfg.volume.reference_filter_icp_threshold,
                verbose=False,
            )
    if len(cropped.points) < 10:
        row = {
            "volume_mL": float("nan"),
            "volume_m3": float("nan"),
            "merged_pts": len(merged.points),
            "cluster_pts": 0,
            "icp_mean_fitness": result.mean_fitness,
            "icp_mean_rmse": result.mean_rmse,
            "status": "empty after crop",
        }
        save_cached_result(run_dir, cfg, row, config_path=config_path)
        return {**row, "_cache": "miss"}

    largest = cluster_largest(
        cropped, eps=cfg.dbscan.eps, min_points=cfg.dbscan.min_points,
        eps_auto=cfg.dbscan.eps_auto, eps_auto_mult=cfg.dbscan.eps_auto_mult,
    )
    if len(largest.points) < 10:
        row = {
            "volume_mL": float("nan"),
            "volume_m3": float("nan"),
            "merged_pts": len(merged.points),
            "cluster_pts": len(largest.points),
            "icp_mean_fitness": result.mean_fitness,
            "icp_mean_rmse": result.mean_rmse,
            "status": "no cluster",
        }
        save_cached_result(run_dir, cfg, row, config_path=config_path)
        return {**row, "_cache": "miss"}

    if cfg.volume.mad_k > 0:
        largest = mad_filter(largest, k=cfg.volume.mad_k, n_neighbors=cfg.volume.mad_neighbors)

    v = _compute_volume(largest, cfg)
    qc = cavity_qc(largest, plane_z=0.0)
    sections = section_areas(largest, cfg.section_z_levels_mm)
    row = {
        "volume_mL": v["mL"],
        "volume_m3": v["m3"],
        "merged_pts": len(merged.points),
        "cluster_pts": len(largest.points),
        "icp_mean_fitness": result.mean_fitness,
        "icp_mean_rmse": result.mean_rmse,
        "status": "ok",
        "plane_residual_mm": cfg.plane_fit_residual_mm,
        "cavity_qc": qc,
        "section_areas_m2": {str(k): v2 for k, v2 in sections.items()},
        "volume_method": "smoothed" if "smooth_sigma_mm" in v else "delaunay",
        "smooth_sigma_mm": v.get("smooth_sigma_mm"),
        "n_filled_cells": v.get("n_filled_cells"),
        "max_residual_mm": v.get("max_residual_mm"),
    }
    save_cached_result(run_dir, cfg, row, config_path=config_path)
    return {**row, "_cache": "miss"}


def _with_icp(cfg: CalibConfig, enabled: bool) -> CalibConfig:
    """Return a copy of cfg with icp.enabled overridden."""
    import dataclasses
    return dataclasses.replace(cfg, icp=dataclasses.replace(cfg.icp, enabled=enabled))


def cmd_compare(args: argparse.Namespace) -> None:
    """Loop over runs × (marker/robot configs) × (icp on/off); write CSV + summary."""
    import csv
    from collections import defaultdict

    variants: list[tuple[CalibConfig, str, str]] = []  # (cfg, label, cfg_path)
    if args.config_marker and Path(args.config_marker).is_file():
        variants.append((load_config(args.config_marker), "marker", args.config_marker))
    elif args.config_marker:
        print(f"[compare] skipping marker: {args.config_marker} not found")
    if args.config_robot and Path(args.config_robot).is_file():
        variants.append((load_config(args.config_robot), "robot", args.config_robot))
    elif args.config_robot:
        print(f"[compare] skipping robot: {args.config_robot} not found")
    if not variants:
        raise SystemExit("must provide at least one valid --config-marker or --config-robot")
    if any(label == "robot" for _, label, _p in variants) and not args.poses:
        raise SystemExit("--poses path/to/pozicije.txt is required when --config-robot is used")

    icp_modes = ["on", "off"] if args.icp == "both" else [args.icp]

    rows: list[dict] = []
    total = len(variants) * len(icp_modes) * len(args.runs)
    n = 0
    print("\n" + "=" * 72)
    print(f"  COMPARE — {len(args.runs)} runs × {len(variants)} strateg{'y' if len(variants)==1 else 'ies'} × {len(icp_modes)} icp setting(s) = {total} measurements")
    print("=" * 72)

    n_hits = 0
    n_misses = 0
    for cfg_base, label, cfg_path in variants:
        for icp_mode in icp_modes:
            cfg = _with_icp(cfg_base, icp_mode == "on")
            if cfg.strategy != label:
                print(
                    f"[warn] {label} config has strategy={cfg.strategy!r}; "
                    f"using it as {label!r}"
                )
            for run in args.runs:
                n += 1
                run_name = Path(run).name
                print(f"\n[{n}/{total}]  {run_name}  strategy={label}  icp={icp_mode}")
                r = _measure_one(
                    cfg, run, args.poses,
                    config_path=cfg_path,
                    recompute=args.recompute,
                )
                cache_tag = r.pop("_cache", "miss")
                if cache_tag == "hit":
                    n_hits += 1
                else:
                    n_misses += 1
                r.update(run=run_name, strategy=label, icp=icp_mode)
                rows.append(r)
                vol = r["volume_mL"]
                vol_str = f"{vol:.4f} mL" if np.isfinite(vol) else "  —     "
                fit = r["icp_mean_fitness"]
                rmse = r["icp_mean_rmse"]
                fit_s = f"{fit:.3f}" if np.isfinite(fit) else " —  "
                rmse_s = f"{rmse:.5f}" if np.isfinite(rmse) else "   —   "
                cache_s = "(cache hit)" if cache_tag == "hit" else ""
                print(
                    f"  → {vol_str}   "
                    f"fitness={fit_s}  rmse={rmse_s}  "
                    f"status={r['status']}  {cache_s}"
                )
    print(f"\n[cache] {n_hits} hit / {n_misses} miss")

    # CSV
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    base_columns = [
        "run", "strategy", "icp",
        "volume_mL", "volume_m3",
        "merged_pts", "cluster_pts",
        "icp_mean_fitness", "icp_mean_rmse",
        "status",
        "plane_residual_mm",
        "volume_method", "smooth_sigma_mm", "n_filled_cells", "max_residual_mm",
    ]
    qc_columns = [
        "coverage_pct", "max_hole_mm2", "rim_density_per_mm2",
        "z_p05_mm", "z_p50_mm", "z_p95_mm",
    ]
    # Union of z-levels (mm) seen across all rows, sorted descending
    # (nearest-to-plane first) for consistent column order.
    seen_z: set[float] = set()
    for r in rows:
        for k in (r.get("section_areas_m2") or {}):
            try:
                seen_z.add(float(k))
            except (TypeError, ValueError):
                pass
    section_z_sorted = sorted(seen_z, reverse=True)
    section_cols = [
        f"section_area_{section_area_key(z)}_mm2" for z in section_z_sorted
    ]
    columns = base_columns + qc_columns + section_cols

    def flat_row(r: dict) -> dict:
        qc = r.get("cavity_qc") or {}
        sections = r.get("section_areas_m2") or {}
        out = {c: r.get(c, "") for c in base_columns}
        for c in qc_columns:
            out[c] = qc.get(c, "")
        for z in section_z_sorted:
            area_m2 = sections.get(str(float(z))) or sections.get(str(int(z)) if float(z).is_integer() else str(z))
            if area_m2 is None:
                # Sections dict may have been saved with float keys (old rows
                # saved in this process) or string keys (cache round-trip).
                for k, v in sections.items():
                    try:
                        if float(k) == float(z):
                            area_m2 = v
                            break
                    except (TypeError, ValueError):
                        continue
            out[f"section_area_{section_area_key(z)}_mm2"] = (
                float(area_m2) * 1e6 if area_m2 is not None else ""
            )
        return out

    with open(out_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=columns)
        w.writeheader()
        for row in rows:
            w.writerow(flat_row(row))
    print(f"\nWrote {len(rows)} rows → {out_path}")

    # Grouped summary
    print("\n" + "=" * 88)
    print("  SUMMARY (volumes in mL)")
    print("=" * 88)
    hdr = (
        f"{'strategy':>9} {'icp':>4} {'N_ok':>5} | "
        f"{'mean':>10} {'std':>8} {'min':>10} {'max':>10} "
        f"{'spread':>8} {'rel_%':>7} | "
        f"{'fit':>6} {'rmse_mm':>8}"
    )
    print(hdr)
    print("-" * len(hdr))

    groups: dict[tuple[str, str], list[dict]] = defaultdict(list)
    for r in rows:
        groups[(r["strategy"], r["icp"])].append(r)

    for (strategy, icp), grp in sorted(groups.items()):
        ok = [r for r in grp if r["status"] == "ok" and np.isfinite(r["volume_mL"])]
        if not ok:
            print(f"{strategy:>9} {icp:>4} {0:>5} | no valid measurements")
            continue
        vols = np.array([r["volume_mL"] for r in ok])
        mean = float(vols.mean())
        std = float(vols.std(ddof=1)) if len(vols) > 1 else 0.0
        mn, mx = float(vols.min()), float(vols.max())
        spread = mx - mn
        rel = 100.0 * spread / mean if mean else 0.0
        fit = float(np.mean([r["icp_mean_fitness"] for r in ok if np.isfinite(r["icp_mean_fitness"])])) if icp == "on" else float("nan")
        rmse = float(np.mean([r["icp_mean_rmse"] for r in ok if np.isfinite(r["icp_mean_rmse"])])) * 1000 if icp == "on" else float("nan")
        fit_s = f"{fit:6.3f}" if np.isfinite(fit) else "  —  "
        rmse_s = f"{rmse:7.3f}" if np.isfinite(rmse) else "   —   "
        print(
            f"{strategy:>9} {icp:>4} {len(ok):>5} | "
            f"{mean:>10.4f} {std:>8.4f} {mn:>10.4f} {mx:>10.4f} "
            f"{spread:>8.4f} {rel:>6.3f}% | "
            f"{fit_s} {rmse_s}"
        )


# ----------------------------------------------------------------------- report


def cmd_report(args: argparse.Namespace) -> None:
    """Generate a PDF report from a compare CSV."""
    generate_report(
        csv_path=args.csv,
        out_pdf=args.out,
        title=args.title,
    )


def cmd_matrix(args: argparse.Namespace) -> None:
    """Print and optionally save the pairwise run-vs-run difference matrix."""
    run_matrix(
        csv_path=args.csv,
        out_csv=args.out,
        strategy=args.strategy,
        icp=args.icp,
        metric=args.metric,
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
    print("  volumen INSPECT  (build tag: inspect-v3, marker+robot strategies)", flush=True)
    print("=" * 72, flush=True)
    print(f"  run            : {args.run}", flush=True)
    print(f"  strategy       : {args.strategy}", flush=True)
    print(f"  poses          : {args.poses or 'n/a'}", flush=True)
    print(f"  use_icp        : {not args.no_icp}", flush=True)
    print(f"  step_viz       : {args.step_viz}", flush=True)
    print(f"  skip           : {sorted(skip) or 'none'}", flush=True)
    print(f"  icp_threshold  : {args.icp_threshold}", flush=True)
    print(f"  voxel_size     : {args.voxel_size}", flush=True)
    print(flush=True)

    common_kwargs = dict(
        voxel_size=args.voxel_size,
        icp_threshold=args.icp_threshold,
        icp_max_iteration=args.icp_iter,
        verbose=True,
        use_icp=not args.no_icp,
        step_viz=args.step_viz,
        rainbow=True,
        skip_indices=skip,
    )
    if args.strategy == "marker":
        result = merge_marker(args.run, **common_kwargs)
    elif args.strategy == "robot":
        if not args.poses:
            raise SystemExit("--poses path/to/pozicije.txt is required for --strategy robot")
        result = merge_robot(args.run, poses_file=args.poses, **common_kwargs)
    else:
        raise SystemExit(f"Unknown strategy: {args.strategy}")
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
    p.add_argument("--no-icp", action="store_true", default=True,
                   help="Skip ICP; trust marker alignment alone (default: ICP off)")
    p.add_argument("--use-icp", action="store_true",
                   help="Enable ICP refinement (overrides the default no-ICP)")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="volumen")
    sub = p.add_subparsers(dest="cmd", required=True)

    # setup (alias: calibrate)
    s = sub.add_parser(
        "setup",
        aliases=["calibrate"],
        help="Interactive one-time configuration → saves YAML",
    )
    s.add_argument("--run", required=True, help="Run folder with mark_sc*.ply / cam_sc*.ply")
    s.add_argument("--strategy", choices=["marker", "robot"], default="marker")
    s.add_argument("--poses", help="RAPID poses file (pozicije.txt) — required for --strategy robot")
    s.add_argument("--out", default="configs/calib.yaml", help="YAML config output path")
    s.add_argument("--from", dest="from_", metavar="CONFIG",
                   help="Seed plane_points + tilt + crop + DBSCAN params from this existing config, "
                        "independent of --out. Lets you reuse one mould's calibration as a starting "
                        "point for a new run/skip variant.")
    s.add_argument("--skip", help="Comma/space-separated scan numbers to exclude (1-based)")
    s.add_argument("--dbscan-eps", type=float, default=0.003, help="DBSCAN eps (m)")
    s.add_argument("--dbscan-min-points", type=int, default=10, help="DBSCAN min points")
    s.add_argument("--no-gui", action="store_true", help="Use terminal prompts for tilt/crop instead of the GUI")
    s.add_argument("--volume-voxel", type=float, default=0.001,
                   help="Voxel size for volume computation (m); 0 = full-res. Default 1 mm (same as ICP).")
    s.add_argument("--mad-k", type=float, default=0.0,
                   help="MAD spike filter threshold. 0=disabled, 3.0=mild, 2.5=moderate. Default 0.")
    s.add_argument("--no-mad", action="store_true", default=False,
                   help="Master switch: force MAD off (mad_k=0.0) regardless of the "
                        "inherited prior's mad_k value. Saved to YAML.")
    s.add_argument("--topmost-filter", action="store_true", default=False,
                   help="After crop and before DBSCAN, keep only the topmost (max-Z) "
                        "point per XY grid cell. Drops through-wall/multipath ghosts "
                        "under the real cavity surface. Saved into the YAML so measure "
                        "and compare replay the same filter.")
    s.add_argument("--topmost-grid-res", type=float, default=0.0005,
                   help="XY cell size (m) for the topmost-per-cell filter. Default 0.5 mm.")
    s.add_argument("--cell-median-reject-tol", type=float, default=0.0,
                   help="Per-cell Z-outlier tolerance (m). 0 = disabled. 0.002 (2 mm) "
                        "kills multipath ghosts + spikes while preserving sub-mm papers / "
                        "dents. Applied right after crop, before DBSCAN. Saved to YAML.")
    s.add_argument("--cell-median-reject-grid-res", type=float, default=0.001,
                   help="XY cell size (m) for the cell-median-reject filter. Default 1 mm.")
    s.add_argument("--reference-filter-ply", default="",
                   help="Path to a reference cavity PLY. If set, after crop the cloud "
                        "is matched against the reference (optional ICP) and points "
                        "farther than --reference-filter-tol from any reference point "
                        "are dropped. Preserves features up to tol, kills multipath "
                        "ghosts beyond it. Saved to YAML. '' = disabled.")
    s.add_argument("--reference-filter-tol", type=float, default=0.002,
                   help="Distance tolerance (m) for the reference filter. Default 2 mm.")
    s.add_argument("--reference-filter-no-icp", action="store_true", default=False,
                   help="Disable the ICP alignment step of the reference filter "
                        "(useful if input and reference are already in the same frame).")
    s.add_argument("--reference-filter-icp-threshold", type=float, default=0.005,
                   help="ICP correspondence threshold (m) for reference-filter alignment. "
                        "Default 5 mm; loosen for larger session-to-session drifts.")
    s.add_argument("--no-reference-filter", action="store_true", default=False,
                   help="Master switch: skip the reference-filter step entirely, "
                        "regardless of inherited ply/icp/tol settings. Saved to YAML "
                        "as reference_filter_enabled: false so measure and compare "
                        "also skip it.")
    s.add_argument("--smooth-sigma-mm", type=float, default=0.0,
                   help="If >0, switch volume integration from Delaunay to the "
                        "smoothed-heightmap method (volume_heightmap_smooth) with "
                        "Gaussian σ = this value in mm. Removes the per-cell Z "
                        "jitter visible on zoom. TRADE-OFF: single-paper Cohen d "
                        "drops ~40 % (3.45 → 2.10 on runs_5 vs runs_6), double-"
                        "paper Cohen d is essentially unchanged (11.74 → 10.14). "
                        "Scan-count-driven volume gap (8 vs 24 scans) is NOT fixed "
                        "by smoothing — that's real missing wall coverage. "
                        "Saved to YAML. Default 0 (Delaunay).")
    s.add_argument("--no-smooth", action="store_true", default=False,
                   help="Master switch: force smoothed-heightmap off "
                        "(smooth_sigma_mm=0, i.e. use volume_delaunay) regardless "
                        "of the inherited prior's smooth_sigma_mm value. Saved to YAML.")
    _add_icp_args(s)
    s.set_defaults(func=cmd_setup)

    # measure
    m = sub.add_parser(
        "measure",
        help="Non-interactive: reads YAML, applies saved setup, prints volume",
    )
    m.add_argument("--run", required=True, help="Run folder")
    m.add_argument("--config", required=True, help="YAML config from `setup`")
    m.add_argument("--poses", help="RAPID poses file (required for robot strategy)")
    m.add_argument("--show", action="store_true", help="Pop a final window with the measured cavity")
    m.add_argument("--recompute", action="store_true",
                   help="Ignore cached result in {run_dir}/.volumen_cache/ and re-measure")
    m.add_argument("--save-reference", default="",
                   help="Path to a PLY file to write the final cavity cloud (after "
                        "DBSCAN + MAD, before Delaunay) so it can be used as the "
                        "reference for --reference-filter-ply on future runs.")
    m.set_defaults(func=cmd_measure)

    # compare — batch over multiple runs × strategy × icp on/off
    c = sub.add_parser(
        "compare",
        help="Batch-measure multiple runs (optionally both strategies × both ICP settings) and write CSV",
    )
    c.add_argument("--runs", nargs="+", required=True, help="Run folders")
    c.add_argument("--config-marker", "--cm", dest="config_marker",
                   default="configs/mould1.yaml",
                   help="YAML config calibrated on marker scans (default: configs/mould1.yaml)")
    c.add_argument("--config-robot", "--cr", dest="config_robot",
                   help="YAML config calibrated on robot-kinematics scans")
    c.add_argument("--poses", help="RAPID poses file (required if --config-robot given)")
    c.add_argument(
        "--icp", choices=["both", "on", "off"], default="both",
        help="Test ICP on, off, or both (default)",
    )
    c.add_argument("--out", default="results/compare.csv", help="CSV output path")
    c.add_argument("--recompute", action="store_true",
                   help="Ignore per-run cache in {run_dir}/.volumen_cache/ and re-measure everything")
    c.set_defaults(func=cmd_compare)

    # report — PDF from a compare CSV
    rep = sub.add_parser(
        "report",
        help="Render a PDF report (tables + bar chart) from a compare CSV",
    )
    rep.add_argument("--csv", default="results/compare.csv", help="Input compare CSV (default: results/compare.csv)")
    rep.add_argument("--out", default="results/report.pdf", help="Output PDF path")
    rep.add_argument("--title", help="Report title (default: derived from CSV filename)")
    rep.set_defaults(func=cmd_report)

    # matrix — pairwise run-vs-run difference table
    mx = sub.add_parser(
        "matrix",
        help="Print (and optionally save) the pairwise run-vs-run volume difference matrix",
    )
    mx.add_argument("--csv", default="results/compare.csv", help="Input compare CSV")
    mx.add_argument("--out", help="Output matrix CSV (optional)")
    mx.add_argument("--strategy", choices=["marker", "robot"],
                   help="Filter to one strategy (default: use all rows)")
    mx.add_argument("--icp", choices=["on", "off"],
                   help="Filter to one icp mode (default: use all rows)")
    mx.add_argument(
        "--metric", default="volume",
        help=(
            "What to tabulate. 'volume' (default) uses volume_mL. "
            "'section-<z_mm>' uses the cavity cross-section area at z=<z_mm> "
            "mm, e.g. 'section--5' for z=-5 mm. Requires a CSV with section "
            "columns (produced by compare on cache-schema >= 2)."
        ),
    )
    mx.set_defaults(func=cmd_matrix)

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
    d.add_argument("--strategy", choices=["marker", "robot"], default="marker")
    d.add_argument("--poses", help="RAPID poses file (required for --strategy robot)")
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
