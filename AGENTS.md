# AGENTS.md

Notes for humans and coding agents working on this codebase. Start with
README.md for what the tool *is*; this file is about how it was built, the
conventions to keep, and the traps we've already stepped in.

## One-line purpose

Measure the cavity volume of a cylindrical glass-mold half from 10
multi-view 3D scans, repeatably across runs of the same mould, with a
calibration that's set up once (click top plane + crop + DBSCAN eps) and
replayed non-interactively on any later run.

## Architecture

```
scans (mark_scN.ply) ─┐
                      ▼
              merge_marker (sequential pairwise point-to-plane ICP)
                      ▼
              plane pick (SVD) ──► plane_transform (4x4)
                      ▼
              tune GUI (sliders + numedits + -/+ buttons) ──► tilt + crop
                      ▼
              DBSCAN tuner (live) ──► eps + min_points
                      ▼
              cluster_largest (DBSCAN on 2mm voxel, lift via KDTree)
                      ▼
              volume_delaunay (2D Delaunay slice-sum integral) ──► mL
                      ▼
              build_closed_volume_mesh (bottom + top cap + side walls)
                      ▼
              verify_closed_mesh (fast watertight + divergence-theorem volume)
                      ▼
              YAML config
```

Two coordinate frames matter:

- **marker-plate frame** — `mark_scN.ply` files are natively here. Stable
  across runs iff the physical plate doesn't move.
- **plane-aligned frame** — result of applying `plane_transform`. Top plane
  at z=0, cavity at z<0. All crop bounds and DBSCAN clustering happen here.

## Tech stack

- Python 3.11+ (pulled automatically by uv). Tested on 3.12.
- `uv` for env + deps — prefer `uv add …` / `uv sync` over `pip install`.
- `open3d` 0.19 — 3D point clouds, meshes, visualization, GUI. **DO NOT**
  call `mesh.is_watertight()` or `mesh.get_volume()` on meshes >10k
  vertices; see pitfalls below.
- `scipy` — Delaunay, cKDTree, Rotation.
- `matplotlib` — only for rendering the legend PNG (headless Agg backend;
  we explicitly avoid interactive matplotlib).
- `pyqt6` — required as a fallback for matplotlib; not used interactively.
- `pyyaml` — YAML config serialization.

## Running

```
uv sync
uv run python volumen.py <subcommand> ...
```

There's no `__main__` entry point yet beyond `volumen.py`; run it directly.

## Conventions

- **Units**: meters everywhere inside the pipeline. PLYs are in mm and get
  scaled by `preproc.MM_TO_M = 1/1000` on load.
- **Point clouds**: prefer Open3D legacy `PointCloud` (not tensor-based).
- **Indices**: scan numbers are 1-based in the filename and in user-facing
  CLI args (e.g. `--skip 3,8`). Internal list indices in
  `merge_marker` are 0-based.
- **Native types in YAML**: use `lib.config._to_native` before `yaml.safe_dump`
  — numpy scalars (np.float64, np.int64) can't be serialized by PyYAML.
- **Interactive windows**: only `setup`'s three GUI stages (plane picker,
  tune GUI, DBSCAN tuner) block; `measure` is fully non-interactive (the
  viewer in `--show` mode is modal but optional).
- **Logging**: plain `print(..., flush=True)` — no logging library. Output
  must stay flushed so intermediate progress shows up before a blocking
  Open3D call.

## Module responsibilities

| Module | Owns |
|---|---|
| `volumen.py` | CLI, command dispatch, end-to-end flow orchestration |
| `lib/config.py` | `CalibConfig`, YAML IO, numpy→native sanitization |
| `lib/io_plys.py` | Scan file discovery + natural sort |
| `lib/preproc.py` | Load, scale, outlier-remove, voxel-down, normals |
| `lib/merge_marker.py` | Marker-space sequential pairwise ICP merge |
| `lib/plane.py` | Shift+click picker, plane fit, align-to-+Z, reuse saved points |
| `lib/crop.py` | Terminal-prompt crop (legacy, used only with `--no-gui`) |
| `lib/tune_gui.py` | Open3D GUI: tilt + crop sliders, DBSCAN tuner |
| `lib/volume.py` | DBSCAN cluster largest, Delaunay volume, closed mesh + fast verify |
| `lib/diag_cross.py` | Per-scan cross-run comparison (no ICP) |
| `lib/viz.py` | Coord frame, show helpers, legend PNG |

## Shared constants that MUST stay in sync

- `lib.volume.DBSCAN_PREVIEW_VOXEL` ≡ the voxel size used by the DBSCAN
  tuner preview in `lib.tune_gui.DBSCAN_PREVIEW_VOXEL`. The tuner imports
  this constant from `volume` so they can't drift. Both are 2 mm.

## Key design decisions

### ICP threshold is tight (0.5 mm) by default
Cylindrical mold cavities have rotational symmetry in the wall region.
Point-to-plane ICP with a loose threshold (2 mm) will slide scans around
that axis looking for "improvements" and destabilize a well-aligned merge.
Tight threshold + many iterations lets ICP refine only; cumulative
translation can still reach several mm via small steps.

### DBSCAN runs on a downsampled preview in both tune and final
If you run DBSCAN at different densities, cluster membership changes: a
yellow "small cluster" at 2 mm voxel becomes part of the green largest at
1 mm voxel. Users would see one thing in the tuner and get a different
result in the final measurement. `cluster_largest` therefore downsamples to
the same 2 mm voxel, DBSCANs there, then lifts membership back to
full-resolution via `cKDTree` lookup (keep full-res points whose nearest
preview neighbor is within 1.5 × voxel).

### Volume is computed two independent ways as a sanity check
- **Delaunay slice-sum** — the primary value, integrates `|z_avg × area|`
  per 2D Delaunay triangle at full resolution.
- **Closed-mesh divergence theorem** — built on a 1.5 mm voxel-downsampled
  cloud for viewer performance.

They agree within ~0.5 % on clean data. Agreement is printed in the setup's
final banner. Disagreement > 2 % = investigate.

### Plane points are saved, not just the transform
We save both `plane_points` (raw XYZ in marker frame) and the derived
`plane_transform`. On re-running `setup`, the saved points are shown as red
spheres and the user can accept/reject. This lets us re-derive the
transform if the picker math ever changes, and gives a human-readable
sanity check.

## Pitfalls that cost real time — learn from these

### Open3D `mesh.is_watertight()` / `mesh.get_volume()` are O(N²) on 0.19
At 100 k vertices these take minutes to return. Use `_is_watertight_fast`
(edge-count over undirected hashes) and `_mesh_volume_fast` (divergence
theorem) from `lib/volume.py` instead. Both run in <100 ms on 200 k
triangles.

### Matplotlib interactive backends freeze next to Open3D
Matplotlib's Qt event loop and Open3D's event loop fight for the GUI
thread. A `plt.show(block=False)` call followed by an Open3D
`draw_geometries` causes the matplotlib window to freeze forever. Fix: set
matplotlib backend to `Agg` unconditionally and render legends to PNG,
then open via `xdg-open` (a detached subprocess with its own event loop).
See `lib/viz.py`.

### Delaunay top-cap duplicates break watertightness
If a bottom point is already at `z == plane_z` (or within noise), its
top-cap duplicate has identical XYZ. `remove_duplicated_vertices` doesn't
always catch this. Two fixes applied together:
1. Snap anything within `snap_tol` (1 mm) of the plane to exactly
   `plane_z`.
2. For each bottom vertex, only create a separate top-cap vertex if it's
   strictly below `plane_z`. Otherwise the vertex serves as both bottom
   and top (`top_of` in `build_closed_volume_mesh`).
3. Drop simplices whose three vertices are all on the plane — their
   bottom and top copies would overlap with opposite winding.

### Side-wall winding matters
Getting the outward-facing normal direction right requires thought: for
a boundary edge `a→b` in a CCW 2D Delaunay simplex, the interior is on
the LEFT of the edge, so the side wall must face the RIGHT. The correct
triangle pair is `(a_top, b_bot, b_top)` + `(a_top, a_bot, b_bot)`.
Swapping them produces inward normals → Open3D renders the mesh with
inside-out lighting that looks like half the walls are missing.

### PyYAML can't dump numpy scalars
`np.float64(-0.032)` produces `RepresenterError` at dump time. Always
convert via `_to_native` before `yaml.safe_dump`. Common offender: any
field that was set from an `ndarray` slice (`list(bounds[0])` preserves
np.float64).

### The `_` variable name as both loop var and filter
Don't write `[ab for (_, ab) in items.values() if _ == 1]` — the `_` is
being referenced twice with different intent. Use a clearer name.

## Testing

Synthetic tests live as ad-hoc inline `uv run python -c "..."` invocations
in the chat history; no pytest suite yet. Candidates to formalize:

- Flat floor: a 1 cm × 1 cm square cloud at z=-5 cm → volume = 5 cm³
  (exact) and mesh is watertight.
- Clean half-cylinder cavity: r=3 cm, L=20 cm → analytic vs delaunay vs
  mesh agreement within 0.5 %, mesh watertight.
- Gaussian bowl: analytic integral ≈ A π σ² → delaunay agreement within
  2 %, mesh watertight.
- Noisy half-cylinder (10 % random dropouts, 0.3 mm noise): delaunay still
  ≈ analytic; mesh may not be watertight and that's tolerated (Delaunay
  value is the reported one).

## Empirical performance targets (on a laptop)

| Stage | Input size | Time |
|---|---|---|
| Preprocess single scan | 3.2 M → 110 k pts | 0.5 s |
| Pairwise point-to-plane ICP | ~110 k vs 110 k | 0.4 s |
| 10-scan merge (marker-space) | 10 scans | ~5 s |
| Full-res closed-mesh build | 100 k pts | 0.8 s |
| Downsampled closed-mesh build (1.5 mm) | 13 k pts | 0.05 s |
| Fast watertight + volume check | 200 k tris | <100 ms |
| Open3D's `is_watertight` | 60 k vertices | **95 s — never call** |

## When to start a new milestone

Current milestones are tracked in the roadmap at the bottom of README.md.
When adding a new major feature:

1. Before code: update `README.md#roadmap` and discuss the design in a
   brief plan file under `.claude/plans/…`.
2. Don't regress the existing `setup` → `measure` → `diagnose` flow.
3. Keep `lib/` modules under 500 lines. Split when they drift past that.
4. If a new subcommand uses a new dependency, update `pyproject.toml` AND
   `README.md#install`.

## Coordinate system cheat sheet

```
marker-plate frame    (raw mark_scN.ply coords)
       │  plane_transform (4x4, from saved plane_points)
       ▼
plane-aligned frame   (z=0 at top plane, cavity at z<0)
       │  AABB crop (from configs YAML crop_min/crop_max)
       ▼
cropped region        (DBSCAN / Delaunay happen here)
```

Transformations compose left-to-right: `cfg.plane_T` is the matrix that
moves marker-frame points into plane-aligned frame. `measure` does
`aligned = merged.transform(cfg.plane_T)` then `aligned.crop(AABB)`.

## One-line commit guidance

Use present-tense imperative, describe the **why** not the **what**:
- Good: `Skip all-on-plane simplices to keep closed mesh manifold`
- Bad:  `Added filter to build_closed_volume_mesh`

Group unrelated changes into separate commits.
