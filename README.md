# volumen

Cavity volume measurement of cylindrical glass-mold halves from multi-view 3D
scans captured by a scanner mounted on an ABB robot.

Each run is a set of 8–24 scans of the same mould from different robot poses,
stored as PLYs in a run folder. Scans can be expressed in two coordinate
frames depending on the scanner's output mode:

- **marker-plate frame** (`mark_scN.ply`) — positions derived from a
  calibration plate visible in every scan. This is the pipeline's primary
  input.
- **camera frame** (`cam_scN.ply`) — raw scanner output. Used by the
  (not-yet-implemented) robot-kinematics path as a cross-check.

## Sample data not included

The scan datasets (`runs_1`, `runs_5`, `runs_8_vertical_cam`, etc.) used
to develop and validate this pipeline are **not** redistributed with the
code. YAML configs under `configs/` and documentation under `docs/` refer
to a sibling directory `../20260414_sve/` that external users won't have.
Bring your own `mark_scN.ply` scans; run `volumen setup` once per mould
to produce a matching config (plane points + crop + DBSCAN + reference
cavity). The pipeline itself works on any marker-plate PLY input from
compatible scanners.

## Install

Requires [uv](https://github.com/astral-sh/uv).

```
cd volumen
uv sync
```

Python 3.11+ is pulled automatically. Dependencies: `open3d`, `numpy`,
`scipy`, `pyyaml`, `matplotlib`.

## Typical workflow

Once per mould (interactive, saves a reusable YAML config):

```
uv run python volumen.py setup --run ../20260414_sve/run1 --out configs/mould1.yaml
```

Then batch-measure the same mould across additional runs (non-interactive,
uses the saved config):

```
uv run python volumen.py measure --run ../20260414_sve/run3 --config configs/mould1.yaml
uv run python volumen.py measure --run ../20260414_sve/run4 --config configs/mould1.yaml
```

Diagnose a suspicious run (scan-by-scan comparison against a known-good run):

```
uv run python volumen.py diagnose --ref ../20260414_sve/run1 --target ../20260414_sve/run2
```

Inspect a run's raw merge (rainbow-colored, optional step-by-step viewer):

```
uv run python volumen.py inspect --run ../20260414_sve/run1 --no-icp
uv run python volumen.py inspect --run ../20260414_sve/run1 --step-viz
```

## Subcommands

### `setup`
Interactive one-time calibration. Flow:

1. Loads `mark_sc*.ply` from `--run`, runs sequential pairwise point-to-plane
   ICP refinement (threshold 0.5 mm by default), and shows the merged cloud.
2. Either prompts you to shift-click ≥3 points on the top plane, or — if the
   `--out` YAML already exists — offers to reuse the previously picked points.
3. Opens a **GUI** with sliders, number-edit fields, and -/+/--/++ buttons
   for tilt angles (rx/ry/rz) and crop bounds (x/y/z min/max). Green points
   are kept; gray points are removed; the AABB is drawn as a red wireframe.
4. Opens a second **GUI** for DBSCAN tuning (`eps`, `min_points`). Green =
   largest cluster (what becomes the volume), yellow = other clusters, gray =
   noise.
5. Shows the largest cluster, then shows a watertight closed-volume mesh
   (Delaunay bottom + flat top cap at z=0 + side walls) painted blue.
6. Prints the volume (m³ / L / mL / µL) and a sanity check comparing the
   Delaunay slice-sum integral against the mesh's divergence-theorem volume.
7. Writes the full config to `--out`.

Flags:
- `--no-icp` — skip ICP refinement (trust marker-plate alignment alone)
- `--no-gui` — fall back to terminal prompts instead of GUI sliders
- `--skip "3,8"` — exclude specific scans by 1-based index
- `--icp-threshold`, `--voxel-size`, `--dbscan-eps`, `--dbscan-min-points`

### `measure`
Non-interactive replay of a saved `setup`. Same merge pipeline, applies the
saved plane transform + crop + DBSCAN params, prints volume.

- `--show` — pops the closed-mesh viewer after computing volume.

Fails soft with a diagnostic block if the merged cloud doesn't land in the
saved crop region (usually means the target run's scans are in a different
coordinate frame).

### `compare`
Batch-measure multiple runs under any combination of
marker/robot strategy × ICP on/off. Writes a row per measurement to CSV
and prints a grouped summary table with mean/std/min/max/spread.

```
uv run python volumen.py compare \
    --runs ../20260414_sve/run1 ../20260414_sve/run3 ../20260414_sve/run4 \
    --config-marker configs/mould1_marker.yaml \
    --config-robot  configs/mould1_robot.yaml \
    --poses         ../20260414_sve/pozicije.txt \
    --icp both \
    --out results/all_variants.csv
```

Flags:
- `--runs` — one or more run folders.
- `--config-marker` — YAML calibrated with `--strategy marker`.
- `--config-robot` — YAML calibrated with `--strategy robot`. If given,
  `--poses` is also required.
- `--poses` — RAPID `pozicije.txt` (parsed for `aascan*` robot targets).
- `--icp {both|on|off}` — run ICP on, off, or both (default).

The CSV columns are:
`run, strategy, icp, volume_mL, volume_m3, merged_pts, cluster_pts,
icp_mean_fitness, icp_mean_rmse, status`.

### `inspect`
Diagnostic merge with rainbow-colored scans. Pops a system image-viewer
window showing the color-to-filename legend.

- `--no-icp` — show raw marker-frame concat (no refinement)
- `--step-viz` — open a window after each scan is added (find bad pairs)
- `--skip "8"` — exclude scans

### `diagnose`
Per-scan cross-check between two runs. For each N, compares
`ref/mark_scN.ply` vs `target/mark_scN.ply` directly (no ICP). Reports
centroid offset, per-point median and p95 distance, and overlap percent at a
2 mm threshold. Flags scans that diverged.

Use this when `measure` or `inspect` on a run looks anomalous — it pinpoints
which individual scans are misaligned.

## Config file (YAML)

Written by `setup`, read by `measure`.

```yaml
strategy: marker
plane_points:           # XYZ coords clicked on the top plane (in marker-plate frame)
  - [x, y, z]
  - ...
plane_transform:        # 4x4: marker-frame → plane-aligned frame (z=0 = plane)
  - [...]
crop_min: [x, y, z]     # in the plane-aligned frame
crop_max: [x, y, z]
skip_scans: []
icp:
  voxel_size: 0.001
  threshold: 0.0005
  max_iteration: 200
  enabled: true
dbscan:
  eps: 0.003
  min_points: 10
```

## Frame of reference

1. `mark_scN.ply` files are natively in the **marker-plate coordinate frame**.
   As long as the physical plate doesn't move between runs, all scans across
   all runs share this frame.
2. `plane_transform` (computed during setup) rotates that frame so your
   picked top plane is at z=0 and the cavity lies at z<0.
3. `crop_min/max` define a bounding box in the plane-aligned frame.

Consequence: the same YAML config is reusable across any runs of the same
mould as long as the plate hasn't moved.

## Algorithms

- **Merge (marker-space)** — sequential pairwise point-to-plane ICP with a
  tight 0.5 mm correspondence threshold. Lifted from the pattern in the
  original `volume-calc4.py`.
- **Plane fit** — SVD on the clicked points; rotation via Rodrigues.
- **Cluster** — DBSCAN on a 2 mm voxel-downsampled preview (kept consistent
  between the tune GUI and the final step so what you see = what you get),
  then nearest-neighbor lift back to full-res.
- **Volume** — 2D Delaunay over XY + signed prism integral
  `|z1+z2+z3| * triangle_area / 6` per simplex. This is the volume between
  the picked plane and the cavity surface.
- **Closed mesh** — Delaunay bottom + flat top cap at z=0 + side walls along
  the 2D boundary edges, with outward-facing winding. Watertight and
  oriented. The mesh volume agrees with the Delaunay integral to ≤0.5%.

## Empirical results

Tested on `20260414_sve/run1..run4`:

| Run | Volume (mL) | ICP mean fitness | Notes |
|---|---|---|---|
| run1 | 201.9434 | 0.486 | setup run |
| run2 | — | 0.006 | capture-level failure; not in same marker frame as others |
| run3 | 202.0235 | 0.468 | |
| run4 | 202.1806 | 0.478 | |

Repeatability across the three good runs: 0.24 mL spread, i.e. **~0.12 %** of
the measured volume. Run2 is an outlier at the scanner level — its scans are
offset by ~50 cm in z and don't overlap with each other (ICP fitness ~0.01
vs ~0.5 for the good runs).

ICP on/off comparison (marker strategy, run1/3/4, via `compare`):

| Mode | N | mean (mL) | spread (mL) | rel. spread |
|---|---|---|---|---|
| icp=on  | 3 | 202.0492 | 0.2371 | 0.117 % |
| icp=off | 3 | 203.8872 | 1.1014 | 0.540 % |

ICP **improves repeatability 4.5×** and shifts the mean by ~0.9 %, so it's
doing real refinement work on top of the marker-plate's alignment.

## Known issues / pitfalls

- **Open3D `mesh.is_watertight()` and `mesh.get_volume()` are O(N²) on 0.19.**
  Not usable at 100 k vertices (would take minutes). We use our own
  vectorized edge-count + divergence-theorem computation instead
  (`lib/volume.py`).
- **Matplotlib Qt event loop conflicts with Open3D's event loop.** Showing a
  matplotlib popup while an Open3D window is up freezes both. The scan color
  legend is therefore rendered to a PNG and opened via `xdg-open`, which
  spawns the system image viewer in its own process.
- **Delaunay duplicate vertices at the plane boundary.** Scan noise leaves
  some boundary points just above and some just below z=0, producing a
  non-manifold mesh. We snap everything within 1 mm of the plane to z=0 and
  drop simplices whose three vertices are all on the plane.
- **ICP with a loose threshold on a smooth/symmetric cavity can drift** —
  point-to-plane ICP at threshold 2 mm can slide a well-aligned scan around
  the cylinder axis. 0.5 mm is the empirically stable default; we only let
  ICP make tiny refinements of already-good marker-frame alignment.

## Layout

```
volumen/
├── pyproject.toml         # uv-managed deps
├── uv.lock
├── README.md              # this file
├── AGENTS.md              # guide for contributors & coding agents
├── volumen.py             # CLI entry + command dispatch
├── configs/               # per-mould YAML configs (checked in)
│   └── mould1.yaml
├── results/               # CSV outputs (gitignored)
└── lib/
    ├── __init__.py
    ├── config.py          # CalibConfig dataclass + save/load YAML
    ├── io_plys.py         # scan file discovery + natural sort
    ├── preproc.py         # scale, outlier removal, voxel downsample, normals
    ├── merge_marker.py    # marker-space sequential pairwise ICP merge
    ├── plane.py           # pick + fit + align plane to +Z
    ├── crop.py            # terminal-prompt crop (used by --no-gui)
    ├── tune_gui.py        # Open3D GUI: tilt + crop sliders, DBSCAN tuner
    ├── volume.py          # DBSCAN largest cluster + Delaunay volume + closed mesh
    ├── diag_cross.py      # cross-run scan comparison
    └── viz.py             # coord frame, show helpers, legend PNG
```

## Roadmap

- **M1 — end-to-end single run** ✅  (`setup`)
- **M2 — non-interactive replay** ✅  (`measure`)
- **M3 — batch compare + CSV + stats** ✅  (`compare`)
- **M4 — robot-kinematics strategy** ✅  (`--strategy robot` + `--poses`)
- **M5 — diagnostics** (pose-graph merge option, loop-closure residual,
  per-scan marker-vs-kinematics discrepancy) — optional

See AGENTS.md for the pitfalls we hit getting here and conventions for
extending the project.

## License

Copyright © Kontakt d.o.o.

Released under the **Creative Commons Attribution-NonCommercial 4.0
International (CC BY-NC 4.0)** license. See [`LICENSE`](LICENSE) for the
full legal code, or the canonical summary at
<https://creativecommons.org/licenses/by-nc/4.0/>.

You may copy, modify, and redistribute this code and its accompanying
documentation provided that:

1. **Attribution** — you credit Kontakt d.o.o. and link back to this
   repository.
2. **NonCommercial** — you do not use the material for commercial
   purposes.

Note that CC BY-NC is **not** an OSI-approved open-source license because
of the non-commercial restriction; we use "source-available" as a more
accurate term. For commercial licensing inquiries, contact Kontakt d.o.o.

## Acknowledgements

This project was developed as part of a Croatian national research grant
(aktivnost A3) by Kontakt d.o.o. Third-party dependencies retain their
own licenses: Open3D (Apache-2.0), NumPy/SciPy (BSD), PyYAML (MIT),
Matplotlib (PSF-like).
