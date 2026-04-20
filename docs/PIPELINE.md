# Volume measurement pipeline — short notes

## What we measure

The **cavity volume** of a glass bottle mould half. The mould is a metal block
with a half-cylinder carved into it (half of a bottle shape). Two halves clamp
together to form the full bottle. We measure the empty space inside one half —
the space that liquid glass fills during blowing.

## Why

To verify that different moulds (or the same mould over time) have consistent
cavity volume. We need to detect volume changes as small as **~0.5 mL** on a
~200 mL cavity. Consistency matters more than absolute accuracy — we compare
moulds against each other, not against a reference standard.

## Physical setup

- **Workpiece**: glass bottle mould half, stationary on a table
- **Scanner**: Photoneo 3D scanner (structured light, 0.17 mm point-to-point)
- **Robot**: ABB, carries the scanner to 10 pre-programmed poses around the mould
- **Calibration plate**: marker plate visible in all scans, defines a common
  coordinate frame so all 10 scans can be merged

## What the scanner produces

Per run (one complete measurement):
- 10 × `mark_scN.ply` — point clouds in the marker-plate coordinate frame
- 10 × `cam_scN.ply` — same scans in camera frame (unused in our primary pipeline)

Multiple runs are captured per session (same setup, repeated measurements).

## Pipeline steps

```
1. LOAD + PREPROCESS
   Load 10 mark_scN.ply files → scale mm→m → voxel downsample to 1mm
   → remove outliers → estimate normals

2. MERGE (NO ICP — marker plate only)
   All scans are already in marker-plate coordinate frame.
   Simply concatenate — no ICP registration needed.
   The marker plate provides ~0.05mm accuracy, far better than ICP's
   ~0.5-2mm chain drift on smooth symmetric cavities.

3. REBUILD AT FINER RESOLUTION (0.5mm)
   Re-load original scans at 0.5mm voxel, apply identity transforms
   Result: denser merged cloud (~300k pts) for more precise volume

4. PLANE ALIGNMENT
   User picks ≥3 points on the top flat surface of the mould (once per setup)
   SVD fits a plane → rotation matrix aligns plane normal to +Z
   After transform: cavity is at z<0, top plane is at z=0

5. CROP
   User-defined AABB in the plane-aligned frame
   Removes everything outside the cavity region (surrounding metal, table, etc.)
   ONE config works for ALL runs (no per-run tuning needed without ICP)

6. DBSCAN CLUSTERING
   Isolates the main cavity cluster from parasitic blobs or stray points
   Runs on a 2mm-voxel preview for speed, lifts membership back to full-res

7. MAD SPIKE FILTER (k=2)
   For each point, compares its Z to the median Z of its 30 nearest XY neighbors
   Removes points deviating >2× the local median absolute deviation
   The mould surface is physically smooth — any spike is scan noise

8. VOLUME COMPUTATION
   Heightmap: project to fixed 0.25mm XY grid, take median Z per cell,
   sum |z| × cell_area. Consistent (fixed grid, no thickness effect).
   Also available: Delaunay 2D with triangle edge filter as a cross-check.
   Also available: per-scan grid fusion (no DBSCAN/MAD, fuses at grid level).

9. VISUALIZATION
   Closed-mesh viewer: Delaunay bottom + flat top cap at z=0 + side walls
   Shows the physical shape of the volume being measured
```

## Config file

ONE config per mould, used unchanged for all runs:
- `plane_points` — the clicked points on the top surface
- `plane_transform` — 4×4 matrix derived from plane_points
- `crop_min / crop_max` — AABB bounds in the plane-aligned frame
- `icp` — enabled: false (ICP off by default)
- `dbscan` — eps, min_points
- `volume` — voxel_size (for rebuild), mad_k, mad_neighbors

Created once via interactive `setup --no-icp` and replayed via `measure`.

## Key numbers (this mould, 10 runs, one config)

- Mean volume: **~210 mL**
- Run-to-run std: **0.10 mL**
- Run-to-run spread: **0.35 mL**
- Paper detection (1 paper ~0.46 mL displaced): **SNR 4.8** (clearly detectable)
- Paper detection (2 papers ~0.94 mL): **SNR 10.1**

## What limits consistency

1. **Marker-plate detection noise** (~0.05mm per scan) — the dominant
   remaining noise source. Small, well-behaved, consistent.

2. **Scanner noise** (~0.3mm per point) — handled by MAD filter + multi-scan
   averaging in the heightmap.

3. **ICP is OFF** — sequential pairwise ICP was the previous dominant noise
   source (~0.5-2mm chain drift per run). Removing it and trusting the
   marker plate improved consistency by 10×.

## Why ICP was removed

Sequential pairwise ICP (scan_i → scan_{i-1}) accumulates alignment error
along the chain. On a smooth, symmetric half-cylinder cavity, ICP suffers
from the "aperture problem" — it slides scans along the cylinder axis
because the error metric looks identical in those directions. The marker
plate provides ~0.05mm accuracy per scan, which is 10-40× better than
ICP's cumulative drift. Removing ICP and trusting the marker plate was
the single biggest improvement in the project.

## Commands

```bash
# One-time interactive setup (per mould/run)
uv run python volumen.py setup --run path/to/runN --out configs/name.yaml

# Non-interactive measurement
uv run python volumen.py measure --run path/to/runN --config configs/name.yaml

# Batch comparison
uv run python volumen.py compare --runs path/to/run{1,2,3} --config-marker configs/name.yaml

# Pairwise difference matrix
uv run python volumen.py matrix --csv results/compare.csv

# PDF report
uv run python volumen.py report --csv results/compare.csv --out docs/report.pdf
```

## Diagnostics (cache schema v2, added 2026-04-20)

Every `measure` / `compare` now also records and reports:

- **Plane-fit residual** (mm) — RMS distance of the saved `plane_points` from
  their fitted plane. Low (<0.05 mm) = user picked truly flat extremities.
  High = points clicked across a curved/grooved region; volume is biased.
  Setup prints a warning above the threshold.
- **Cavity QC**: coverage %, max empty hole (mm²), rim-point density
  (pts/mm² in the 1 mm ring below the picked plane), Z-depth percentiles.
  Surfaces the numbers that were previously computed only when the
  (unused) heightmap path was invoked.
- **Section areas**: XY footprint area of the cavity at fixed Z levels
  (default −2/−5/−10/−15/−20 mm). Override via `section_z_levels_mm` in
  the YAML. Exposed as `section_area_zN_mm2` columns in the compare CSV
  and as a line-chart page in the PDF report. Lets you see *where* along
  the cavity depth a volume difference actually lives — the thesis's
  ring-gauge-at-height idea applied to mould halves.

## Crop safety offset

`crop_max[2]` should stay **at least 0.3–0.5 mm below the picked plane**
(i.e. `crop_max[2] ≤ -0.0005`). Tighter crops include rim/chamfer points
where scanner noise and parting-line transitions dominate Z variance.
Setup prints a warning if the tuned crop leaves less than 0.3 mm of
safety offset. See `docs/OPEN_ISSUES.md` for the empirical evidence
(tight-crop config with 28 % of cavity → 10× worse std).
