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
   Load 10 PLY files → scale mm→m → voxel downsample to 1mm → remove outliers
   → estimate normals

2. MERGE (ICP)
   Sequential pairwise point-to-plane ICP at 0.5mm threshold
   Scan 1 is reference; each subsequent scan aligns to the previous one
   Result: single merged point cloud (~800k pts)

3. REBUILD AT FINER RESOLUTION (optional, default 0.5mm)
   Re-load original scans at 0.5mm voxel, apply the ICP transforms from step 2
   Result: denser merged cloud (~300k pts) for more precise volume

4. PLANE ALIGNMENT
   User picks ≥3 points on the top flat surface of the mould (once per setup)
   SVD fits a plane → rotation matrix aligns plane normal to +Z
   After transform: cavity is at z<0, top plane is at z=0

5. CROP
   User-defined AABB in the plane-aligned frame
   Removes everything outside the cavity region (surrounding metal, table, etc.)
   Per-run config compensates for ICP chain drift (~0.5-2mm between runs)

6. DBSCAN CLUSTERING
   Isolates the main cavity cluster from parasitic blobs or stray points
   Runs on a 2mm-voxel preview for speed, lifts membership back to full-res

7. MAD SPIKE FILTER (k=2)
   For each point, compares its Z to the median Z of its 30 nearest XY neighbors
   Removes points deviating >2× the local median absolute deviation
   The mould surface is physically smooth — any spike is scan noise

8. VOLUME COMPUTATION
   Two methods available:
   a) Delaunay 2D: triangulate XY, sum |z_avg| × triangle_area per simplex
      Triangle edge filter (10mm) removes convex-hull spanning artifacts
   b) Heightmap: project to fixed 0.25mm XY grid, take median Z per cell,
      sum |z| × cell_area. More consistent (fixed grid, no thickness effect)

9. VISUALIZATION
   Closed-mesh viewer: Delaunay bottom + flat top cap at z=0 + side walls
   Shows the physical shape of the volume being measured
```

## Config file

Each run (or group of runs) has a YAML config containing:
- `plane_points` — the 6 clicked points (reusable across runs of same mould)
- `plane_transform` — 4×4 matrix derived from plane_points
- `crop_min / crop_max` — AABB bounds in the plane-aligned frame
- `icp` — voxel_size, threshold, max_iteration, enabled
- `dbscan` — eps, min_points
- `volume` — voxel_size (for rebuild), mad_k, mad_neighbors

The config is created once via interactive `setup` and replayed via `measure`.

## Key numbers (this mould, 10 runs)

- Mean volume: **~201 mL**
- Run-to-run std: **0.26 mL**
- Run-to-run spread: **0.81 mL**
- Paper detection (1 paper ~0.5 mL displaced): **SNR 2.3** (detectable)

## What limits consistency

1. **ICP chain drift** (~0.5-2mm per run) — the dominant noise source.
   Each run's ICP converges to a slightly different solution for scans 2-10.
   Per-run configs compensate by adjusting crop bounds.

2. **Marker-plate detection noise** (~0.05mm per scan) — negligible.

3. **Scanner noise** (~0.3mm per point) — handled by MAD filter + averaging.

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
