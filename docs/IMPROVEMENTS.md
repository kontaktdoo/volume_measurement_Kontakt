# Possible improvements for the volumen pipeline

Compiled 2026-04-17 from analysis of external scripts in
`/home/matkok/Projects/volume_measurement/` (calculate-volume-k.py,
volume-calc3k3.py, volume-calc3k4.py, volume-calc3.py) and from lessons
learned during the runs_1/runs_2 measurement sessions.

Each section describes a technique we don't currently use, why it matters,
where the reference implementation lives, and what it would take to
integrate. Ordered roughly by expected impact.

---

## 1. Heightmap lower-envelope (replace DBSCAN for cavity isolation)

**Source:** `calculate-volume-k.py` lines 130–205

**What it does:**
Instead of DBSCAN on the raw 3D cloud, project all cavity points onto an
XY grid and pick the Nth percentile of Z per cell (default: 10th
percentile). This gives a noise-robust "floor of the cavity" surface.
Then apply morphological binary closing/opening on the occupancy mask to
seal micro-gaps. Keep the largest connected component via
`scipy.ndimage.label`. Volume is integrated over this clean heightmap
using the same Delaunay math we already have.

**Why it matters:**
- Completely sidesteps the DBSCAN bridge problem. There's no 3D cluster
  to fragment — the heightmap is inherently 2D and the parasitic blob
  doesn't appear in the lower envelope if it's at a different Z.
- Percentile aggregation (q=10%) is robust to scan noise and stray
  points without needing outlier removal.
- Morphological ops fill small holes from scan shadows without bloating
  the footprint.

**What we'd change:**
- Add `lib/heightmap.py` with `build_heightmap(pcd, grid_res, percentile_q)`
  and `clean_heightmap(hmap, morph_kernel)`.
- In `cluster_largest` (or as an alternative path), convert the cropped
  cloud to a heightmap, clean it, then reconstruct points from the grid
  for Delaunay integration.
- Add `heightmap.grid_res` and `heightmap.percentile_q` to the YAML
  config and the tune GUI.
- Estimated effort: ~150 lines new code + ~50 lines wiring.

**Reference config values (from their config.yaml):**
```yaml
heightmap:
  grid_res: 0.0005      # 0.5 mm grid
  percentile_q: 10       # 10th percentile of Z per cell
  morph_kernel: 3        # 3×3 kernel for close/open
```

---

## 2. Normal-gated region growing (bridge-immune cavity extraction)

**Source:** `volume-calc3k3.py` lines 143–212 (`region_grow_from_seeds`)

**What it does:**
BFS flood-fill from user-picked seed points through a k-NN graph, but
only grows to a neighbor if the **cosine angle between their normals is
below a threshold** (default ~30°). The cavity wall has consistent
surface normals; the bridge connecting to a parasitic blob typically has
normals perpendicular to the wall. Growth stops at the bridge naturally.

**Why it matters:**
- Solves the "parasitic blob connected by a thin bridge" problem we tried
  to solve with erosion (reverted) and seeded DBSCAN (GLFW issues).
- Doesn't depend on point density or DBSCAN eps. Works on any density.
- Preserves rim points — growth includes them because their normals are
  continuous with the interior.

**What we'd change:**
- Add a `region_grow_normals(pcd, seed_xyz, angle_threshold_deg, k_nn)`
  function in `lib/volume.py` or a new `lib/region_grow.py`.
- Estimate normals on the cropped cloud (already done in preprocessing).
- Offer as an alternative to DBSCAN in the tune GUI (radio button or
  dropdown: "clustering method: dbscan | region_grow").
- Estimated effort: ~80 lines new + ~40 lines GUI wiring.

**Key parameters:**
```
angle_threshold_deg: 30    # max angle between normals to grow through
k_nn: 20                   # neighbors per point in the growth graph
```

---

## 3. Auto-derived DBSCAN epsilon

**Source:** `volume-calc3k3.py` lines 214–284 (`isolate_cavity_dbscan`)

**What it does:**
Computes the **median nearest-neighbor distance** of the actual cloud,
then sets `eps = median_nn * multiplier`. Two-pass: tight multiplier
first (1.5×), fallback to loose (3.0×) if the first pass drops >35% of
points.

**Why it matters:**
- Our current eps=0.003 is hardcoded and doesn't adapt to different scan
  densities (e.g., 0.17 mm p2p vs. a future scanner at 0.5 mm p2p).
- Dual-pass with a fail-safe prevents over-fragmentation.
- Would make configs portable across scanners without re-tuning.

**What we'd change:**
- In `cluster_largest`, if `eps == "auto"`, compute median NN → set eps.
- Add `dbscan.eps_mode: auto | manual` to config.
- In the tune GUI, show the auto-derived eps as the default and let the
  user override.
- Estimated effort: ~30 lines.

---

## 4. Seeded DBSCAN with noise re-attachment

**Source:** `volume-calc3k3.py` lines 40–141 (`gentle_seeded_cleanup`)

**What it does:**
1. Run DBSCAN → get clusters.
2. Keep the cluster containing the seed point.
3. For each noise point (label == -1), find its nearest neighbor in the
   kept cluster. If within `reattach_radius` (default 2× eps), add it
   back to the cluster.
4. Fail-safe: if the kept cluster has <65% of total points, skip the
   whole clustering step and return the input unchanged.

**Why it matters:**
- DBSCAN labels border points as noise. Some of these are legitimate
  cavity-rim points that we lose. Re-attachment recovers them.
- The fail-safe prevents catastrophic misclustering from silently
  producing a wildly wrong volume (would print a warning instead).
- We tried to add seeded picking earlier but hit Open3D GLFW conflicts.
  This algorithm works WITHOUT a GUI picker if we compute the seed
  automatically (e.g., centroid of the cropped cloud, or the densest
  region).

**What we'd change:**
- Wrap `cluster_largest` in a `gentle_seeded_cleanup` that adds the
  re-attachment + fail-safe logic.
- Add `dbscan.reattach_radius_mult: 2.0` and
  `dbscan.min_keep_fraction: 0.65` to config.
- Estimated effort: ~60 lines.

---

## 5. Cap-opening for watertight mesh (better closed-volume viz)

**Source:** `volume-calc3k4.py` lines 43–182 (`cap_opening_z`)

**What it does:**
1. Find all boundary edges of the mesh near the top of the cavity
   (Z > 98.5th percentile).
2. Order those edges into a closed loop (walk the boundary).
3. Snap all loop vertices to a flat disk at a common Z.
4. Fan triangles from the loop to a center vertex → watertight cap.

**Why it matters:**
- Our current `build_closed_volume_mesh` uses a brute-force approach:
  duplicate the entire Delaunay triangulation at z=0 as a top cap. This
  creates issues with boundary noise (snap_tol, degenerate simplices,
  non-watertight edge cases we spent hours debugging).
- Their approach is topology-aware: it walks the actual mesh boundary
  and closes just the opening. Much cleaner on noisy data.
- Would make our closed-mesh visualization reliable on all inputs, not
  just synthetic-test-passing ones.

**What we'd change:**
- Replace or augment `build_closed_volume_mesh` with a boundary-walk
  capping step.
- Use `trimesh` for the boundary-loop extraction (their code does).
- Add `trimesh` as a dependency.
- Estimated effort: ~120 lines to port, ~30 lines to wire.

---

## 6. Volume-locked mesh smoothing

**Source:** `volume-calc3k4.py` lines 1227–1233

**What it does:**
1. Taubin smoothing (40 iterations, lambda=0.5, nu=-0.60) — suppresses
   shrinkage that normal Laplacian smoothing causes.
2. Humphrey's Classes smoothing (40 iterations) — removes high-frequency
   texture while preserving volume.
3. Measure volume after smoothing. Compute `scale = (V_before / V_after)^(1/3)`.
   Scale the mesh uniformly by that factor → restores the original volume.

**Why it matters:**
- Aggressive smoothing removes scan noise from the mesh surface, making
  the watertight volume more stable across runs.
- The cubic-root scale lock guarantees the smoothed volume equals the
  pre-smooth volume to within floating-point precision.
- Currently we don't smooth at all — our Delaunay surface is noisy but
  the slice-sum integral averages it out. If we switch to mesh-based
  volume (via cap_opening_z), smoothing becomes valuable.

**What we'd change:**
- Add after `build_closed_volume_mesh`: Taubin → Humphrey → scale lock.
- Add `mesh.taubin_iter`, `mesh.humphrey_iter` to config (defaults 0 =
  disabled).
- Estimated effort: ~40 lines (Open3D has `filter_smooth_taubin` built-in).

---

## 7. Unit-space normalization for Poisson reconstruction

**Source:** `volume-calc3k4.py` lines ~800–832

**What it does:**
Before Poisson surface reconstruction, translates + scales the point
cloud so it fits in a [0,1]³ unit cube. After reconstruction,
denormalizes back to real-world coordinates.

**Why it matters:**
- Poisson reconstruction is numerically sensitive to the absolute scale
  of the input. At real-world scales (meters: 0.001–0.3 range) the
  octree depth/resolution parameters behave very differently than at
  unit scale.
- We don't currently use Poisson (we use Delaunay), but if we ever adopt
  the cap_opening + Poisson + smoothing pipeline from improvement #5/#6,
  this is a prerequisite.

**What we'd change:**
- Wrap Poisson calls in normalize/denormalize.
- Estimated effort: ~20 lines.

---

## 8. Interactive manual cavity picking (fallback)

**Source:** `volume-calc3k3.py` lines 298–371 (`extract_cavity_manual_interactive`)

**What it does:**
Opens a VisualizerWithEditing window. User shift+clicks seed points
inside the cavity. Code builds an AABB (or OBB) around those points
with a configurable margin, then crops the cloud to that box. Replaces
all automatic clustering when it fails.

**Why it matters:**
- Sometimes DBSCAN, heightmap, and region-growing all fail on a
  particularly noisy or oddly-shaped cavity. A manual fallback
  guarantees the user can always extract the region they want.
- We already have a plane picker and a crop GUI. This could be an
  additional "manual extraction" button in the DBSCAN tune GUI that
  bypasses clustering entirely and lets the user draw the region.

**What we'd change:**
- Add a "Manual pick" mode to the DBSCAN step: user clicks 3+ interior
  points → we build a tight OBB + margin → crop replaces cluster.
- Estimated effort: ~60 lines.

---

## 9. Dual-pass mesh reconstruction (BPA + Poisson)

**Source:** `volume-calc3k4.py` lines 804–832

**What it does:**
Detects whether the surface is "thin/planar" or "volumetric" by
checking the ratio of the smallest to largest PCA eigenvalue. If thin →
use Ball Pivoting Algorithm (BPA). If volumetric → use Poisson. Each
has different failure modes; picking the right one per geometry improves
mesh quality.

**Why it matters:**
- The mold cavity is a half-cylinder — it's neither fully planar nor
  fully volumetric. Poisson tends to "inflate" open surfaces; BPA
  handles them better but is noisier. An adaptive choice would give
  cleaner meshes.

**What we'd change:**
- Add eigenvalue-ratio heuristic before mesh reconstruction.
- Implement both BPA and Poisson paths.
- Estimated effort: ~80 lines.

---

## 10. MAD-based outlier bounds with volume-safe clamping

**Source:** `calculate-volume-k.py` lines 692–733

**What it does:**
After building the heightmap, computes the **Median Absolute Deviation
(MAD)** of the Z values. Any cell whose Z is more than `k × MAD` below
the median is clamped upward to the bound (not removed — clamped). This
prevents deep outlier pits from inflating the volume while keeping all
XY coverage.

**Why it matters:**
- Our current pipeline removes outliers via `remove_statistical_outlier`
  which drops points entirely. If a point is dropped from the cavity
  rim, the Delaunay footprint shrinks → volume shrinks.
- Clamping preserves the footprint while bounding the Z contribution.
  Net effect: more stable volume, especially on noisy rims.

**What we'd change:**
- After heightmap construction (if we adopt improvement #1), add a
  MAD-based Z-clamp pass.
- Alternatively, apply the same logic directly to the 3D point cloud:
  clamp (don't remove) any point whose Z is an extreme outlier.
- Add `outlier.mad_k: 3.5` to config.
- Estimated effort: ~25 lines.

---

## 11. Trimesh interop helpers

**Source:** All scripts in volume_measurement/

**What it does:**
Seamless conversion between Open3D TriangleMesh and trimesh.Trimesh
with safety wrappers (`_valid_mesh`, `_clean_inplace`). Trimesh offers
`mesh.is_watertight`, `mesh.volume`, `mesh.fill_holes()`,
`mesh.split()` (connected components) — all faster than Open3D's
equivalents (we already discovered Open3D's `is_watertight` is O(N²)).

**Why it matters:**
- We already work around Open3D's slow mesh operations. Trimesh would
  give us fast watertight checks, volume, hole-filling, and boundary
  extraction out of the box.

**What we'd change:**
- Add `trimesh` to `pyproject.toml`.
- Use trimesh for watertight checks + volume instead of our custom
  `_is_watertight_fast` and `_mesh_volume_fast`.
- Estimated effort: ~30 lines to port, 1 line to add dep.

---

## Priority ranking for implementation

| Priority | Improvement | Impact on volume accuracy | Impact on usability | Effort |
|----------|-------------|--------------------------|---------------------|--------|
| 1 | Heightmap lower-envelope (#1) | High — eliminates bridge artifacts | Medium | ~200 lines |
| 2 | Normal-gated region growing (#2) | High — bridge-immune extraction | High | ~120 lines |
| 3 | Auto-derived DBSCAN epsilon (#3) | Medium — portable across scanners | High | ~30 lines |
| 4 | Seeded DBSCAN + re-attachment (#4) | Medium — recovers rim points | Medium | ~60 lines |
| 5 | Cap-opening watertight mesh (#5) | Medium — reliable closed mesh | Low (viz only) | ~150 lines |
| 6 | MAD-based Z clamping (#10) | Medium — stabilizes noisy rims | Low | ~25 lines |
| 7 | Volume-locked smoothing (#6) | Low–Medium | Low (viz only) | ~40 lines |
| 8 | Trimesh interop (#11) | Low | Medium (code cleanup) | ~30 lines |
| 9 | Interactive manual picking (#8) | None (fallback) | High | ~60 lines |
| 10 | Dual-pass reconstruction (#9) | Low–Medium | Low | ~80 lines |
| 11 | Unit-space normalization (#7) | Conditional (only with Poisson) | Low | ~20 lines |

---

## Quick wins (can implement in <30 minutes each)

1. **Auto-derived eps** (#3) — 30 lines, immediate portability benefit.
2. **MAD-based Z clamping** (#10) — 25 lines, stabilizes noisy rims.
3. **Trimesh interop** (#11) — 30 lines, replaces our custom fast-check code.

## Bigger projects (half-day each)

1. **Heightmap lower-envelope** (#1) — alternative to DBSCAN entirely.
2. **Normal-gated region growing** (#2) — bridge-immune extraction.
3. **Cap-opening + smoothing** (#5 + #6) — proper watertight mesh pipeline.

---

## How to test any improvement

For each improvement, measure the same 10 good runs (runs_1 × 7 + runs_2
trimmed × 3) with the old method and the new method. Compare:

1. **Mean volume** — should stay within ±0.5 mL of current 202.93 mL.
2. **Std across runs** — should decrease (tighter repeatability).
3. **Spread** — should decrease.
4. **Visual inspection** — the extracted cavity should look cleaner in the
   3D viewer (no parasitic blobs, no rim erosion, no micro-holes).

If a technique increases std or shifts the mean by >1 mL, investigate
before adopting. The Delaunay slice-sum integral is already quite robust;
improvements should target the preprocessing (which points go into the
integral) not the integral itself.

Current baseline (10 good runs, ICP on):
  mean   = 202.93 mL
  std    = 0.60 mL
  spread = 1.72 mL (0.85 %)
