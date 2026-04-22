# Remaining improvement proposals (not yet implemented)

From two expert reviews analyzed 2026-04-17. Saved for future reference.

## 1. Automated RANSAC plane alignment

**Status**: Not implemented. Manual point clicking still used.

**What**: Replace manual shift+click plane picking with automatic RANSAC
plane detection on the flat metal face surrounding the cavity. Restrict
RANSAC to the upper z-percentile region so it fits the flat top, not the
cavity floor.

**Why**: Removes operator dependence. Different operators (or the same
operator re-clicking) get slightly different planes → volume shifts.
RANSAC gives mathematically identical results every time.

**Effort**: ~40 lines. Pattern exists in `PY SKRIPTE MOJE/robot-test1.py`
lines 605-608 using Open3D's `segment_plane()`.

**Priority**: High — last remaining source of human variance.

---

## 2. Fixed cavity mask instead of AABB + DBSCAN

**Status**: Not implemented. Using AABB crop + DBSCAN largest cluster.

**What**: Replace the rectangular crop box + DBSCAN with a fixed polygon/mask
that traces the exact cavity opening shape. Once defined, it never changes.
The measurand becomes cleaner — no DBSCAN eps sensitivity, no "which cluster
is largest" ambiguity.

**Why**: AABB + DBSCAN is indirect. A fixed aperture mask makes the integration
domain explicit and immutable.

**Effort**: ~100 lines. Needs polygon definition UI + point-in-polygon check.

**Priority**: Medium — current AABB + DBSCAN works well (std=0.10 mL).

---

## 4. Per-scan raster fusion (grid fusion)

**Status**: Implemented as `volume_grid_fusion()` in `lib/volume.py` but not
the primary method. Tested: std=0.12 with one config, but without DBSCAN
it had artifact issues.

**What**: Process each scan independently on a fixed XY grid, fuse with
cross-scan median per cell. No ICP, no merge, no DBSCAN.

**Why**: Theoretically cleanest approach — eliminates all merge artifacts.
In practice, the old pipeline with no-ICP + DBSCAN gives better results
(std=0.10 vs 0.12) because DBSCAN isolates the cavity more reliably than
grid-only filtering.

**Priority**: Low — keep as alternative for different mould geometries.

---

## 5. Averaging multiple runs

**Status**: Not implemented as a feature. Users can average manually.

**What**: Measure the same mould twice, report the average. With std=0.10 mL,
averaging two runs gives std ≈ 0.07 mL (√2 improvement).

**Why**: Free precision gain if the measurement process allows it. No code
change needed — just operational practice.

**Effort**: Could add a `--average N` flag to `measure` that runs N times and
reports the mean. ~30 lines.

**Priority**: Low — easy operational change, doesn't need code.

---

## 6. Normal estimation before downsampling

**Status**: Not implemented. Currently estimate normals after 1mm voxel
downsample.

**What**: Estimate normals on full-resolution scans, then downsample (which
averages the normals within each voxel). Gives more accurate normals on
curved surfaces like bottle necks.

**Why**: Better normals → better point-to-plane ICP. But we don't use ICP
anymore, so this is irrelevant for the current pipeline.

**Priority**: None — only matters if ICP is re-enabled.

---

## 7. Local plane residual filtering (alternative to MAD)

**Status**: Not implemented. Using MAD filter.

**What**: Instead of comparing each point's Z to neighbors' median Z, fit a
local plane to each point's neighborhood and measure the residual. More
geometrically correct near steep walls and edges where the surface curves.

**Why**: MAD filter in XY can be too aggressive near steep cavity walls (where
Z varies naturally within the XY neighborhood). Local plane residual
accounts for surface slope.

**Effort**: ~60 lines.

**Priority**: Low — MAD k=2 works well for smooth bottle moulds. Would matter
more for rough/textured surfaces.

---

## 8. Metrology validation (not a code change)

**Status**: Not done.

**What**: Full measurement system validation per metrology standards:
- Same setup repeated (done: std=0.10 mL)
- Remove and re-place mould → measure again
- Different operator → compare
- Different day → compare (done: cross-day agreement ~0.2 mL)
- Control artifact / check standard over time
- SPC (Statistical Process Control) charts

**Why**: Our "volume" is a property of the measurement method, not just the
object. Validation proves the method is trustworthy beyond just
repeatability numbers.

**Priority**: Important for production deployment, not for development.
