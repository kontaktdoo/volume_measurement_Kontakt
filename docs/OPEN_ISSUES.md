# Open issues

## 1. Tight crop gives 10× worse consistency

**Date**: 2026-04-18

**What happened**: created a config (`configs/tight_crop_experiment.yaml`)
with tight crop bounds to remove problematic borders around the cavity.
Paper was confirmed to still be inside the crop region. DBSCAN looked
fine visually.

**Results**:
- Volume ~58 mL (vs ~210 mL with wide config — only 28% of cavity)
- Std = 1.09 mL (vs 0.10 mL with wide config — **10× worse**)
- Paper detection SNR = 0.63 (undetectable, vs 4.8 with wide config)
- 2-paper mean was HIGHER than empty (physically wrong)
- The two extreme runs (run6=60.43, run10=56.61) had nearly identical
  point counts (69,854 vs 69,889) and looked visually identical

**Why it matters**: tight crops should give BETTER consistency (less
boundary noise), but here they give much worse. The 3.82 mL difference
between run6 and run10 on identical-looking clouds means the Z values
themselves vary more on this smaller region — possibly because:
- The tight region captures a steep wall section where small ICP-equivalent
  shifts project into large Z changes (the "aperture problem" on curved
  surfaces)
- Or the heightmap at 0.25mm grid captures sub-millimeter surface
  variations that average out over a larger area but not over a small one
- Or the DBSCAN/MAD pipeline behaves differently on smaller clusters

**Saved config**: `configs/tight_crop_experiment.yaml`

**Working config**: `configs/grid_fusion_r5.yaml` (std=0.10, SNR=4.8)

**To investigate**: compare the Z-value distributions (histograms) of the
two extreme runs on the tight crop — are the Z values actually different,
or is it a heightmap grid artifact? Try the tight crop with a coarser
grid (1mm instead of 0.25mm) to see if the variance drops.
