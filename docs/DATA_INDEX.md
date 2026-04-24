# Data index — 20260414_sve

> **Note for external users**: the scan dataset described here is not
> redistributed with this repository. It lives outside the repo at
> `../20260414_sve/` and is available to the original authors for
> development and validation. Paths in this document describe the
> internal dataset layout for reproducibility of the reported numbers.
> To use the pipeline on your own scans, bring your own `mark_scN.ply`
> files and run `volumen setup` to produce a matching config. See the
> main [README](../README.md) for the public-facing workflow.

All scan data lives under `../20260414_sve/` relative to the volumen project
root. Each `runs_N/` folder is one measurement **session** (same physical
setup: plate, workpiece, robot program). Each `runM/` inside a session is one
complete 10-scan capture of the mould.

## Physical setup (shared across all sessions)

- **Workpiece**: cylindrical glass-mould half (same mould for all sessions)
- **Scanner**: Photoneo, mounted on ABB robot, 10 scan positions (`aascan01..10`)
- **Calibration plate**: marker plate visible in all scans → `mark_scN.ply` in
  marker-plate coordinate frame
- **Robot poses**: `pozicije.txt` (RAPID robtargets) — same program for all

---

## Sessions

### runs_1 — first dataset (2 days, plate stationary between days)

| Subfolder | Day | Valid | Config | Notes |
|---|---|---|---|---|
| run1 | 1 | yes | `mould1.yaml` | |
| ~~run2~~ | 1 | **deleted** | — | corrupt: marker frame offset ~50 cm in z |
| run3 | 1 | yes | `mould1.yaml` | |
| run4 | 1 | yes | `mould1.yaml` | |
| run5 | 2 | yes | `mould1.yaml` | slight day-2 scanner-state drift |
| run6 | 2 | yes | `mould1.yaml` | |
| run7 | 2 | yes | `mould1.yaml` | |
| run8 | 2 | yes | `mould1.yaml` | |

**Config**: `configs/mould1.yaml` — calibrated on `runs_1/run1`.

Day 1 (run1/3/4) and Day 2 (run5-8) show a small systematic offset
(~0.5–1.5 mL) due to scanner marker-detection drift between days. Both
days are usable with the same config; the offset is within the pipeline's
ICP correction range but shows up as wider spread in comparison.

**Measured volumes (ICP on):** mean 202.87 mL, std 0.66 mL, spread 1.72 mL
(0.85 %) across 7 runs.

---

### runs_2 — second dataset (single day, single setup)

| Subfolder | Valid | Config | Notes |
|---|---|---|---|
| run1 | **outlier** | `mould1_runs_2.yaml` | warm-up outlier (200.11 mL vs ~203 mL) |
| run2 | yes | `mould1_runs_2.yaml` | |
| run3 | yes | `mould1_runs_2.yaml` | |
| run4 | yes | `mould1_runs_2.yaml` | |

**Config**: `configs/mould1_runs_2.yaml` — calibrated on `runs_2/run1`, seeded
from `mould1.yaml`.

First-run warm-up outlier confirmed (same pattern as runs_1/run2). Trimmed
mean (run2–4): 203.07 mL, std 0.50 mL, spread 0.99 mL (0.49 %).

Cross-session with runs_1: trimmed means agree to **+0.19 mL (+0.095 %)**.

---

### runs_3 — third dataset (different day, 1 run only)

| Subfolder | Valid | Config | Notes |
|---|---|---|---|
| run1 | yes | **needs setup** | single measurement, no repeatability data |

**Config**: none yet. Run `setup --from configs/mould1_runs_2.yaml` to create
`configs/mould1_runs_3.yaml`.

---

### runs_4 — fourth dataset (different day, 1 run only)

| Subfolder | Valid | Config | Notes |
|---|---|---|---|
| run1 | yes | **needs setup** | single measurement, no repeatability data |

**Config**: none yet. Same approach as runs_3.

---

### runs_5 — latest dataset (10 runs, single setup)

| Subfolder | Valid | Config | Notes |
|---|---|---|---|
| run1 | yes | `mould1_runs_5.yaml` | |
| run2 | yes | `mould1_runs_5.yaml` | |
| run3 | yes | `mould1_runs_5.yaml` | |
| run4 | yes | `mould1_runs_5.yaml` | |
| run5 | yes | `mould1_runs_5.yaml` | |
| run6 | yes | `mould1_runs_5.yaml` | config was calibrated on this run |
| run7 | yes | `mould1_runs_5.yaml` | |
| run8 | yes | `mould1_runs_5.yaml` | |
| run9 | yes | `mould1_runs_5.yaml` | |
| run10 | yes | `mould1_runs_5.yaml` | |

**Config**: `configs/mould1_runs_5.yaml` — calibrated on `runs_5/run6`, seeded
from `mould1_runs_2.yaml`.

10 runs — largest repeatability dataset. Single measurement on run6 gave
201.83 mL (consistent with other sessions at ~202–203 mL).

**TODO**: run `compare` across all 10 to get the full repeatability stats.

---

### runs_6_paper — same setup as runs_5, one paper inside the mould

| Subfolder | Valid | Config | Notes |
|---|---|---|---|
| run1 | yes | `mould1_runs_5.yaml` | 1 small paper stuck inside cavity |
| run2 | yes | `mould1_runs_5.yaml` | |
| run3 | yes | `mould1_runs_5.yaml` | |

**Config**: use `configs/mould1_runs_5.yaml` (same physical setup — plate,
robot, workpiece position unchanged; only the cavity interior changed).

**Purpose**: measure volume with a known-thickness obstruction. The volume
should **decrease** by the paper's displaced volume. Comparing to runs_5
baseline gives the sensitivity of the measurement to small cavity changes.

---

### runs_7_doublepaper — same setup as runs_5, two papers inside

| Subfolder | Valid | Config | Notes |
|---|---|---|---|
| run1 | yes | `grid_fusion_r5.yaml` | 2 small papers stuck inside cavity |
| run2 | yes | `grid_fusion_r5.yaml` | |
| run3 | yes | `grid_fusion_r5.yaml` | |

**Config**: use `configs/grid_fusion_r5.yaml` (same setup as runs_5).

**Purpose**: double-thickness obstruction. Volume should decrease by ~2× the
single-paper drop. Cross-check linearity of the measurement.

---

### runs_8_vertical_cam — vertical-camera session, mixed scan counts + papers

New day, same mould, camera re-mounted in **vertical orientation**. Files
are `mark_sc{1..N}.ply` (some folders were originally named `sken*.ply`
and renamed to match the pipeline convention). 11 runs total; 8-scan,
10-scan, 18-scan, 24-scan variants all exist here.

| Subfolder | Scans | Condition | Notes |
|---|---:|---|---|
| run_1 | 24 | empty | dense baseline |
| run_2 | 24 | empty | |
| run_3 | 24 | empty | |
| run_4 | 18 | empty | partial sweep |
| run_5 | 8 | empty | sparse baseline #1 |
| run_6 | 8 | empty | sparse baseline #2 |
| run_7_1paper | 8 | **1 paper** | same paper as runs_6_paper |
| run_8_1paper | 8 | **1 paper** | |
| run_9_2papers | 8 | **2 papers** | originally "unknown"; identified via Δ=−0.92 mL vs 8-scan empty |
| run_10_2papers | 10 | **2 papers** | 10-scan sweep |
| run_11_1paper | 10 | **1 paper** | 10-scan sweep |

**Config**: `configs/run8_config.yaml` — calibrated on `runs_8_vertical_cam/run_1`.

**Known behaviour**:
- 8-scan / 10-scan captures measure **~4 mL lower** than 24-scan captures
  of the SAME physical cavity. Coverage limitation on the upper lateral
  walls — documented thoroughly in `docs/volumen_final_report.pdf`.
- Within-scan-count comparisons are reliable (std ≤ 0.4 mL); paper
  insertion against the 8-scan empty baseline detects 1 paper
  (−0.5 mL) and 2 papers (−0.9 mL) clearly.

---

## Config files

| File | Calibrated on | Used for |
|---|---|---|
| `configs/mould1.yaml` | `runs_1/run1` | runs_1 (all 7 runs) — legacy |
| `configs/mould1_runs_2.yaml` | `runs_2/run1` | runs_2 (all 4 runs) — legacy |
| `configs/grid_fusion_r5.yaml` | `runs_5/run6` | runs_5, runs_6_paper, runs_7_doublepaper |
| `configs/run8_config.yaml` | `runs_8_vertical_cam/run_1` | runs_8 (all 11 runs) |

**Missing configs** (create via `setup --from <nearest> --out <new>`):
- `configs/mould1_runs_3.yaml` — for runs_3
- `configs/mould1_runs_4.yaml` — for runs_4

**Reference PLY** (used by the reference_filter step in both production configs):

- `configs/ref_cavity_r5_run1.ply` — 89,101 pts, z ∈ [−31.17, −0.90] mm,
  extracted from `runs_5/run1`'s cleaned cavity.

> The reference PLY is **not shipped in the public repository** (the file
> captures a specific 3D mould geometry). When cloning from GitHub,
> `configs/ref_cavity_r5_run1.ply` will be missing. The pipeline handles
> this gracefully: `reference_filter` prints a "PLY not found — filter
> disabled" warning and continues without the reference-shape prior.
>
> To regenerate the reference for your mould, run `measure` on a clean,
> high-scan-count capture with `--save-reference`:
>
> ```bash
> uv run python volumen.py measure \
>     --run ../my_dataset/run1 \
>     --config configs/my_config.yaml \
>     --save-reference configs/my_reference.ply
> ```
>
> Then point `reference_filter_ply` in the YAML at the new file.

---

## Quick reference: compare commands

```bash
# runs_1 (7 runs)
uv run python volumen.py compare --runs ../20260414_sve/runs_1/run{1,3,4,5,6,7,8} --config-marker configs/mould1.yaml --icp on

# runs_2 (4 runs)
uv run python volumen.py compare --runs ../20260414_sve/runs_2/run{1,2,3,4} --config-marker configs/mould1_runs_2.yaml --icp on

# runs_5 (10 runs)
uv run python volumen.py compare --runs ../20260414_sve/runs_5/run{1,2,3,4,5,6,7,8,9,10} --config-marker configs/grid_fusion_r5.yaml --icp off

# runs_6_paper (3 runs, same config as runs_5)
uv run python volumen.py compare --runs ../20260414_sve/runs_6_paper/run{1,2,3} --config-marker configs/grid_fusion_r5.yaml --icp off

# runs_7_doublepaper (3 runs, same config as runs_5)
uv run python volumen.py compare --runs ../20260414_sve/runs_7_doublepaper/run{1,2,3} --config-marker configs/grid_fusion_r5.yaml --icp off

# runs_8_vertical_cam — WATCH OUT: different scan counts, mix only WITHIN a scan count
uv run python volumen.py compare --runs ../20260414_sve/runs_8_vertical_cam/run_{1,2,3,4} --config-marker configs/run8_config.yaml --icp off            # 24/18-scan empty
uv run python volumen.py compare --runs ../20260414_sve/runs_8_vertical_cam/run_{5,6} ../20260414_sve/runs_8_vertical_cam/run_{7_1paper,8_1paper,9_2papers} --config-marker configs/run8_config.yaml --icp off   # 8-scan variants
```

---

## Measurement log (volumes measured so far)

Older measurements (pre-reference-filter / pre-MAD-tuning):

| Session | Config | N valid | Mean (mL) | Std (mL) | Spread | Notes |
|---|---|---|---|---|---|---|
| runs_1 | mould1 | 7 | 202.87 | 0.66 | 1.72 (0.85 %) | day 1+2 combined |
| runs_2 (trim) | runs_2 | 3 | 203.07 | 0.50 | 0.99 (0.49 %) | run1 outlier excluded |

---

Latest measurements (**`mad_k = 3.0`**, reference filter + DBSCAN + MAD + Delaunay, 2026-04-21):

| Session | Config | N | Mean (mL) | Std (mL) | Spread | Notes |
|---|---|---:|---:|---:|---:|---|
| runs_5 | grid_fusion_r5 | 10 | 209.937 | 0.116 | 0.418 | 24-scan empty baseline |
| runs_6_paper | grid_fusion_r5 | 3 | 209.531 | 0.143 | 0.350 | 1 paper — Δ = −0.406 mL, Cohen d = 3.11 |
| runs_7_doublepaper | grid_fusion_r5 | 3 | 209.094 | 0.036 | 0.085 | 2 papers — Δ = −0.843 mL, Cohen d = 9.83 |
| runs_8 24-scan empty | run8_config | 3 | 210.77 | 0.40 | 0.97 | run_1 / run_2 / run_3 |
| runs_8 18-scan empty | run8_config | 1 | 211.21 | — | — | run_4 |
| runs_8 8-scan empty | run8_config | 2 | 206.89 | 0.11 | 0.22 | run_5 / run_6 — ~4 mL lower than 24-scan |
| runs_8 8-scan 1 paper | run8_config | 2 | 206.31 | 0.14 | 0.27 | run_7 / run_8 |
| runs_8 8-scan 2 papers | run8_config | 1 | 205.97 | — | — | run_9 |
| runs_8 10-scan 1 paper | run8_config | 1 | 206.09 | — | — | run_11 |
| runs_8 10-scan 2 papers | run8_config | 1 | 205.99 | — | — | run_10 |

Machine-readable dump: `results/all_runs_20260421.csv` (27 rows × 10 columns).
Full report with charts and conclusions: `docs/volumen_final_report.pdf`.
