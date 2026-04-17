# Data index — 20260414_sve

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
| run1 | yes | `mould1_runs_5.yaml` | 2 small papers stuck inside cavity |
| run2 | yes | `mould1_runs_5.yaml` | |
| run3 | yes | `mould1_runs_5.yaml` | |

**Config**: use `configs/mould1_runs_5.yaml` (same setup).

**Purpose**: double-thickness obstruction. Volume should decrease by ~2× the
single-paper drop. Cross-check linearity of the measurement.

---

## Config files

| File | Calibrated on | Used for |
|---|---|---|
| `configs/mould1.yaml` | `runs_1/run1` | runs_1 (all 7 runs) |
| `configs/mould1_runs_2.yaml` | `runs_2/run1` | runs_2 (all 4 runs) |
| `configs/mould1_runs_5.yaml` | `runs_5/run6` | runs_5, runs_6_paper, runs_7_doublepaper |

**Missing configs** (create via `setup --from <nearest> --out <new>`):
- `configs/mould1_runs_3.yaml` — for runs_3
- `configs/mould1_runs_4.yaml` — for runs_4

---

## Quick reference: compare commands

```bash
# runs_1 (7 runs)
uv run python volumen.py compare --runs ../20260414_sve/runs_1/run{1,3,4,5,6,7,8} --config-marker configs/mould1.yaml --icp on

# runs_2 (4 runs)
uv run python volumen.py compare --runs ../20260414_sve/runs_2/run{1,2,3,4} --config-marker configs/mould1_runs_2.yaml --icp on

# runs_5 (10 runs)
uv run python volumen.py compare --runs ../20260414_sve/runs_5/run{1,2,3,4,5,6,7,8,9,10} --config-marker configs/mould1_runs_5.yaml --icp on

# runs_6_paper (3 runs, same config as runs_5)
uv run python volumen.py compare --runs ../20260414_sve/runs_6_paper/run{1,2,3} --config-marker configs/mould1_runs_5.yaml --icp on

# runs_7_doublepaper (3 runs, same config as runs_5)
uv run python volumen.py compare --runs ../20260414_sve/runs_7_doublepaper/run{1,2,3} --config-marker configs/mould1_runs_5.yaml --icp on
```

---

## Measurement log (volumes measured so far)

| Session | Config | N valid | Mean (mL) | Std (mL) | Spread | Notes |
|---|---|---|---|---|---|---|
| runs_1 | mould1 | 7 | 202.87 | 0.66 | 1.72 (0.85 %) | day 1+2 combined |
| runs_2 (trim) | runs_2 | 3 | 203.07 | 0.50 | 0.99 (0.49 %) | run1 outlier excluded |
| runs_5 | runs_5 | 1 | 201.83 | — | — | only run6 measured |
| runs_6_paper | runs_5 | 0 | — | — | — | not yet measured |
| runs_7_doublepaper | runs_5 | 0 | — | — | — | not yet measured |
| **all good** | mixed | **10** | **202.93** | **0.60** | **1.72 (0.85 %)** | runs_1 + runs_2 trim |
