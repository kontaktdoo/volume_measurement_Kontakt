"""Pairwise run-vs-run difference matrix.

Given a compare CSV, build three NxN matrices:
  - signed    : (vol_i - vol_j)
  - absolute  : |vol_i - vol_j|
  - relative  : 100 * |vol_i - vol_j| / vol_i  (percent)

Diagonal is always 0. Matrices are printed to stdout and optionally written
to a single CSV with all three as side-by-side blocks.
"""
from __future__ import annotations

import csv
from pathlib import Path

import numpy as np


def load_volumes(
    csv_path: str | Path,
    strategy: str | None = None,
    icp: str | None = None,
) -> tuple[list[str], np.ndarray]:
    """Read a compare CSV, filter optionally by strategy+icp, return (names, vols).

    Runs are sorted by their trailing integer (`run1`, `run3`, `run10`)."""
    rows = list(csv.DictReader(open(csv_path)))
    rows = [r for r in rows if r.get("status") == "ok"]
    if strategy is not None:
        rows = [r for r in rows if r.get("strategy") == strategy]
    if icp is not None:
        rows = [r for r in rows if r.get("icp") == icp]
    if not rows:
        return [], np.zeros(0)

    def sort_key(r: dict) -> tuple[int, str]:
        stem = r["run"].lstrip("run")
        try:
            return (int(stem), r["run"])
        except ValueError:
            return (10**9, r["run"])

    rows.sort(key=sort_key)
    names = [r["run"] for r in rows]
    vols = np.array([float(r["volume_mL"]) for r in rows])
    return names, vols


def build_matrices(vols: np.ndarray) -> dict[str, np.ndarray]:
    n = len(vols)
    signed = np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            signed[i, j] = vols[i] - vols[j]
    absolute = np.abs(signed)
    with np.errstate(divide="ignore", invalid="ignore"):
        relative = 100.0 * absolute / vols.reshape(-1, 1)
    return {"signed": signed, "absolute": absolute, "relative": relative}


def print_matrix(
    names: list[str],
    mat: np.ndarray,
    title: str,
    fmt: str = "{:>+10.4f}",
    unit: str = "",
) -> None:
    print(f"\n=== {title} ===")
    hdr = "        " + "".join(f"{n:>10}" for n in names)
    print(hdr)
    print("-" * len(hdr))
    for i, n in enumerate(names):
        line = f"{n:>6}  " + "".join(fmt.format(mat[i, j]) for j in range(len(names)))
        print(line + (f"  {unit}" if i == 0 and unit else ""))


def save_matrix_csv(
    names: list[str],
    matrices: dict[str, np.ndarray],
    out_path: str | Path,
) -> None:
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        for label, mat in matrices.items():
            w.writerow([f"# {label} (mL or %)"])
            w.writerow([""] + names)
            for i, n in enumerate(names):
                w.writerow([n] + [f"{mat[i, j]:.6f}" for j in range(len(names))])
            w.writerow([])


def print_off_diagonal_summary(
    names: list[str],
    vols: np.ndarray,
    absolute: np.ndarray,
) -> None:
    n = len(vols)
    if n < 2:
        return
    i_up, j_up = np.triu_indices(n, 1)
    off = absolute[i_up, j_up]
    mean = float(vols.mean())
    max_idx = int(np.argmax(off))
    min_idx = int(np.argmin(off))
    imax, jmax = i_up[max_idx], j_up[max_idx]
    imin, jmin = i_up[min_idx], j_up[min_idx]
    print("\n=== OFF-DIAGONAL SUMMARY ===")
    print(f"  pairs           : {len(off)}")
    print(f"  mean |diff|     : {off.mean():.4f} mL  ({100*off.mean()/mean:.3f}%)")
    print(f"  max  |diff|     : {off.max():.4f} mL  ({100*off.max()/mean:.3f}%)"
          f"  ({names[imax]} vs {names[jmax]})")
    print(f"  min  |diff|     : {off.min():.4f} mL  ({100*off.min()/mean:.3f}%)"
          f"  ({names[imin]} vs {names[jmin]})")
    print(f"  all-runs mean   : {vols.mean():.4f} mL")
    print(f"  all-runs std    : {vols.std(ddof=1):.4f} mL")
    print(f"  all-runs spread : {vols.max()-vols.min():.4f} mL "
          f"({100*(vols.max()-vols.min())/mean:.3f}%)")


def run_matrix(
    csv_path: str | Path,
    out_csv: str | Path | None = None,
    strategy: str | None = None,
    icp: str | None = None,
) -> None:
    names, vols = load_volumes(csv_path, strategy=strategy, icp=icp)
    if len(names) < 2:
        print("Not enough OK runs to build a matrix (need ≥2).")
        return
    mats = build_matrices(vols)
    print("\n=== VOLUMES ===")
    for n, v in zip(names, vols):
        print(f"  {n:>6}:  {v:.4f} mL")
    print_matrix(names, mats["signed"],   "PAIRWISE DIFFERENCE (mL, row − col)", "{:>+10.4f}")
    print_matrix(names, mats["absolute"], "ABSOLUTE DIFFERENCE (mL)",             "{:>10.4f}")
    print_matrix(names, mats["relative"], "RELATIVE DIFFERENCE (%, 100·|row−col|/row)", "{:>9.3f}%")
    print_off_diagonal_summary(names, vols, mats["absolute"])
    if out_csv is not None:
        save_matrix_csv(names, mats, out_csv)
        print(f"\nWrote matrices → {out_csv}")
