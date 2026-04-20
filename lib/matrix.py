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
    metric: str = "volume",
) -> tuple[list[str], np.ndarray, str]:
    """Read a compare CSV, filter optionally by strategy+icp, return (names, values, unit).

    Runs are sorted by their trailing integer (`run1`, `run3`, `run10`).

    ``metric`` selects the column:
        "volume"         → ``volume_mL`` (unit "mL", default — original behaviour)
        "section-<Z>"    → section-area column at z=<Z> mm, e.g. ``section-−5`` or
                           ``section--5`` for z=−5 mm (unit "mm²")
    """
    rows = list(csv.DictReader(open(csv_path)))
    rows = [r for r in rows if r.get("status") == "ok"]
    if strategy is not None:
        rows = [r for r in rows if r.get("strategy") == strategy]
    if icp is not None:
        rows = [r for r in rows if r.get("icp") == icp]
    if not rows:
        return [], np.zeros(0), ""

    def sort_key(r: dict) -> tuple[int, str]:
        stem = r["run"].lstrip("run")
        try:
            return (int(stem), r["run"])
        except ValueError:
            return (10**9, r["run"])

    rows.sort(key=sort_key)
    names = [r["run"] for r in rows]

    if metric == "volume":
        vols = np.array([float(r["volume_mL"]) for r in rows])
        return names, vols, "mL"

    if metric.startswith("section"):
        # Strip the "section" prefix plus exactly one separator (- or _),
        # then parse the remainder as a signed float. "section--5" → "-5",
        # "section_-5" → "-5", "section_5" → "5", "section−5" (unicode
        # minus) → "−5" → "-5".
        rest = metric[len("section"):]
        if rest[:1] in ("-", "_"):
            rest = rest[1:]
        rest = rest.replace("−", "-")  # unicode minus → ASCII
        try:
            z_val = float(rest)
        except ValueError:
            raise ValueError(
                f"Unrecognised metric {metric!r}. Expected 'volume' or "
                f"'section-<z_mm>' e.g. 'section--5' for z=-5 mm"
            )
        # Find the column matching this z. Accept both integer-formatted
        # (e.g. section_area_z-5_mm2) and decimal-formatted headers.
        col_candidates = [
            f"section_area_z{int(z_val):+d}_mm2" if float(z_val).is_integer()
            else f"section_area_z{z_val:+.2f}_mm2",
        ]
        first_row = rows[0]
        col = next((c for c in col_candidates if c in first_row), None)
        if col is None:
            # Fallback: scan for any section_area_zN column whose parsed z matches.
            for c in first_row.keys():
                if c.startswith("section_area_z") and c.endswith("_mm2"):
                    mid = c[len("section_area_z"):-len("_mm2")]
                    try:
                        if float(mid) == z_val:
                            col = c
                            break
                    except ValueError:
                        continue
        if col is None:
            raise ValueError(
                f"CSV has no section column matching z={z_val:+g} mm. "
                f"Re-run `compare` with --recompute so sections are populated."
            )
        vals = np.array([float(r[col]) if r.get(col) not in ("", None) else np.nan for r in rows])
        return names, vals, "mm²"

    raise ValueError(f"Unrecognised metric {metric!r}")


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
    unit: str = "mL",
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
    print(f"  mean |diff|     : {off.mean():.4f} {unit}  ({100*off.mean()/mean:.3f}%)")
    print(f"  max  |diff|     : {off.max():.4f} {unit}  ({100*off.max()/mean:.3f}%)"
          f"  ({names[imax]} vs {names[jmax]})")
    print(f"  min  |diff|     : {off.min():.4f} {unit}  ({100*off.min()/mean:.3f}%)"
          f"  ({names[imin]} vs {names[jmin]})")
    print(f"  all-runs mean   : {vols.mean():.4f} {unit}")
    print(f"  all-runs std    : {vols.std(ddof=1):.4f} {unit}")
    print(f"  all-runs spread : {vols.max()-vols.min():.4f} {unit} "
          f"({100*(vols.max()-vols.min())/mean:.3f}%)")


def run_matrix(
    csv_path: str | Path,
    out_csv: str | Path | None = None,
    strategy: str | None = None,
    icp: str | None = None,
    metric: str = "volume",
) -> None:
    names, vals, unit = load_volumes(csv_path, strategy=strategy, icp=icp, metric=metric)
    if len(names) < 2:
        print("Not enough OK runs to build a matrix (need ≥2).")
        return
    # Drop runs whose value is NaN (e.g. section column missing for some rows)
    finite = np.isfinite(vals)
    if not finite.all():
        dropped = [n for n, ok in zip(names, finite) if not ok]
        print(f"[matrix] dropping {len(dropped)} run(s) with non-finite {metric}: {dropped}")
        names = [n for n, ok in zip(names, finite) if ok]
        vals = vals[finite]
        if len(names) < 2:
            print("Not enough finite rows after filtering.")
            return

    mats = build_matrices(vals)
    label = "volume" if metric == "volume" else metric
    print(f"\n=== VALUES  metric={label}  unit={unit} ===")
    for n, v in zip(names, vals):
        print(f"  {n:>6}:  {v:.4f} {unit}")
    print_matrix(names, mats["signed"],   f"PAIRWISE DIFFERENCE ({unit}, row − col)", "{:>+10.4f}")
    print_matrix(names, mats["absolute"], f"ABSOLUTE DIFFERENCE ({unit})",             "{:>10.4f}")
    print_matrix(names, mats["relative"], "RELATIVE DIFFERENCE (%, 100·|row−col|/row)", "{:>9.3f}%")
    print_off_diagonal_summary(names, vals, mats["absolute"], unit=unit)
    if out_csv is not None:
        save_matrix_csv(names, mats, out_csv)
        print(f"\nWrote matrices → {out_csv}")
