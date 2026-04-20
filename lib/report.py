"""Multi-page PDF report from a ``compare`` CSV.

Rendered with matplotlib PdfPages (no extra deps). Each page is a figure:
  1. Title + overview box + key number
  2. Summary stats table (per strategy × icp variant)
  3. Bar chart: measured volume per run, grouped by variant
  4. Per-measurement detail table

Call from the CLI via ``volumen.py report --csv … --out … [--title …]``.
"""
from __future__ import annotations

import csv
from collections import defaultdict
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use("Agg", force=True)  # non-interactive; PDF pages only
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages


@dataclass
class Row:
    run: str
    strategy: str
    icp: str
    volume_mL: float
    merged_pts: int
    cluster_pts: int
    icp_mean_fitness: float
    icp_mean_rmse: float
    status: str
    # QC fields (populated when the CSV was produced by compare on cache
    # schema >= 2). NaN / absent otherwise — handled gracefully below.
    plane_residual_mm: float = float("nan")
    coverage_pct: float = float("nan")
    max_hole_mm2: float = float("nan")
    rim_density_per_mm2: float = float("nan")
    # Section areas keyed by z-level in mm. Empty dict if CSV predates v2.
    section_areas_mm2: dict[float, float] = None  # type: ignore[assignment]


def _parse_float(s: str) -> float:
    if s is None or s == "" or s.strip().lower() in ("nan", "none"):
        return float("nan")
    try:
        return float(s)
    except ValueError:
        return float("nan")


def _parse_int(s: str) -> int:
    try:
        return int(float(s))  # CSV may have "101651.0"
    except (ValueError, TypeError):
        return 0


def load_rows(csv_path: str | Path) -> list[Row]:
    out: list[Row] = []
    with open(csv_path, newline="") as f:
        for raw in csv.DictReader(f):
            # Collect any section_area_zN_mm2 columns that happen to be present.
            sections: dict[float, float] = {}
            for k, v in raw.items():
                if not (k and k.startswith("section_area_z") and k.endswith("_mm2")):
                    continue
                mid = k[len("section_area_z"):-len("_mm2")]
                try:
                    z_val = float(mid)
                except ValueError:
                    continue
                area = _parse_float(v)
                if np.isfinite(area):
                    sections[z_val] = area
            out.append(Row(
                run=raw["run"],
                strategy=raw["strategy"],
                icp=raw["icp"],
                volume_mL=_parse_float(raw.get("volume_mL", "")),
                merged_pts=_parse_int(raw.get("merged_pts", "")),
                cluster_pts=_parse_int(raw.get("cluster_pts", "")),
                icp_mean_fitness=_parse_float(raw.get("icp_mean_fitness", "")),
                icp_mean_rmse=_parse_float(raw.get("icp_mean_rmse", "")),
                status=raw.get("status", ""),
                plane_residual_mm=_parse_float(raw.get("plane_residual_mm", "")),
                coverage_pct=_parse_float(raw.get("coverage_pct", "")),
                max_hole_mm2=_parse_float(raw.get("max_hole_mm2", "")),
                rim_density_per_mm2=_parse_float(raw.get("rim_density_per_mm2", "")),
                section_areas_mm2=sections,
            ))
    return out


def _summarize(rows: list[Row]) -> list[dict]:
    """Group rows by (strategy, icp) and compute stats on the OK ones."""
    groups: dict[tuple[str, str], list[Row]] = defaultdict(list)
    for r in rows:
        groups[(r.strategy, r.icp)].append(r)
    out = []
    for (strategy, icp), grp in sorted(groups.items()):
        ok = [r for r in grp if r.status == "ok" and np.isfinite(r.volume_mL)]
        if not ok:
            out.append(dict(
                strategy=strategy, icp=icp, n_total=len(grp), n_ok=0,
                mean=float("nan"), std=float("nan"),
                mn=float("nan"), mx=float("nan"),
                spread=float("nan"), rel=float("nan"),
                fit=float("nan"), rmse=float("nan"),
            ))
            continue
        vols = np.array([r.volume_mL for r in ok])
        fits = [r.icp_mean_fitness for r in ok if np.isfinite(r.icp_mean_fitness)]
        rmses = [r.icp_mean_rmse for r in ok if np.isfinite(r.icp_mean_rmse)]
        mean = float(vols.mean())
        spread = float(vols.max() - vols.min())
        out.append(dict(
            strategy=strategy, icp=icp,
            n_total=len(grp), n_ok=len(ok),
            mean=mean,
            std=float(vols.std(ddof=1)) if len(vols) > 1 else 0.0,
            mn=float(vols.min()),
            mx=float(vols.max()),
            spread=spread,
            rel=100.0 * spread / mean if mean else 0.0,
            fit=float(np.mean(fits)) if fits else float("nan"),
            rmse=float(np.mean(rmses)) * 1000.0 if rmses else float("nan"),
        ))
    return out


# --------------------------------------------------------------------------- pages


def _variant_label(strategy: str, icp: str) -> str:
    return f"{strategy} ({'ICP' if icp == 'on' else 'no ICP'})"


def _variant_color(strategy: str, icp: str) -> str:
    palette = {
        ("marker", "on"):  "#2e7d32",   # green
        ("marker", "off"): "#66bb6a",   # light green
        ("robot",  "on"):  "#1565c0",   # blue
        ("robot",  "off"): "#64b5f6",   # light blue
    }
    return palette.get((strategy, icp), "#616161")


def _page_title(pdf: PdfPages, title: str, csv_path: Path, rows: list[Row], stats: list[dict]) -> None:
    fig = plt.figure(figsize=(8.3, 11.7))  # A4
    fig.suptitle(title, fontsize=18, fontweight="bold", y=0.94)

    runs = sorted({r.run for r in rows})
    variants = sorted({(r.strategy, r.icp) for r in rows})
    gen_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

    # Key number: recommended "best" variant = the one with lowest relative spread
    ok_stats = [s for s in stats if s["n_ok"] > 0 and np.isfinite(s["mean"])]
    best = min(ok_stats, key=lambda s: s["rel"]) if ok_stats else None

    overview_lines = [
        f"Source CSV     : {csv_path.name}",
        f"Generated      : {gen_time}",
        f"Runs           : {', '.join(runs)}   (N = {len(runs)})",
        f"Variants       : {', '.join(_variant_label(s, i) for s, i in variants)}",
        f"Measurements   : {len(rows)}   ({sum(1 for r in rows if r.status == 'ok')} ok)",
    ]

    ax_over = fig.add_axes([0.08, 0.65, 0.84, 0.22])
    ax_over.axis("off")
    ax_over.text(
        0.0, 1.0,
        "Overview",
        fontsize=13, fontweight="bold", va="top",
    )
    ax_over.text(
        0.0, 0.85,
        "\n".join(overview_lines),
        fontsize=10, va="top", family="monospace",
    )

    if best is not None:
        hero_text = (
            f"Best repeatability\n"
            f"{_variant_label(best['strategy'], best['icp'])}\n\n"
            f"{best['mean']:.4f} mL\n"
            f"± {best['std']:.4f} mL  (1σ)\n"
            f"spread {best['spread']:.4f} mL  ({best['rel']:.3f} %)\n"
            f"N = {best['n_ok']}"
        )
        ax_hero = fig.add_axes([0.12, 0.30, 0.76, 0.28])
        ax_hero.axis("off")
        color = _variant_color(best["strategy"], best["icp"])
        ax_hero.add_patch(plt.Rectangle(
            (0, 0), 1, 1, transform=ax_hero.transAxes,
            facecolor=color, alpha=0.12, edgecolor=color, linewidth=2,
        ))
        ax_hero.text(
            0.5, 0.5, hero_text,
            ha="center", va="center",
            fontsize=13, fontweight="bold",
            color="#202020",
        )

    fig.text(
        0.5, 0.08,
        "Generated by volumen • see README.md for pipeline details",
        ha="center", fontsize=8, color="#777",
    )

    pdf.savefig(fig, bbox_inches="tight")
    plt.close(fig)


def _page_summary_table(pdf: PdfPages, stats: list[dict]) -> None:
    fig = plt.figure(figsize=(11.7, 8.3))  # A4 landscape
    fig.suptitle("Summary statistics (per variant)", fontsize=14, fontweight="bold", y=0.96)

    if not stats:
        fig.text(0.5, 0.5, "no data", ha="center", va="center", fontsize=14)
        pdf.savefig(fig); plt.close(fig); return

    columns = [
        "strategy", "icp", "N ok",
        "mean (mL)", "std (mL)", "min (mL)", "max (mL)",
        "spread (mL)", "rel %",
        "ICP fitness", "ICP rmse (mm)",
    ]
    cell_data = []
    row_colors = []
    for s in stats:
        cell_data.append([
            s["strategy"],
            s["icp"],
            f"{s['n_ok']}",
            f"{s['mean']:.4f}"   if np.isfinite(s["mean"])   else "—",
            f"{s['std']:.4f}"    if np.isfinite(s["std"])    else "—",
            f"{s['mn']:.4f}"     if np.isfinite(s["mn"])     else "—",
            f"{s['mx']:.4f}"     if np.isfinite(s["mx"])     else "—",
            f"{s['spread']:.4f}" if np.isfinite(s["spread"]) else "—",
            f"{s['rel']:.3f}"    if np.isfinite(s["rel"])    else "—",
            f"{s['fit']:.3f}"    if np.isfinite(s["fit"])    else "—",
            f"{s['rmse']:.3f}"   if np.isfinite(s["rmse"])   else "—",
        ])
        c = _variant_color(s["strategy"], s["icp"])
        row_colors.append([_lighten(c, 0.85)] * len(columns))

    ax = fig.add_axes([0.05, 0.15, 0.9, 0.7])
    ax.axis("off")
    tbl = ax.table(
        cellText=cell_data,
        colLabels=columns,
        cellColours=row_colors,
        cellLoc="center",
        colLoc="center",
        loc="center",
    )
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(10)
    tbl.scale(1, 1.6)
    # Bold header
    for j in range(len(columns)):
        cell = tbl[0, j]
        cell.set_text_props(fontweight="bold", color="white")
        cell.set_facecolor("#424242")

    fig.text(
        0.5, 0.07,
        "Lower  rel %  → better run-to-run repeatability.",
        ha="center", fontsize=9, color="#555",
    )

    pdf.savefig(fig, bbox_inches="tight")
    plt.close(fig)


def _page_bar_chart(pdf: PdfPages, rows: list[Row]) -> None:
    fig = plt.figure(figsize=(11.7, 8.3))  # A4 landscape
    fig.suptitle("Volume per run, grouped by variant", fontsize=14, fontweight="bold", y=0.96)

    runs = sorted({r.run for r in rows})
    variants = sorted({(r.strategy, r.icp) for r in rows})

    if not runs or not variants:
        fig.text(0.5, 0.5, "no data", ha="center", va="center", fontsize=14)
        pdf.savefig(fig); plt.close(fig); return

    ax = fig.add_axes([0.1, 0.18, 0.8, 0.68])

    n_variants = len(variants)
    bar_width = 0.8 / n_variants
    x_base = np.arange(len(runs))
    legend_handles = []

    # Lookup row by (run, strategy, icp)
    lookup: dict[tuple[str, str, str], Row] = {(r.run, r.strategy, r.icp): r for r in rows}

    # Use all volumes to pick a reasonable y-axis range (tight but with padding)
    all_vols = [r.volume_mL for r in rows if r.status == "ok" and np.isfinite(r.volume_mL)]
    if all_vols:
        vmin, vmax = min(all_vols), max(all_vols)
        y_pad = max((vmax - vmin) * 0.15, 0.1)
        y_lo = vmin - y_pad
        y_hi = vmax + y_pad
        ax.set_ylim(y_lo, y_hi)

    for i, (strategy, icp) in enumerate(variants):
        color = _variant_color(strategy, icp)
        values = []
        for run in runs:
            r = lookup.get((run, strategy, icp))
            values.append(r.volume_mL if r and np.isfinite(r.volume_mL) else np.nan)
        xs = x_base + (i - (n_variants - 1) / 2) * bar_width
        bars = ax.bar(
            xs, values, bar_width,
            color=color, edgecolor="#222", linewidth=0.8,
            label=_variant_label(strategy, icp),
        )
        # Value labels
        for x, v in zip(xs, values):
            if np.isfinite(v):
                ax.text(
                    x, v, f"{v:.2f}",
                    ha="center", va="bottom",
                    fontsize=8, color="#222",
                )
        legend_handles.append(bars)

    ax.set_xticks(x_base)
    ax.set_xticklabels(runs, fontsize=11)
    ax.set_ylabel("Volume (mL)", fontsize=11)
    ax.grid(axis="y", linestyle="--", alpha=0.4)
    ax.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, -0.18),
        ncol=min(len(variants), 4),
        fontsize=10,
        frameon=False,
    )

    pdf.savefig(fig, bbox_inches="tight")
    plt.close(fig)


def _page_diff_matrix(pdf: PdfPages, rows: list[Row]) -> None:
    """Per-strategy pairwise |Δ volume| matrix as a heatmap with values."""
    from collections import defaultdict
    from .matrix import build_matrices

    # Group by (strategy, icp); render one matrix page per group with ≥2 ok rows.
    groups: dict[tuple[str, str], list[Row]] = defaultdict(list)
    for r in rows:
        if r.status == "ok" and np.isfinite(r.volume_mL):
            groups[(r.strategy, r.icp)].append(r)

    for (strategy, icp), grp in sorted(groups.items()):
        if len(grp) < 2:
            continue

        def sort_key(r: Row) -> tuple[int, str]:
            stem = r.run.lstrip("run")
            try:
                return (int(stem), r.run)
            except ValueError:
                return (10**9, r.run)

        grp.sort(key=sort_key)
        names = [r.run for r in grp]
        vols = np.array([r.volume_mL for r in grp])
        mats = build_matrices(vols)

        fig = plt.figure(figsize=(11.7, 8.3))
        fig.suptitle(
            f"Pairwise |Δ volume| matrix — {_variant_label(strategy, icp)}",
            fontsize=14, fontweight="bold", y=0.96,
        )

        ax = fig.add_axes([0.16, 0.22, 0.54, 0.66])
        cmap = plt.get_cmap("Reds")
        im = ax.imshow(mats["absolute"], cmap=cmap, aspect="equal")
        ax.set_xticks(range(len(names)))
        ax.set_yticks(range(len(names)))
        ax.set_xticklabels(names, rotation=45, ha="right")
        ax.set_yticklabels(names)
        # Annotate each cell with its absolute diff (mL) + relative % underneath
        vmax = float(mats["absolute"].max()) or 1.0
        for i in range(len(names)):
            for j in range(len(names)):
                v = mats["absolute"][i, j]
                rel = mats["relative"][i, j]
                text_color = "white" if v / vmax > 0.55 else "#111"
                ax.text(
                    j, i,
                    f"{v:.3f}\n{rel:.2f}%",
                    ha="center", va="center",
                    fontsize=8, color=text_color,
                )
        cbar = fig.colorbar(im, ax=ax, shrink=0.75, label="|Δ volume| (mL)")

        # Side panel: volumes + stats
        stats_ax = fig.add_axes([0.74, 0.22, 0.22, 0.66])
        stats_ax.axis("off")
        stats_ax.text(0, 1.0, "Volumes", fontsize=11, fontweight="bold", va="top")
        vol_lines = [f"  {n:<6}  {v:.4f} mL" for n, v in zip(names, vols)]
        stats_ax.text(0, 0.95, "\n".join(vol_lines),
                      fontsize=9, family="monospace", va="top")

        i_up, j_up = np.triu_indices(len(vols), 1)
        off = mats["absolute"][i_up, j_up]
        mean_vol = float(vols.mean())
        stats_lines = [
            f"pairs        : {len(off)}",
            f"mean |Δ|     : {off.mean():.4f} mL",
            f"          rel: {100*off.mean()/mean_vol:.3f} %",
            f"max  |Δ|     : {off.max():.4f} mL",
            f"          rel: {100*off.max()/mean_vol:.3f} %",
            f"min  |Δ|     : {off.min():.4f} mL",
            f"          rel: {100*off.min()/mean_vol:.3f} %",
            "",
            f"mean vol     : {vols.mean():.4f} mL",
            f"std          : {vols.std(ddof=1):.4f} mL",
            f"spread       : {vols.max()-vols.min():.4f} mL",
        ]
        stats_ax.text(
            0, 0.35,
            "Statistics",
            fontsize=11, fontweight="bold", va="top",
        )
        stats_ax.text(
            0, 0.30,
            "\n".join(stats_lines),
            fontsize=9, family="monospace", va="top",
        )

        fig.text(
            0.5, 0.08,
            "Cell value = |row vol − col vol| (mL), second line = relative %",
            ha="center", fontsize=9, color="#555",
        )

        pdf.savefig(fig, bbox_inches="tight")
        plt.close(fig)


def _page_detail_table(pdf: PdfPages, rows: list[Row]) -> None:
    fig = plt.figure(figsize=(11.7, 8.3))
    fig.suptitle("Per-measurement details", fontsize=14, fontweight="bold", y=0.96)

    if not rows:
        fig.text(0.5, 0.5, "no data", ha="center", va="center", fontsize=14)
        pdf.savefig(fig); plt.close(fig); return

    columns = [
        "run", "strategy", "icp",
        "volume (mL)", "cluster pts",
        "fitness", "rmse (mm)",
        "plane res (mm)", "coverage %", "max hole (mm²)",
        "status",
    ]
    cell_data = []
    row_colors = []
    for r in sorted(rows, key=lambda x: (x.run, x.strategy, x.icp)):
        cell_data.append([
            r.run,
            r.strategy,
            r.icp,
            f"{r.volume_mL:.4f}" if np.isfinite(r.volume_mL) else "—",
            f"{r.cluster_pts:,}",
            f"{r.icp_mean_fitness:.3f}" if np.isfinite(r.icp_mean_fitness) else "—",
            f"{r.icp_mean_rmse*1000:.3f}" if np.isfinite(r.icp_mean_rmse) else "—",
            f"{r.plane_residual_mm:.3f}" if np.isfinite(r.plane_residual_mm) else "—",
            f"{r.coverage_pct:.1f}" if np.isfinite(r.coverage_pct) else "—",
            f"{r.max_hole_mm2:.2f}" if np.isfinite(r.max_hole_mm2) else "—",
            r.status,
        ])
        c = _variant_color(r.strategy, r.icp)
        row_colors.append([_lighten(c, 0.90)] * len(columns))

    ax = fig.add_axes([0.04, 0.10, 0.92, 0.78])
    ax.axis("off")
    tbl = ax.table(
        cellText=cell_data,
        colLabels=columns,
        cellColours=row_colors,
        cellLoc="center",
        colLoc="center",
        loc="center",
    )
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(9)
    tbl.scale(1, 1.3)
    for j in range(len(columns)):
        cell = tbl[0, j]
        cell.set_text_props(fontweight="bold", color="white")
        cell.set_facecolor("#424242")

    pdf.savefig(fig, bbox_inches="tight")
    plt.close(fig)


def _page_section_profile(pdf: PdfPages, rows: list[Row]) -> None:
    """One line per run: cavity cross-section area vs depth.

    A stable, superimposable bundle of lines = repeatability. A fan-out at
    a specific depth flags where run-to-run Z noise lives. If all rows'
    section_areas_mm2 are empty (pre-v2 CSV), skip silently.
    """
    # Pool all z-levels seen across rows; skip if none.
    all_z: set[float] = set()
    for r in rows:
        if r.section_areas_mm2:
            all_z.update(r.section_areas_mm2.keys())
    if not all_z:
        return

    fig = plt.figure(figsize=(11.7, 8.3))
    fig.suptitle(
        "Cavity cross-section area vs depth  (per run)",
        fontsize=14, fontweight="bold", y=0.96,
    )

    ax = fig.add_axes([0.10, 0.18, 0.62, 0.68])

    z_sorted = sorted(all_z)  # shallow → deep on x-axis
    # Group by variant so colours stay consistent with the bar chart.
    variants = sorted({(r.strategy, r.icp) for r in rows})

    for (strategy, icp) in variants:
        color = _variant_color(strategy, icp)
        variant_rows = [
            r for r in rows
            if r.strategy == strategy and r.icp == icp
            and r.status == "ok" and r.section_areas_mm2
        ]
        if not variant_rows:
            continue
        # sort by numeric run index for a tidy legend
        def _sk(r: Row) -> tuple[int, str]:
            stem = r.run.lstrip("run")
            try:
                return (int(stem), r.run)
            except ValueError:
                return (10**9, r.run)

        variant_rows.sort(key=_sk)
        for r in variant_rows:
            ys = [r.section_areas_mm2.get(z, np.nan) for z in z_sorted]
            # convert mm² -> cm² for readability
            ys_cm2 = [y / 100.0 if np.isfinite(y) else np.nan for y in ys]
            ax.plot(
                z_sorted, ys_cm2,
                marker="o", markersize=3, linewidth=0.9,
                color=color, alpha=0.75,
                label=f"{r.run} ({_variant_label(strategy, icp)})",
            )

    ax.set_xlabel("z (mm, negative = below picked plane)", fontsize=11)
    ax.set_ylabel("cavity cross-section area (cm²)", fontsize=11)
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.invert_xaxis()  # shallow on the left

    # Compact per-level stats on the right
    stats_ax = fig.add_axes([0.74, 0.18, 0.22, 0.68])
    stats_ax.axis("off")
    stats_ax.text(0, 1.0, "Per-level spread", fontsize=11, fontweight="bold", va="top")
    lines: list[str] = []
    for z in z_sorted:
        vals_m = [r.section_areas_mm2.get(z) for r in rows
                  if r.status == "ok" and r.section_areas_mm2 and z in r.section_areas_mm2]
        vals = np.array([v for v in vals_m if v is not None and np.isfinite(v)])
        if vals.size < 2:
            continue
        spread = float(vals.max() - vals.min()) / 100.0
        mean = float(vals.mean()) / 100.0
        rel = 100.0 * spread / mean if mean else 0.0
        lines.append(f"  z={z:+6.1f}  Δ={spread:6.3f} cm²  ({rel:5.2f}%)")
    stats_ax.text(
        0, 0.94, "\n".join(lines) if lines else "(not enough rows)",
        fontsize=9, family="monospace", va="top",
    )

    # Legend beneath plot
    ax.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, -0.22),
        ncol=4,
        fontsize=7,
        frameon=False,
    )

    pdf.savefig(fig, bbox_inches="tight")
    plt.close(fig)


# --------------------------------------------------------------------------- utils


def _lighten(hex_color: str, factor: float = 0.85) -> tuple[float, float, float]:
    """Return an RGB tuple lightened toward white."""
    from matplotlib.colors import to_rgb
    r, g, b = to_rgb(hex_color)
    return (r + (1 - r) * factor, g + (1 - g) * factor, b + (1 - b) * factor)


# --------------------------------------------------------------------------- entry


def generate_report(
    csv_path: str | Path,
    out_pdf: str | Path,
    title: str | None = None,
) -> None:
    csv_path = Path(csv_path)
    out_pdf = Path(out_pdf)
    out_pdf.parent.mkdir(parents=True, exist_ok=True)

    rows = load_rows(csv_path)
    stats = _summarize(rows)

    if title is None:
        title = f"volumen — results from {csv_path.stem}"

    with PdfPages(out_pdf) as pdf:
        _page_title(pdf, title, csv_path, rows, stats)
        _page_summary_table(pdf, stats)
        _page_bar_chart(pdf, rows)
        _page_diff_matrix(pdf, rows)
        _page_section_profile(pdf, rows)
        _page_detail_table(pdf, rows)

        # PDF metadata
        d = pdf.infodict()
        d["Title"] = title
        d["Author"] = "volumen"
        d["Subject"] = "Mould cavity volume measurement report"
        d["Keywords"] = "volume, point cloud, mould, ICP, DBSCAN"
        d["CreationDate"] = datetime.now()
        d["ModDate"] = datetime.now()

    print(f"Wrote {len(rows)} rows, {len(stats)} variant(s) → {out_pdf}")
