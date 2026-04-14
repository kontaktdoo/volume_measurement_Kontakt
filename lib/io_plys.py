"""Discover and natural-sort scan PLYs in a run folder."""
from __future__ import annotations

import re
from pathlib import Path


_NUM = re.compile(r"(\d+)")


def _natural_key(path: Path) -> tuple:
    return tuple(int(p) if p.isdigit() else p.lower() for p in _NUM.split(path.stem))


def list_scans(run_dir: str | Path, prefix: str) -> list[Path]:
    run = Path(run_dir)
    if not run.is_dir():
        raise FileNotFoundError(f"Run folder not found: {run}")
    files = sorted(run.glob(f"{prefix}*.ply"), key=_natural_key)
    if not files:
        raise FileNotFoundError(f"No {prefix}*.ply files in {run}")
    return files


def list_marker_scans(run_dir: str | Path) -> list[Path]:
    return list_scans(run_dir, "mark_sc")


def list_camera_scans(run_dir: str | Path) -> list[Path]:
    return list_scans(run_dir, "cam_sc")


def scan_index(path: Path, prefix: str) -> int:
    m = re.search(rf"{re.escape(prefix)}(\d+)", path.stem)
    if not m:
        raise ValueError(f"Cannot parse scan index from {path.name}")
    return int(m.group(1))
