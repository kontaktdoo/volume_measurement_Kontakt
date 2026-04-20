"""Per-run measurement cache.

Each measure writes its result into ``{run_dir}/.volumen_cache/{key}.json``.
The key is deterministically derived from the effective config (everything
that would change the measurement: plane_transform, crop, skip list, ICP and
DBSCAN params, strategy). If any of those change, the key changes, and the
cache falls through automatically.

`compare` calls `load_cached_result` before doing any work, so re-running
the same config over an already-measured run is instant. Use the `recompute`
flag in measure / compare to force a fresh pipeline run.
"""
from __future__ import annotations

import hashlib
import json
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

from .config import CalibConfig


CACHE_DIR_NAME = ".volumen_cache"
# v2 (2026-04-20): payload now carries cavity-QC diagnostics (coverage_pct,
# max_hole_mm2, rim_density_per_mm2, z percentiles), plane-fit residual, and
# cross-section areas. v1 caches are force-recomputed on first access (see
# load_cached_result).
CACHE_SCHEMA_VERSION = 2


def _cfg_signature(cfg: CalibConfig) -> str:
    """Deterministic short hash of the config fields that affect the measurement."""
    d = {
        "strategy": cfg.strategy,
        "scan1_ref_centroid": cfg.scan1_ref_centroid,
        "plane_transform": cfg.plane_transform,
        "crop_min": list(cfg.crop_min),
        "crop_max": list(cfg.crop_max),
        "skip_scans": sorted(cfg.skip_scans),
        "icp": asdict(cfg.icp),
        "dbscan": asdict(cfg.dbscan),
        "volume": asdict(cfg.volume),
    }
    s = json.dumps(d, sort_keys=True, default=float)
    return hashlib.sha256(s.encode()).hexdigest()[:12]


def cache_path(run_dir: str | Path, cfg: CalibConfig) -> Path:
    sig = _cfg_signature(cfg)
    icp_label = "icp-on" if cfg.icp.enabled else "icp-off"
    fname = f"{cfg.strategy}_{icp_label}_{sig}.json"
    return Path(run_dir) / CACHE_DIR_NAME / fname


def load_cached_result(run_dir: str | Path, cfg: CalibConfig) -> dict | None:
    p = cache_path(run_dir, cfg)
    if not p.is_file():
        return None
    try:
        with open(p) as f:
            payload = json.load(f)
    except (json.JSONDecodeError, OSError):
        return None
    # Defensive: drop caches written by an older schema.
    if payload.get("_schema") != CACHE_SCHEMA_VERSION:
        return None
    if payload.get("config_signature") != _cfg_signature(cfg):
        # Shouldn't happen (filename would differ), but guard anyway.
        return None
    return payload


def save_cached_result(
    run_dir: str | Path,
    cfg: CalibConfig,
    result: dict,
    config_path: str | Path | None = None,
) -> Path:
    """Write a measurement result to the run's cache. Returns the cache path."""
    p = cache_path(run_dir, cfg)
    p.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "_schema": CACHE_SCHEMA_VERSION,
        **result,
        "strategy": cfg.strategy,
        "icp": "on" if cfg.icp.enabled else "off",
        "config_path": str(config_path) if config_path else None,
        "config_signature": _cfg_signature(cfg),
        "timestamp": datetime.now().isoformat(timespec="seconds"),
    }
    with open(p, "w") as f:
        json.dump(payload, f, indent=2, default=float)
    return p
