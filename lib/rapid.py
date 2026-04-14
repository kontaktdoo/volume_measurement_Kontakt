"""Parse ABB RAPID `CONST robtarget` declarations from a text file.

Extracts xyz (mm) and quaternion (WXYZ) from each `CONST robtarget NAME :=
[[x, y, z], [qw, qx, qy, qz], ...]; `  declaration. The file pozicije.txt in
this project is exactly this format.

Conventions used downstream:
- ABB gives quaternions as [qw, qx, qy, qz]. scipy expects [qx, qy, qz, qw].
  The conversion happens at the call site (see lib/merge_robot.py).
- Positions are in millimeters. We keep them in mm here; conversion to
  meters happens at the call site too.
"""
from __future__ import annotations

import re
from pathlib import Path

import numpy as np


_ROBTARGET_RE = re.compile(
    r"CONST\s+robtarget\s+(\w+)\s*:=\s*"  # name
    r"\[\s*\[\s*([^\]]+?)\s*\]\s*,\s*"     # xyz
    r"\[\s*([^\]]+?)\s*\]",                # quat
    re.IGNORECASE,
)


def parse_robtargets(path: str | Path) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Return ``{name: (xyz_mm, quat_wxyz)}`` for every robtarget in the file."""
    text = Path(path).read_text()
    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for m in _ROBTARGET_RE.finditer(text):
        name = m.group(1)
        xyz = np.array([float(x.strip()) for x in m.group(2).split(",")])
        quat = np.array([float(x.strip()) for x in m.group(3).split(",")])
        if xyz.shape != (3,):
            raise ValueError(f"robtarget {name}: expected 3-element xyz, got {xyz}")
        if quat.shape != (4,):
            raise ValueError(f"robtarget {name}: expected 4-element quat, got {quat}")
        out[name] = (xyz, quat)
    return out


def scan_poses(
    robtargets: dict[str, tuple[np.ndarray, np.ndarray]],
    prefix: str = "aascan",
) -> dict[int, tuple[np.ndarray, np.ndarray]]:
    """Filter down to poses whose name matches ``{prefix}{optional leading zeros}{index}``.

    Returns ``{scan_index: (xyz_mm, quat_wxyz)}`` so scan number lookups are
    direct: ``poses[8]`` gives the pose for scan 8 regardless of whether the
    RAPID name was ``aascan8`` or ``aascan08``.
    """
    pat = re.compile(rf"^{re.escape(prefix)}0*(\d+)$", re.IGNORECASE)
    out: dict[int, tuple[np.ndarray, np.ndarray]] = {}
    for name, data in robtargets.items():
        m = pat.match(name)
        if m:
            out[int(m.group(1))] = data
    return out
