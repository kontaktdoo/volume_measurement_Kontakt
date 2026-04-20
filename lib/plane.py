"""Interactive plane picking + alignment of plane normal to +Z."""
from __future__ import annotations

import copy

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R


def fit_plane(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """SVD plane fit. Returns (normal_unit, centroid, residual_rms_m).

    ``residual_rms_m`` is the RMS signed distance of the input points to the
    fitted plane in metres. A high value means the user clicked points that
    are not actually coplanar — typical failure: clicking inside a curved or
    grooved region of the top face instead of at the corners. Thesis p57
    explicitly calls out that the top face has slight curvature and that
    picking across the full region biases the plane height and therefore the
    volume. We surface the residual so the operator can see it and re-pick.
    """
    if points.shape[0] < 3:
        raise ValueError("Need at least 3 points to fit a plane")
    centroid = points.mean(axis=0)
    centered = points - centroid
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    # Signed distances of the picked points from the fitted plane
    dists = centered @ normal
    residual_rms = float(np.sqrt(float(np.mean(dists * dists))))
    return normal, centroid, residual_rms


def align_normal_to_z(
    normal: np.ndarray,
    centroid: np.ndarray,
    cloud_points: np.ndarray | None = None,
) -> np.ndarray:
    """Build 4x4 transform that sends `normal`→+ẑ and places `centroid` at origin.

    If cloud_points provided, flips the normal so the bulk of the cloud ends up
    below the plane (z < 0) — which is what we want for a cavity opening upward.
    """
    n = normal.copy()
    if cloud_points is not None and cloud_points.size:
        signed = (cloud_points - centroid) @ n
        if signed.mean() > 0:
            n = -n

    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z)
    s = float(np.linalg.norm(v))
    c = float(np.dot(n, z))
    if s < 1e-9:
        R = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    else:
        K = np.array(
            [[0, -v[2], v[1]],
             [v[2], 0, -v[0]],
             [-v[1], v[0], 0]]
        )
        R = np.eye(3) + K + K @ K * ((1 - c) / (s * s))

    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = -R @ centroid
    return T


def pick_points_interactive(
    pcd: o3d.geometry.PointCloud,
    window_name: str = (
        "Shift+click 4–6 points at the CORNERS/EXTREMITIES of the top flat face. "
        "AVOID grooves, cooling marks, chamfers, and the cavity rim. Press Q when done."
    ),
) -> list[int]:
    vis = o3d.visualization.VisualizerWithEditing()
    vis.create_window(window_name=window_name, width=1280, height=800)
    vis.add_geometry(pcd)
    vis.run()
    vis.destroy_window()
    idx = vis.get_picked_points()
    return list(idx)


def pick_plane_interactive(
    pcd: o3d.geometry.PointCloud,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Interactive plane picking.

    Returns (T, picked_points, residual_rms_m). T is a 4x4 transform aligning
    the clicked plane with z=0 and sending its normal to +ẑ. picked_points is
    an (N,3) array of the XYZ coordinates the user clicked. residual_rms_m is
    the RMS distance of those points from the fitted plane — low = flat pick,
    high = user clicked on a curved / grooved region.
    """
    picked = pick_points_interactive(pcd)
    if len(picked) < 3:
        raise RuntimeError(f"Only {len(picked)} points picked; need ≥3")
    pts = np.asarray(pcd.points)[picked]
    normal, centroid, residual = fit_plane(pts)
    T = align_normal_to_z(normal, centroid, np.asarray(pcd.points))
    return T, pts.copy(), residual


def plane_from_points(
    points: np.ndarray,
    all_cloud_points: np.ndarray | None = None,
) -> tuple[np.ndarray, float]:
    """Fit a plane to the given XYZ points and return (T, residual_rms_m).

    ``T`` is the 4x4 transform that aligns the plane with z=0 (normal → +ẑ).
    Non-interactive — useful for replaying a saved setup's plane_points
    without re-picking.
    """
    pts = np.asarray(points, dtype=float)
    if pts.shape[0] < 3:
        raise ValueError(f"Need ≥3 points to fit a plane, got {pts.shape[0]}")
    normal, centroid, residual = fit_plane(pts)
    return align_normal_to_z(normal, centroid, all_cloud_points), residual


def _tilt_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    """Build 4x4 rotation from intrinsic XYZ Euler angles in degrees. Fixed
    frame so rx nudges pitch, ry nudges roll, rz nudges yaw (around the aligned
    axes after plane pick)."""
    rot = R.from_euler("xyz", [rx_deg, ry_deg, rz_deg], degrees=True).as_matrix()
    T = np.eye(4)
    T[:3, :3] = rot
    return T


def _show_with_tilt(
    pcd_aligned: o3d.geometry.PointCloud,
    tilt: np.ndarray,
    label: str,
) -> None:
    disp = copy.deepcopy(pcd_aligned).transform(tilt)
    disp.normals = o3d.utility.Vector3dVector()
    frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.02)
    o3d.visualization.draw_geometries(
        [disp, frame], window_name=f"{label} — close to continue"
    )


def adjust_rotation_interactive(pcd_aligned: o3d.geometry.PointCloud) -> np.ndarray:
    """After the picked plane has been aligned to +Z, let the user nudge the
    rotation by small Euler angles (degrees) around the aligned X/Y/Z axes.
    Returns a 4x4 *delta* transform to be composed on top of the plane pick.
    If the user accepts with no adjustment, returns identity.
    """
    print()
    print("=== fine-tune rotation (optional) ===")
    print("Enter three Euler angles in degrees around the aligned axes:")
    print("  rx = tilt around X   (pitch forward/back)")
    print("  ry = tilt around Y   (tilt left/right)")
    print("  rz = rotation around Z (yaw in the plane)")
    print("Commands: 'v' = view current, 'r' = reset to 0, 'a' = accept, '' = skip")
    print()

    current = np.zeros(3)  # absolute angles in degrees

    while True:
        print(f"  current tilt:  rx={current[0]:+.2f}°  ry={current[1]:+.2f}°  rz={current[2]:+.2f}°")
        user = input("  rx ry rz > ").strip()
        if user == "" or user == "a":
            return _tilt_matrix(*current)
        if user == "v":
            _show_with_tilt(pcd_aligned, _tilt_matrix(*current), label=f"tilt {current}")
            continue
        if user == "r":
            current = np.zeros(3)
            continue
        try:
            vals = [float(x) for x in user.replace(",", " ").split()]
        except ValueError:
            print("  (parse error — need 3 numbers, or v/r/a)")
            continue
        if len(vals) != 3:
            print("  (need exactly 3 numbers)")
            continue
        current = np.array(vals)
        _show_with_tilt(pcd_aligned, _tilt_matrix(*current), label=f"tilt {current}")
