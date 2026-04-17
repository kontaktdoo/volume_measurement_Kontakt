"""Interactive Open3D GUI for tuning tilt angles + crop bounds together.

Each tunable parameter gets a row with:
    Label: current_value
    [ NumberEdit ] [--] [-] [======Slider======] [+] [++]

NumberEdit lets the user type exact values. The -/+/--/++ buttons nudge by
small or large steps. Slider gives a coarse drag. Scene updates live.

Tilt parameters: rx, ry, rz (degrees).
Crop parameters: x_min, x_max, y_min, y_max, z_min, z_max (meters).

Default crop when opening: full cloud AABB on x/y/z_min, but z_max=0.0 so
everything above the picked plane is auto-hidden. User can slide z_max up to
bring points back into view.

Returns (tilt_matrix_4x4, crop_bounds_2x3) on Accept; raises RuntimeError if
window closed without accepting.
"""
from __future__ import annotations

import copy

import numpy as np
import open3d as o3d
import open3d.visualization.gui as gui
import open3d.visualization.rendering as rendering
from scipy.spatial.transform import Rotation as R


PREVIEW_VOXEL = 0.001  # 1 mm — dense enough to show real cavity limits; still responsive

# NOTE: DBSCAN_PREVIEW_VOXEL below MUST equal volume.DBSCAN_PREVIEW_VOXEL so
# the tune GUI and the final cluster_largest decide cluster membership at the
# same density. We import it from volume.py to keep them in sync.
from .volume import DBSCAN_PREVIEW_VOXEL as _VOLUME_DBSCAN_VOXEL  # noqa: E402

# Step sizes for - / + (small) and -- / ++ (large) buttons, per parameter kind.
TILT_STEP_SMALL = 0.01     # deg — fine nudge
TILT_STEP_BIG   = 0.1      # deg
# Crop steps sized to match the scanner's native ~0.17 mm point-to-point
# spacing, so the fine nudge buttons move below one voxel at a time.
CROP_STEP_SMALL = 0.0001   # m  (0.1 mm  — finer than scanner p2p)
CROP_STEP_BIG   = 0.001    # m  (1   mm)


def _tilt_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    rot = R.from_euler("xyz", [rx_deg, ry_deg, rz_deg], degrees=True).as_matrix()
    T = np.eye(4)
    T[:3, :3] = rot
    return T


def tune_tilt_and_crop(
    aligned_cloud: o3d.geometry.PointCloud,
    initial_tilt: np.ndarray | None = None,
    initial_crop: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Open a GUI to tune tilt + crop live. Blocks until user clicks Accept.

    Args:
        aligned_cloud: point cloud after plane pick (plane ≈ z=0).
        initial_tilt: optional 4x4 matrix whose rotation part seeds rx/ry/rz.
        initial_crop: optional 2x3 array [[xmn,ymn,zmn],[xmx,ymx,zmx]] seed.

    Returns:
        (4x4 tilt transform, 2x3 crop bounds)
    """
    preview = aligned_cloud.voxel_down_sample(PREVIEW_VOXEL)
    preview.normals = o3d.utility.Vector3dVector()
    preview_pts = np.asarray(preview.points)
    if preview_pts.size == 0:
        raise RuntimeError("Aligned cloud is empty — nothing to tune.")

    aabb = aligned_cloud.get_axis_aligned_bounding_box()
    mn, mx = aabb.min_bound, aabb.max_bound

    # Defaults: full x/y range, z_min = cloud min, z_max = 0 (hide above plane)
    defaults = {
        "rx": 0.0, "ry": 0.0, "rz": 0.0,
        "x_min": float(mn[0]), "x_max": float(mx[0]),
        "y_min": float(mn[1]), "y_max": float(mx[1]),
        "z_min": float(mn[2]), "z_max": 0.0,
    }
    if initial_tilt is not None:
        # Recover intrinsic XYZ euler from the rotation
        rx, ry, rz = R.from_matrix(initial_tilt[:3, :3]).as_euler("xyz", degrees=True)
        defaults["rx"], defaults["ry"], defaults["rz"] = float(rx), float(ry), float(rz)
    if initial_crop is not None:
        defaults["x_min"], defaults["y_min"], defaults["z_min"] = map(float, initial_crop[0])
        defaults["x_max"], defaults["y_max"], defaults["z_max"] = map(float, initial_crop[1])

    state = dict(defaults)
    state["accepted"] = False

    app = gui.Application.instance
    app.initialize()
    window = app.create_window("Tune tilt + crop", 1500, 950)
    em = window.theme.font_size

    # ---- scene ----
    scene = gui.SceneWidget()
    scene.scene = rendering.Open3DScene(window.renderer)
    scene.scene.set_background([0.10, 0.10, 0.12, 1.0])
    try:
        scene.scene.show_skybox(False)
    except Exception:
        pass

    point_mat = rendering.MaterialRecord()
    point_mat.shader = "defaultUnlit"
    point_mat.point_size = 2.5

    line_mat = rendering.MaterialRecord()
    line_mat.shader = "unlitLine"
    line_mat.line_width = 2.0

    stats_label = gui.Label("kept: 0 / 0  (0.0%)")

    # Guard against recursive callbacks when we programmatically sync values.
    _syncing = {"flag": False}

    controls: dict[str, dict] = {}

    def clamp(key: str, value: float) -> float:
        c = controls[key]
        return max(c["range"][0], min(c["range"][1], value))

    def update_scene() -> None:
        T = _tilt_matrix(state["rx"], state["ry"], state["rz"])
        tilted_pts = (T[:3, :3] @ preview_pts.T).T + T[:3, 3]
        keep = (
            (tilted_pts[:, 0] >= state["x_min"]) & (tilted_pts[:, 0] <= state["x_max"]) &
            (tilted_pts[:, 1] >= state["y_min"]) & (tilted_pts[:, 1] <= state["y_max"]) &
            (tilted_pts[:, 2] >= state["z_min"]) & (tilted_pts[:, 2] <= state["z_max"])
        )
        # Show ONLY kept points so the crop boundary is visible directly —
        # where the green cloud ends is the actual edge, not a shade difference.
        kept_pts = tilted_pts[keep]
        display = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(kept_pts))
        display.paint_uniform_color([0.20, 0.85, 0.30])

        aabb_box = o3d.geometry.AxisAlignedBoundingBox(
            [state["x_min"], state["y_min"], state["z_min"]],
            [state["x_max"], state["y_max"], state["z_max"]],
        )
        aabb_lines = o3d.geometry.LineSet.create_from_axis_aligned_bounding_box(aabb_box)
        aabb_lines.paint_uniform_color([1.0, 0.15, 0.15])

        frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.015)

        scene.scene.clear_geometry()
        if len(kept_pts) > 0:
            scene.scene.add_geometry("pcd", display, point_mat)
        scene.scene.add_geometry("aabb", aabb_lines, line_mat)
        scene.scene.add_geometry("frame", frame, point_mat)

        kept = int(keep.sum())
        total = int(len(keep))
        stats_label.text = f"kept: {kept:,} / {total:,}  ({100.0 * kept / max(total, 1):.1f}%)"

    def set_value(key: str, value: float) -> None:
        if _syncing["flag"]:
            return
        _syncing["flag"] = True
        try:
            value = clamp(key, float(value))
            state[key] = value
            c = controls[key]
            c["slider"].double_value = value
            c["numedit"].double_value = value
            c["header"].text = f"{c['label']}: {c['fmt'].format(value)}"
            update_scene()
        finally:
            _syncing["flag"] = False

    def make_param_row(
        parent,
        key: str,
        label: str,
        value_range: tuple[float, float],
        initial: float,
        fmt: str,
        small_step: float,
        big_step: float,
    ) -> None:
        header = gui.Label(f"{label}: {fmt.format(initial)}")
        parent.add_child(header)

        row = gui.Horiz(int(em * 0.2))
        numedit = gui.NumberEdit(gui.NumberEdit.DOUBLE)
        numedit.set_limits(value_range[0], value_range[1])
        numedit.double_value = initial
        numedit.set_preferred_width(int(em * 5.5))

        btn_mm = gui.Button("--")
        btn_m  = gui.Button("-")
        btn_p  = gui.Button("+")
        btn_pp = gui.Button("++")
        for b in (btn_mm, btn_m, btn_p, btn_pp):
            b.horizontal_padding_em = 0.4
            b.vertical_padding_em = 0.0

        slider = gui.Slider(gui.Slider.DOUBLE)
        slider.set_limits(value_range[0], value_range[1])
        slider.double_value = initial

        controls[key] = {
            "label": label,
            "fmt": fmt,
            "range": value_range,
            "slider": slider,
            "numedit": numedit,
            "header": header,
            "small": small_step,
            "big": big_step,
        }

        numedit.set_on_value_changed(lambda v, k=key: set_value(k, v))
        slider.set_on_value_changed(lambda v, k=key: set_value(k, v))
        btn_mm.set_on_clicked(lambda k=key: set_value(k, state[k] - controls[k]["big"]))
        btn_m.set_on_clicked (lambda k=key: set_value(k, state[k] - controls[k]["small"]))
        btn_p.set_on_clicked (lambda k=key: set_value(k, state[k] + controls[k]["small"]))
        btn_pp.set_on_clicked(lambda k=key: set_value(k, state[k] + controls[k]["big"]))

        row.add_child(numedit)
        row.add_child(btn_mm)
        row.add_child(btn_m)
        row.add_child(slider)
        row.add_child(btn_p)
        row.add_child(btn_pp)
        parent.add_child(row)

    # ---- panel ----
    panel = gui.Vert(int(em * 0.35), gui.Margins(em, em, em, em))

    panel.add_child(gui.Label("— Tilt (degrees) —"))
    tilt_range = (-15.0, 15.0)
    yaw_range  = (-180.0, 180.0)
    make_param_row(panel, "rx", "rx pitch", tilt_range, defaults["rx"], "{:+.3f}°", TILT_STEP_SMALL, TILT_STEP_BIG)
    make_param_row(panel, "ry", "ry roll",  tilt_range, defaults["ry"], "{:+.3f}°", TILT_STEP_SMALL, TILT_STEP_BIG)
    make_param_row(panel, "rz", "rz yaw",   yaw_range,  defaults["rz"], "{:+.3f}°", TILT_STEP_SMALL, TILT_STEP_BIG)

    panel.add_fixed(int(em * 0.35))
    panel.add_child(gui.Label("— Crop (meters) —"))
    pad = 0.08  # 8 cm padding around the AABB so user can widen beyond raw extents
    x_range = (mn[0] - pad, mx[0] + pad)
    y_range = (mn[1] - pad, mx[1] + pad)
    z_range = (mn[2] - pad, mx[2] + pad)
    make_param_row(panel, "x_min", "x min", x_range, defaults["x_min"], "{:+.4f}", CROP_STEP_SMALL, CROP_STEP_BIG)
    make_param_row(panel, "x_max", "x max", x_range, defaults["x_max"], "{:+.4f}", CROP_STEP_SMALL, CROP_STEP_BIG)
    make_param_row(panel, "y_min", "y min", y_range, defaults["y_min"], "{:+.4f}", CROP_STEP_SMALL, CROP_STEP_BIG)
    make_param_row(panel, "y_max", "y max", y_range, defaults["y_max"], "{:+.4f}", CROP_STEP_SMALL, CROP_STEP_BIG)
    make_param_row(panel, "z_min", "z min", z_range, defaults["z_min"], "{:+.4f}", CROP_STEP_SMALL, CROP_STEP_BIG)
    make_param_row(panel, "z_max", "z max", z_range, defaults["z_max"], "{:+.4f}", CROP_STEP_SMALL, CROP_STEP_BIG)

    panel.add_fixed(int(em * 0.35))
    panel.add_child(stats_label)

    panel.add_fixed(int(em * 0.5))
    btn_row = gui.Horiz(int(em * 0.4))

    def on_reset() -> None:
        for k, v in defaults.items():
            set_value(k, v)

    def on_accept() -> None:
        state["accepted"] = True
        app.quit()

    btn_accept = gui.Button("Accept")
    btn_accept.set_on_clicked(on_accept)
    btn_reset = gui.Button("Reset")
    btn_reset.set_on_clicked(on_reset)
    btn_row.add_child(btn_accept)
    btn_row.add_child(btn_reset)
    panel.add_child(btn_row)

    help_lbl = gui.Label(
        "Drag sliders, type exact values in the number fields,\n"
        "or nudge with -/+/--/++ buttons.\n"
        "Only points inside the crop are drawn (green). Red wireframe =\n"
        "crop AABB. The edge of the green cloud is the real boundary.\n"
        "Accept to save & continue. Close window to cancel."
    )
    panel.add_fixed(int(em * 0.3))
    panel.add_child(help_lbl)

    # ---- layout ----
    def on_layout(_ctx) -> None:
        r = window.content_rect
        panel_w = int(em * 28)
        scene.frame = gui.Rect(r.x, r.y, r.width - panel_w, r.height)
        panel.frame = gui.Rect(r.x + r.width - panel_w, r.y, panel_w, r.height)

    window.set_on_layout(on_layout)
    window.add_child(scene)
    window.add_child(panel)

    # initial render + camera
    update_scene()
    bbox = scene.scene.bounding_box
    if bbox is None or bbox.is_empty():
        bbox = o3d.geometry.AxisAlignedBoundingBox(mn, mx)
    scene.setup_camera(60.0, bbox, bbox.get_center())

    app.run()

    if not state["accepted"]:
        raise RuntimeError("Tune cancelled (window closed without Accept).")

    T = _tilt_matrix(state["rx"], state["ry"], state["rz"])
    bounds = np.array([
        [state["x_min"], state["y_min"], state["z_min"]],
        [state["x_max"], state["y_max"], state["z_max"]],
    ])
    return T, bounds


DBSCAN_PREVIEW_VOXEL = _VOLUME_DBSCAN_VOXEL
DBSCAN_EPS_SMALL = 0.0005     # 0.5 mm — fine nudge
DBSCAN_EPS_BIG   = 0.002      # 2 mm — coarse nudge


def tune_dbscan(
    cropped_cloud: o3d.geometry.PointCloud,
    initial_eps: float = 0.003,
    initial_min_points: int = 10,
) -> tuple[float, int]:
    """Live DBSCAN tuner: adjust eps / min_points, see largest cluster updated.

    Coloring:
        green  = largest cluster (this is what goes into the volume calc)
        yellow = other (smaller) clusters
        gray   = noise (not in any cluster)

    Returns (eps, min_points) on Accept. Raises if cancelled.
    """
    preview = cropped_cloud.voxel_down_sample(DBSCAN_PREVIEW_VOXEL)
    preview.normals = o3d.utility.Vector3dVector()
    if len(preview.points) == 0:
        raise RuntimeError("Cropped cloud is empty — nothing to cluster.")

    state = {
        "eps": float(initial_eps),
        "min_points": int(initial_min_points),
        "accepted": False,
    }

    app = gui.Application.instance
    app.initialize()
    window = app.create_window("Tune DBSCAN (cluster isolation)", 1400, 900)
    em = window.theme.font_size

    scene = gui.SceneWidget()
    scene.scene = rendering.Open3DScene(window.renderer)
    scene.scene.set_background([0.10, 0.10, 0.12, 1.0])
    try:
        scene.scene.show_skybox(False)
    except Exception:
        pass

    mat = rendering.MaterialRecord()
    mat.shader = "defaultUnlit"
    mat.point_size = 2.5

    stats_label = gui.Label("")

    def update_scene() -> None:
        import time
        t0 = time.time()
        labels = np.asarray(
            preview.cluster_dbscan(
                eps=state["eps"],
                min_points=state["min_points"],
                print_progress=False,
            )
        )
        dt = time.time() - t0

        pts = np.asarray(preview.points)
        colors = np.full((len(pts), 3), 0.45)  # gray default (noise)
        n_clusters = 0
        largest_label = -1
        largest_size = 0
        if labels.size and labels.max() >= 0:
            valid = labels[labels >= 0]
            unique, counts = np.unique(valid, return_counts=True)
            n_clusters = len(unique)
            if n_clusters > 0:
                largest_label = int(unique[np.argmax(counts)])
                largest_size = int(counts.max())
            # gray already set for noise (-1)
            # yellow for non-largest clusters
            non_largest_mask = (labels >= 0) & (labels != largest_label)
            colors[non_largest_mask] = [0.95, 0.85, 0.20]
            # green for largest
            largest_mask = labels == largest_label
            colors[largest_mask] = [0.20, 0.85, 0.30]

        display = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
        display.colors = o3d.utility.Vector3dVector(colors)

        scene.scene.clear_geometry()
        scene.scene.add_geometry("pcd", display, mat)
        scene.scene.add_geometry(
            "frame", o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.015), mat
        )

        stats_label.text = (
            f"clusters: {n_clusters}   "
            f"largest: {largest_size:,} pts   "
            f"dbscan: {dt*1000:.0f} ms"
        )

    controls: dict[str, dict] = {}
    _syncing = {"flag": False}

    def clamp(key: str, v: float) -> float:
        c = controls[key]
        return max(c["range"][0], min(c["range"][1], v))

    def set_value(key: str, v: float) -> None:
        if _syncing["flag"]:
            return
        _syncing["flag"] = True
        try:
            v = clamp(key, v)
            c = controls[key]
            if key == "min_points":
                v = int(round(v))
                state[key] = v
                c["slider"].int_value = v
                c["numedit"].int_value = v
            else:
                v = float(v)
                state[key] = v
                c["slider"].double_value = v
                c["numedit"].double_value = v
            c["header"].text = f"{c['label']}: {c['fmt'].format(v)}"
            update_scene()
        finally:
            _syncing["flag"] = False

    def make_row(
        parent, key, label, value_range, initial, fmt, small, big, is_int=False,
    ) -> None:
        header = gui.Label(f"{label}: {fmt.format(initial)}")
        parent.add_child(header)
        row = gui.Horiz(int(em * 0.2))
        kind = gui.NumberEdit.INT if is_int else gui.NumberEdit.DOUBLE
        ned = gui.NumberEdit(kind)
        ned.set_limits(value_range[0], value_range[1])
        if is_int:
            ned.int_value = int(initial)
        else:
            ned.double_value = float(initial)
        ned.set_preferred_width(int(em * 5.5))

        slider_kind = gui.Slider.INT if is_int else gui.Slider.DOUBLE
        slider = gui.Slider(slider_kind)
        slider.set_limits(value_range[0], value_range[1])
        if is_int:
            slider.int_value = int(initial)
        else:
            slider.double_value = float(initial)

        btn_mm = gui.Button("--")
        btn_m  = gui.Button("-")
        btn_p  = gui.Button("+")
        btn_pp = gui.Button("++")
        for b in (btn_mm, btn_m, btn_p, btn_pp):
            b.horizontal_padding_em = 0.4
            b.vertical_padding_em = 0.0

        controls[key] = {
            "label": label, "fmt": fmt, "range": value_range,
            "slider": slider, "numedit": ned, "header": header,
            "small": small, "big": big, "is_int": is_int,
        }

        ned.set_on_value_changed(lambda v, k=key: set_value(k, v))
        slider.set_on_value_changed(lambda v, k=key: set_value(k, v))
        btn_mm.set_on_clicked(lambda k=key: set_value(k, state[k] - controls[k]["big"]))
        btn_m.set_on_clicked (lambda k=key: set_value(k, state[k] - controls[k]["small"]))
        btn_p.set_on_clicked (lambda k=key: set_value(k, state[k] + controls[k]["small"]))
        btn_pp.set_on_clicked(lambda k=key: set_value(k, state[k] + controls[k]["big"]))

        row.add_child(ned)
        row.add_child(btn_mm)
        row.add_child(btn_m)
        row.add_child(slider)
        row.add_child(btn_p)
        row.add_child(btn_pp)
        parent.add_child(row)

    panel = gui.Vert(int(em * 0.4), gui.Margins(em, em, em, em))
    panel.add_child(gui.Label("— DBSCAN parameters —"))
    make_row(
        panel, "eps", "eps (m)",
        (0.0005, 0.02), state["eps"],
        "{:.4f}", DBSCAN_EPS_SMALL, DBSCAN_EPS_BIG,
    )
    make_row(
        panel, "min_points", "min points",
        (1, 100), state["min_points"],
        "{:d}", 1, 5, is_int=True,
    )

    panel.add_fixed(int(em * 0.4))
    panel.add_child(stats_label)

    panel.add_fixed(int(em * 0.5))
    btn_row = gui.Horiz(int(em * 0.4))

    def on_accept() -> None:
        state["accepted"] = True
        app.quit()

    btn_accept = gui.Button("Accept")
    btn_accept.set_on_clicked(on_accept)
    btn_row.add_child(btn_accept)
    panel.add_child(btn_row)

    panel.add_fixed(int(em * 0.3))
    panel.add_child(gui.Label(
        "green  = largest cluster (→ volume)\n"
        "yellow = other clusters\n"
        "gray   = noise\n"
        "Lower eps = stricter grouping; higher = merges more."
    ))

    def on_layout(_ctx) -> None:
        r = window.content_rect
        pw = int(em * 26)
        scene.frame = gui.Rect(r.x, r.y, r.width - pw, r.height)
        panel.frame = gui.Rect(r.x + r.width - pw, r.y, pw, r.height)

    window.set_on_layout(on_layout)
    window.add_child(scene)
    window.add_child(panel)

    update_scene()
    bbox = scene.scene.bounding_box
    if bbox is None or bbox.is_empty():
        aabb = cropped_cloud.get_axis_aligned_bounding_box()
        bbox = o3d.geometry.AxisAlignedBoundingBox(aabb.min_bound, aabb.max_bound)
    scene.setup_camera(60.0, bbox, bbox.get_center())

    app.run()
    if not state["accepted"]:
        raise RuntimeError("DBSCAN tune cancelled.")

    return float(state["eps"]), int(state["min_points"])
