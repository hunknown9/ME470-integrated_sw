"""The arm's parameters, read from ``config/robot.toml`` (mm, degrees)."""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / "config" / "robot.toml"


@dataclass
class ArmModel:
    # DH (standard convention), mm / rad
    a: np.ndarray
    alpha: np.ndarray
    d: np.ndarray
    theta_offset: np.ndarray
    # joints
    names: list[str]
    q_min: np.ndarray            # rad
    q_max: np.ndarray            # rad
    v_max: np.ndarray            # rad/s
    a_max: np.ndarray            # rad/s^2
    # camera mount in the flange frame
    T_flange_cam: np.ndarray     # 4x4, OpenCV camera frame (z = view, y = down)
    fov_deg: tuple[float, float]
    working_distance: float
    # scene
    table_z: float
    box_min: np.ndarray
    box_size: np.ndarray
    scan_center: np.ndarray
    scan_radius: float
    table_clearance: float
    object_clearance: float
    # simulation / scan
    update_hz: float
    speed_factor: float
    dwell_s: float
    scan_order: list[str]
    poses: dict[str, np.ndarray] = field(default_factory=dict)   # name -> rad
    source: Path | None = None
    # [coverage]: when a box patch counts as seen clearly
    max_incidence_deg: float = 90.0
    good_incidence_deg: float = 60.0
    # [candidates]: grid of candidate views on the scan sphere
    cand_elevations: tuple[float, ...] = (5.0, 15.0, 25.0, 35.0, 45.0, 55.0, 65.0, 75.0, 90.0)
    cand_azimuth_step: float = 15.0
    cand_roll_step: float = 10.0
    # [planning]
    camera_to_surface: float = 500.0
    plan_max_views: int = 8
    plan_min_gain: float = 0.03
    plan_min_overlap: float = 0.2
    patch_mm: float = 20.0
    # [waypoints]: predefined scan poses per object size, and where that file puts the object
    waypoint_file: Path | None = None
    wp_object_xy: tuple[float, float] = (1000.0, 0.0)
    wp_standoff: float = 500.0
    waypoint_set: str = ""          # [waypoints] use = ... (e.g. "1m", "p8m"), "" = no sets

    @property
    def n(self) -> int:
        return len(self.names)


def _unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def camera_mount(view_axis, up_axis, offset) -> np.ndarray:
    """Flange -> camera transform. Camera frame as OpenCV: z along the view, y down, x right."""
    z = _unit(view_axis)
    up = np.asarray(up_axis, dtype=float)
    y = -_unit(up - np.dot(up, z) * z)     # image down = -up, made perpendicular to the view
    x = np.cross(y, z)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = offset
    return T


def load_model(path: Path | str | None = None) -> ArmModel:
    path = Path(path) if path else DEFAULT_CONFIG
    with open(path, "rb") as f:
        c = tomllib.load(f)
    rad = np.radians
    dh, j, cam, sc, sf = c["dh"], c["joints"], c["camera"], c["scene"], c.get("safety", {})
    sim, scan, cov = c.get("sim", {}), c.get("scan", {}), c.get("coverage", {})
    cand, plan = c.get("candidates", {}), c.get("planning", {})
    wp = c.get("waypoints", {})
    wp_set = ""
    if "use" in wp:    # [waypoints.sets.<name>]: file + object position; "use" picks one
        wp_set = str(wp["use"])
        sets = wp.get("sets", {})
        if wp_set not in sets:
            raise ValueError(f"{path}: [waypoints] use = {wp_set!r}, but there is no "
                             f"[waypoints.sets.{wp_set}] (have: {', '.join(sets) or 'none'})")
        wp = {**wp, **sets[wp_set]}
    wp_file = None
    if "file" in wp:   # relative to the repository (the folder that holds config/)
        wp_file = Path(wp["file"])
        if not wp_file.is_absolute():
            wp_file = path.resolve().parent.parent / wp_file
    model = ArmModel(
        a=np.array(dh["a"], float), alpha=rad(dh["alpha_deg"]), d=np.array(dh["d"], float),
        theta_offset=rad(dh["theta_offset_deg"]),
        names=list(j["names"]), q_min=rad(j["min_deg"]), q_max=rad(j["max_deg"]),
        v_max=rad(j["max_speed_deg_s"]), a_max=rad(j["max_accel_deg_s2"]),
        T_flange_cam=camera_mount(cam["view_axis_in_flange"], cam["up_axis_in_flange"],
                                  cam.get("offset_in_flange_mm", [0, 0, 0])),
        fov_deg=tuple(cam["fov_deg"]), working_distance=float(cam["working_distance_mm"]),
        table_z=float(sc["table_z_mm"]), box_min=np.array(sc["object_box_min_mm"], float),
        box_size=np.array(sc["object_box_size_mm"], float),
        scan_center=np.array(sc["scan_center_mm"], float), scan_radius=float(sc["scan_radius_mm"]),
        table_clearance=float(sf.get("table_clearance_mm", 0.0)),
        object_clearance=float(sf.get("object_clearance_mm", 0.0)),
        update_hz=float(sim.get("update_hz", 50.0)), speed_factor=float(sim.get("speed_factor", 1.0)),
        dwell_s=float(scan.get("dwell_s", 5.0)), scan_order=list(scan.get("order", [])),
        poses={name: rad(np.array(v, float)) for name, v in c.get("poses", {}).items()},
        source=path,
        max_incidence_deg=float(cov.get("max_incidence_deg", 90.0)),
        good_incidence_deg=float(cov.get("good_incidence_deg", 60.0)),
        cand_elevations=tuple(float(e) for e in cand.get("elevations_deg", ArmModel.cand_elevations)),
        cand_azimuth_step=float(cand.get("azimuth_step_deg", 15.0)),
        cand_roll_step=float(cand.get("roll_step_deg", 10.0)),
        camera_to_surface=float(plan.get("camera_to_surface_mm", 500.0)),
        plan_max_views=int(plan.get("max_views", 8)),
        plan_min_gain=float(plan.get("min_gain", 0.03)),
        plan_min_overlap=float(plan.get("min_overlap", 0.2)),
        patch_mm=float(cov.get("patch_mm", 20.0)),
        waypoint_file=wp_file,
        wp_object_xy=(float(wp.get("object_x_mm", 1000.0)), float(wp.get("object_y_mm", 0.0))),
        wp_standoff=float(wp.get("standoff_mm", 500.0)),
        waypoint_set=wp_set,
    )
    sizes = {len(x) for x in (model.a, model.alpha, model.d, model.theta_offset, model.names,
                              model.q_min, model.q_max, model.v_max, model.a_max)}
    if sizes != {6}:
        raise ValueError(f"{path}: every [dh] and [joints] list must have 6 entries")
    if np.any(model.q_min >= model.q_max):
        raise ValueError(f"{path}: each min_deg must be below its max_deg")
    for name, q in model.poses.items():
        if len(q) != 6:
            raise ValueError(f"{path}: pose '{name}' must have 6 angles")
    return model
