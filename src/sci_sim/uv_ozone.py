"""Manual, interlocked Novascan PSD-UV4 derivative.

Housing dimensions and 4-inch lamp from the PSD catalogue; part layout,
mass, clearance, hinge friction and switch stroke are simulation estimates.
The hood, rocker and spring-return keys move under contact. No UV or gas simulation.
"""

from __future__ import annotations

import math

import numpy as np
import sapien
from scipy.spatial.transform import Rotation
from .asset_runtime.primitives import box, cylinder, material
from .uv_finish import panel_print, key_print, bent_handle, PanelLights

SIZE = (0.3937, 0.3048, 0.2667)
HINGE = (0.0, 0.139, 0.109)
HANDLE = (0.0, -0.261, 0.076)
STAGE = (0.0, 0.031, 0.204)
OPEN_ANGLE = 1.46
# Manual §4.11 identifies a rear switch. Position and horizontal rocker
# geometry are estimates for a chassis-mounted mains module.
ROCKER = (0.117, 0.162, 0.085)
THROW = 0.185
PANEL_TILT = math.radians(55)
PANEL = (0.0, -0.120, 0.0575)
KEYS = {"time": (-0.112, -0.009, 0.005), "start": (-0.076, -0.009, 0.005)}
NAVY = (0.033, 0.039, 0.063, 1.0)
DARK = (0.016, 0.021, 0.032, 1.0)
STEEL = (0.56, 0.61, 0.65, 1.0)
AL = (0.72, 0.75, 0.78, 1.0)
WHITE = (0.94, 0.94, 0.96, 1.0)
GASKET = (0.71, 0.241, 0.047, 1.0)
MAROON = (0.35, 0.042, 0.081, 1.0)
INK = (0.90, 0.93, 0.94, 1.0)
Q_PANEL = [math.cos(PANEL_TILT / 2), math.sin(PANEL_TILT / 2), 0, 0]


def _bar(b, p, r, half, color, axis="x", collide=True, visible=True):
    q = (
        Rotation.from_euler("z", math.pi / 2).as_quat(scalar_first=True)
        if axis == "y"
        else [1, 0, 0, 0]
    )
    pose = sapien.Pose(p, q)
    if visible:
        b.add_cylinder_visual(pose=pose, radius=r, half_length=half, material=material(color))
    if collide:
        b.add_cylinder_collision(pose=pose, radius=r, half_length=half)


def _panel(b):
    """Black folded metal base with sloping keypad face and orange chamber seal."""
    w, d, _ = SIZE
    box(b, (w / 2, d / 2, 0.009), (0, 0, 0.014), DARK)
    box(b, (w / 2, 0.121, 0.043), (0, 0.031, 0.065), NAVY)
    box(b, (w / 2 - 0.002, 0.002, 0.039), (0, -0.092, 0.057), DARK, collision=False)
    panel = sapien.Pose(PANEL, Q_PANEL)
    box(b, (w / 2, 0.054, 0.004), PANEL, NAVY, q=Q_PANEL)
    panel_print(b, panel)

    def patch(half, p, color):
        box(b, half, (panel * sapien.Pose(p)).p, color, collision=False, q=Q_PANEL)

    patch((0.167, 0.040, 0.0003), (0.0, 0, 0.004), (0.055, 0.062, 0.094, 1))
    patch((0.166, 0.0065, 0.00035), (0, 0.027, 0.0043), MAROON)
    for x in (-0.165, 0.165):
        for y in (-0.120, 0.123):
            cylinder(b, 0.013, 0.0025, (x, y, 0.0025), DARK)
    box(b, (0.190, 0.113, 0.0005), (0, 0.030, 0.1085), AL)
    for i in (-1, 1):
        box(b, (0.177, 0.0023, 0.001), (0, 0.031 + 0.105 * i, 0.109), GASKET, collision=False)
        box(b, (0.0023, 0.105, 0.001), (0.177 * i, 0.031, 0.109), GASKET, collision=False)
        for y in (-0.071, 0.121):
            for z in (0.026, 0.089):
                _bar(b, (i * (w / 2 + 0.0003), y, z), 0.0032, 0.00045, STEEL, collide=False)
        _bar(b, (i * 0.135, HINGE[1], HINGE[2]), 0.009, 0.029, DARK, collide=False)
    _bar(b, (0.201, 0.011, 0.085), 0.008, 0.006, AL)
    cylinder(b, 0.022, 0.044, (0, 0.031, 0.153), STEEL)
    box(b, (0.067, 0.067, 0.003), (0, 0.031, STAGE[2] - 0.003), AL)
    # Fixed pre-adjusted shelf, facing up. No vacuum or automatic motion.


def _chamber(b):
    # Hollow hood. Its local origin is the rear hinge. The lamp faces the stage.
    box(b, (0.181, 0.108, 0.006), (0, -0.108, 0.1517), (0.23, 0.26, 0.33, 1))
    for side in (-1, 1):
        box(b, (0.0045, 0.108, 0.073), (0.1765 * side, -0.108, 0.073), (0.20, 0.225, 0.28, 1))
        box(b, (0.1715, 0.0025, 0.072), (0, -0.108 + side * 0.1055, 0.073), STEEL)
        _bar(b, (side * 0.103, -0.2385, 0.076), 0.007, 0.0225, AL, "y", visible=False)
        _bar(b, (side * 0.103, -0.219, 0.076), 0.011, 0.003, DARK, "y")
        for sign in (-1, 1):
            _bar(
                b,
                (side * 0.147, -0.2162, 0.022 if sign < 0 else 0.127),
                0.00265,
                0.0006,
                DARK,
                "y",
                False,
            )
        box(b, (0.0004, 0.096, 0.063), (0.1719 * side, -0.108, 0.071), AL, collision=False)
        _bar(b, (side * 0.110, -0.004, 0.037), 0.006, 0.010, STEEL, "y", False)
    _bar(b, HANDLE, 0.008, 0.109, AL, visible=False)
    bent_handle(b, AL)
    # 4" grid in its 5" reflector, including two ceramic sockets and return bends.
    box(b, (0.0635, 0.0635, 0.003), (0, -0.108, 0.1415), AL)
    box(b, (0.062, 0.062, 0.001), (0, -0.108, 0.138), STEEL, collision=False)
    box(b, (0.053, 0.054, 0.007), (0, -0.108, 0.129), (0.74, 0.80, 0.90, 0.08), collision=True)
    for i in range(10):
        x = (i - 4.5) * 0.0104
        _bar(b, (x, -0.108, 0.129), 0.00355, 0.047, WHITE, "y", False)
        if i < 9:
            _bar(
                b,
                (x + 0.0052, -0.108 + (-1) ** i * 0.047, 0.129),
                0.00355,
                0.0052,
                WHITE,
                collide=False,
            )
    for i in (-1, 1):
        box(b, (0.006, 0.009, 0.005), (i * 0.0468, -0.161, 0.129), DARK, collision=False)
        for sign in (-1, 1):
            cylinder(
                b, 0.0028, 0.001, (0.058 * i, -0.108 + sign * 0.058, 0.137), DARK, collision=False
            )
    b.set_mass_and_inertia(1.9, sapien.Pose([0, -0.110, 0.088]), [0.015, 0.026, 0.032])


def build_uv(scene, s, initial):
    builder = scene.create_articulation_builder()
    root = builder.create_link_builder()
    root.set_name(s.prefix + "uv_base")
    _panel(root)
    hood = builder.create_link_builder(root)
    hood.set_name(s.prefix + "uv_hood")
    hood.set_joint_name("uv_hinge")
    hood.set_joint_properties(
        "revolute",
        limits=[[-OPEN_ANGLE, 0]],
        pose_in_parent=sapien.Pose(HINGE),
        pose_in_child=sapien.Pose(),
        friction=0.025,
        damping=0.42,
    )
    _chamber(hood)
    normal = Rotation.from_euler("x", PANEL_TILT) * Rotation.from_euler("y", -math.pi / 2)
    for key, offset in KEYS.items():
        link = builder.create_link_builder(root)
        link.set_name(s.prefix + "uv_" + key)
        link.set_joint_name("uv_" + key)
        p = (sapien.Pose(PANEL, Q_PANEL) * sapien.Pose(offset)).p
        frame = normal.as_quat(scalar_first=True)
        link.set_joint_properties(
            "prismatic",
            limits=[[-0.0016, 0]],
            pose_in_parent=sapien.Pose(p, frame),
            pose_in_child=sapien.Pose(q=frame),
        )
        box(link, (0.013, 0.012, 0.002), (0, 0, 0), (0.11, 0.13, 0.172, 1), q=Q_PANEL)
        key_print(link, key, Q_PANEL)
    builder.initial_pose = initial
    master = builder.create_link_builder(root)
    master.set_name(s.prefix + "uv_master")
    master.set_joint_name("uv_master")
    vertical = Rotation.from_euler("y", -math.pi / 2).as_quat(scalar_first=True)
    master.set_joint_properties(
        "revolute",
        limits=[[-THROW, THROW]],
        pose_in_parent=sapien.Pose(ROCKER, vertical),
        pose_in_child=sapien.Pose(q=vertical),
        friction=0.007,
        damping=0.005,
    )
    box(root, (0.033, 0.0015, 0.012), (0.100, 0.1535, 0.085), DARK)
    box(root, (0.012, 0.003, 0.008), (0.084, 0.157, 0.085), NAVY)
    box(master, (0.0145, 0.004, 0.008), (0, 0, 0), (0.42, 0.033, 0.024, 1))
    box(master, (0.0006, 0.0001, 0.0026), (-0.008, 0.004, 0.0), WHITE, collision=False)
    for i in (-1, 1):
        box(master, (0.002, 0.0001, 0.0004), (0.008, 0.004, i * 0.0025), WHITE, collision=False)
        box(master, (0.0004, 0.0001, 0.0025), (0.008 + 0.002 * i, 0.004, 0), WHITE, collision=False)
    unit = builder.build(name=s.prefix + "novascan_psd_uv4", fix_root_link=True)
    links = {l.name.removeprefix(s.prefix + "uv_"): l for l in unit.get_links()}
    index = {j.name: i for i, j in enumerate(unit.get_active_joints())}
    for joint in unit.get_active_joints():
        if joint.name == "uv_hinge":
            joint.set_drive_properties(stiffness=0, damping=0.42, force_limit=50)
            joint.set_friction(0.025)
        elif joint.name == "uv_master":
            joint.set_friction(0.007)
            joint.set_drive_properties(stiffness=0.0, damping=0.005, force_limit=0.03)
        else:
            joint.set_drive_properties(stiffness=1200, damping=3.0, force_limit=8)
            joint.set_drive_target(0.0)
    s.chem["uv"] = {"instrument": unit, "links": links, "indices": index}
    s.chem["uv"]["lights"] = PanelLights(s)
    s.asset_metadata["auxiliary_instrument"] = {
        "model": "Novascan PSD-UV4",
        "size_xyz_m": list(SIZE),
        "specifications": "https://www.novascan.com/uv-ozone-cleaners/",
        "grid_m": [0.1016, 0.1016],
        "physics": "manual hinged housing, fixed preset stage, spring keys, timed process",
    }


def reset_uv(s):
    unit = s.chem["uv"]["instrument"]
    unit.set_root_pose(sapien.Pose(s.world(s.layout["ozone"])))
    zeros = np.zeros(len(unit.get_active_joints()), dtype=np.float32)
    unit.set_qvel(zeros)
    zeros[s.chem["uv"]["indices"]["uv_master"]] = -THROW
    unit.set_qpos(zeros)
    s.chem["uv"]["lights"].sync()


def uv_stage(s):
    return s.chem["uv"]["instrument"].pose.sp * sapien.Pose(STAGE)


def handle_pose(s, angle):
    origin = s.chem["uv"]["instrument"].pose.sp * sapien.Pose(HINGE)
    return (
        origin
        * sapien.Pose(q=[math.cos(angle / 2), -math.sin(angle / 2), 0, 0])
        * sapien.Pose(HANDLE)
    )


def measure_uv(env, f):
    from .resources.bundled_assets.instruments.chemlab_runtime import _touch_link

    s = env.station
    uv = s.chem["uv"]
    links = uv["links"]
    q = np.asarray(uv["instrument"].get_qpos()).reshape(-1)
    f.rack_route = True
    f.uv_angle = -float(q[uv["indices"]["uv_hinge"]])
    f.uv_switch_angle = float(q[uv["indices"]["uv_master"]])
    f.uv_power = f.uv_switch_angle > 0.09
    f.uv_master_contact = _touch_link(env, links["master"])
    f.uv_lid_contact = _touch_link(env, links["hood"])
    window = getattr(env, "_edge_contacts", None)
    f.uv_interlock = True
    if window is not None and window.station is s:
        f.uv_master_contact |= any(
            obj == links["master"]._bodies[0].entity and force > 0.02 and "finger" in robot.name
            for (robot, obj), force in window.external.items()
        )
        f.uv_interlock = window.lid_sealed
    f.uv_open = f.uv_angle > 1.29
    f.uv_closed = f.uv_angle < 0.012
    f.uv_interlock &= f.uv_closed
    for key in KEYS:
        stroke = -float(q[uv["indices"]["uv_" + key]])
        setattr(f, "uv_" + key + "_m", stroke)
        setattr(f, "uv_" + key + "_pressed", bool(stroke > 0.0007 and _touch_link(env, links[key])))
    g = s.objects["substrate"]
    delta = g.pose.sp.p - uv_stage(s).p
    f.uv_seated = bool(
        f.face_up
        and np.linalg.norm(delta[:2]) < 0.005
        and abs(delta[2]) < 0.00025
        and env.contact(g, links["base"], 0.003)
    )


# One model minute per simulated second. A wait is an elapsed-time proxy,
# not a prediction of the remaining ozone concentration.
PRESETS = (15, 30, 45, 60, 90, 120)
SECONDS_PER_MINUTE = 1.0
OFF_WAIT = 5.0 * SECONDS_PER_MINUTE


def advance_uv(s, f, dt):
    """UV process monitor. Cannot move the cover, power switch, keys or glass."""
    if s.uv_unloaded:
        return True
    if not s.incoming_dry:
        s.phase = "await_dry_glass"
        return False

    def abort(reason):
        s.uv_running = False
        s.failed = True
        s.failure_reason = reason
        return False

    if f.substrate_on_chuck:
        return abort("premature_coating")
    supported = f.uv_seated and f.released and f.stable and f.face_up
    if f.uv_lid_contact:
        if s.uv_switched_off:
            s.uv_reopen_touch = True
        elif s.uv_loaded:
            s.uv_close_touch = True
        elif not f.uv_power:
            s.uv_open_touch = True
    s.uv_opened |= s.uv_open_touch and f.uv_open and not f.uv_power
    s.uv_input_grasp |= s.uv_opened and f.uv_open and f.edge_grasp
    s.uv_loaded |= s.uv_input_grasp and f.uv_open and supported and f.grippers_clear
    ready = s.uv_loaded and supported and f.uv_interlock and f.grippers_clear
    s.uv_sealed |= s.uv_close_touch and ready
    if s.uv_sealed and not s.uv_complete:
        s.uv_power_touch |= f.uv_master_contact and ready
        s.uv_armed |= s.uv_power_touch and f.uv_power and ready
    time_key = f.uv_time_pressed and not s.last_uv_time
    start_key = f.uv_start_pressed and not s.last_uv_start
    s.last_uv_time = f.uv_time_pressed
    s.last_uv_start = f.uv_start_pressed
    if s.uv_running:
        if start_key or not (ready and f.uv_power):
            return abort("uv_exposure_interrupted")
        s.uv_elapsed += dt
        if s.uv_elapsed + 1e-9 >= s.uv_minutes * SECONDS_PER_MINUTE:
            s.uv_running = False
            s.uv_complete = True
    elif s.uv_complete:
        if not s.uv_standby:
            if not (ready and f.uv_power):
                return abort("uv_chamber_opened_before_wait")
            s.uv_dark_s += dt
            s.uv_standby = s.uv_dark_s + 1e-9 >= OFF_WAIT
        if s.uv_standby and not s.uv_switched_off:
            if not ready:
                return abort("uv_opened_before_power_off")
            s.uv_off_touch |= f.uv_master_contact
            s.uv_switched_off = s.uv_off_touch and f.uv_switch_angle < -0.09
        if s.uv_switched_off:
            if f.uv_power:
                return abort("uv_repowered_during_unload")
            s.uv_reopened |= s.uv_reopen_touch and f.uv_open and supported
            s.uv_exit_grasp |= s.uv_reopened and f.uv_open and f.uv_seated and f.edge_grasp
            s.uv_unloaded |= s.uv_exit_grasp and f.uv_open and f.edge_grasp and not f.uv_seated
    elif s.uv_armed:
        if not ready or not f.uv_power:
            return abort("uv_setup_interrupted")
        if time_key:
            s.uv_minutes = PRESETS[
                0 if not s.uv_minutes else (PRESETS.index(s.uv_minutes) + 1) % len(PRESETS)
            ]
        elif start_key and s.uv_minutes and not f.uv_time_pressed:
            s.uv_running = True

    progress = (
        (s.uv_opened, "open_uv"),
        (s.uv_loaded, "load_uv"),
        (s.uv_sealed, "close_uv"),
        (s.uv_armed, "uv_power_on"),
        (s.uv_minutes, "uv_time"),
        (s.uv_running or s.uv_complete, "uv_start"),
        (s.uv_complete, "uv_expose"),
        (s.uv_standby, "uv_wait"),
        (s.uv_switched_off, "uv_power_off"),
        (s.uv_reopened, "reopen_uv"),
    )
    s.phase = next((name for done, name in progress if not done), "unload_uv")
    return bool(s.uv_unloaded)
