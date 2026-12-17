"""SAPIEN adapters for the ChemLab ultrasonic bath, drying oven and spin coater."""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import sapien

from ....asset_runtime.primitives import (
    BLUE,
    actor,
    box,
)
from ....config import OVEN_RACK_SITE, OVEN_SCALE, OVEN_SIZE_M
from ....substrate_tray import (
    DEFAULT_SLOT,
    SLOTS,
    draw_glass,
    draw_nest,
    draw_tray,
    in_pocket,
    slot_pose,
)

INSTRUMENTS = {
    "slide_cleaning": ("elmasonic_s60h", "Elma Elmasonic S60H"),
    "spin_coating": ("ossila_spincoater", "Ossila Spin Coater Standard V3"),
}

# Nominal simulation speed, selected to finish near seven turns in the default cycle.
SPIN_SPEED_RAD_S = 22.594
SPIN_MIN_SPEED_RAD_S = 2.0
SPIN_SUBSTRATE_ERROR_M = 0.004
# Stock FD 56 in normal (constant set point) mode. The external experiment
# clock observes dwell, it cannot actuate a door, move a rack or start a program.
OVEN_AMBIENT_C = 25.
OVEN_TEMP_TAU_S = 2.
OVEN_TEMP_TOLERANCE_C = 1.
OVEN_DOOR_OPEN_RAD = 1.0
OVEN_DOOR_CLOSED_RAD = .05
OVEN_SAMPLE_XY_TOL_M = .008
OVEN_SAMPLE_Z_TOL_M = .002


@dataclass
class DryingOvenState:
    """Initially powered, operator-selected set point. Thermal time is compressed."""

    powered: bool = True
    setpoint_c: float = 60.
    required_s: float = 5.
    temperature_c: float = 25.
    heating_enabled: bool = False
    running: bool = False
    complete: bool = False
    process_dwell: float = 0.
    failure_reason: str = ""


def advance_drying_oven(state, dt, *, door_closed, sample_loaded):
    # BINDER FD manual §5.1. Opening the door suspends heat and fan.
    state.heating_enabled = state.powered and door_closed
    target = state.setpoint_c if state.heating_enabled else OVEN_AMBIENT_C
    dt = max(0., float(dt))
    state.temperature_c += (target - state.temperature_c) * (1 - math.exp(-dt / OVEN_TEMP_TAU_S))
    if state.complete or state.failure_reason:
        return
    if not state.heating_enabled or not sample_loaded:
        if state.running:
            state.failure_reason = "oven_cycle_interrupted"
        state.process_dwell = 0.
        state.running = False
        return
    state.running = True
    if abs(state.temperature_c - state.setpoint_c) <= OVEN_TEMP_TOLERANCE_C:
        state.process_dwell += dt
        if state.process_dwell >= state.required_s:
            state.complete = True
            state.running = False
    else:
        state.process_dwell = 0.


def _oven_door_angle(station):
    joints = station.chem.get("drying_oven", {}).get("joints", {})
    door = joints.get("door_joint")
    if door is None:
        return 0.0
    names = [joint.name for joint in station.drying_oven.get_active_joints()]
    qpos = np.asarray(station.drying_oven.get_qpos()).reshape(-1)
    return abs(float(qpos[names.index(door.name)]))


def oven_sample_pose(station):
    # rack_1 has its link origin at the oven base. Scale its 195 mm support height with the asset.
    rack = station.chem["drying_oven"]["links"]["rack_1"]
    position = (rack.pose.sp * sapien.Pose(OVEN_RACK_SITE)).p
    return sapien.Pose(position)  # Keep opposite glass edges aligned with the approach axis.


def _oven_sample_loaded(env, station):
    if station.rack_uv:
        from ....rack_route import oven_loaded

        return oven_loaded(env, station)
    sample = station.objects.get("substrate")
    if sample is None or env.is_held(sample):
        return False
    target = oven_sample_pose(station)
    sample_position = np.asarray(sample.pose.p)[0]
    target_position = np.asarray(target.p)
    if np.linalg.norm(sample_position[:2] - target_position[:2]) >= OVEN_SAMPLE_XY_TOL_M:
        return False
    if abs(float(sample_position[2] - target_position[2])) >= OVEN_SAMPLE_Z_TOL_M:
        return False
    rotation = np.asarray(sample.pose.to_transformation_matrix())[0, :3, :3]
    rack = station.chem["drying_oven"]["links"]["rack_1"]
    return bool(rotation[2, 2] > .97 and env.contact(sample, rack, threshold=.005))


def measure_drying_oven_facts(env, facts):
    s = env.station
    state = s.drying_oven_state
    if state is None:
        return
    info = s.chem["drying_oven"]
    facts.oven_door_angle = _oven_door_angle(s)
    facts.oven_door_open = facts.oven_door_angle >= OVEN_DOOR_OPEN_RAD
    facts.oven_door_closed = facts.oven_door_angle <= OVEN_DOOR_CLOSED_RAD
    facts.oven_rack_in = True
    facts.oven_sample_loaded = _oven_sample_loaded(env, s)
    facts.oven_grasp_at_shelf = bool(facts.substrate_held and _pose_near(
        s.objects["substrate"].pose.sp, oven_sample_pose(s), OVEN_SAMPLE_XY_TOL_M))
    if s.rack_uv:
        from ....rack_route import oven_seat, near

        facts.oven_grasp_at_shelf = bool(
            facts.rack_held
            and facts.rack_aligned
            and near(s.objects["slide_rack"], oven_seat(s), 0.008)
        )
    facts.oven_door_contact = any(_touch_link(env, info["links"][name])
                                  for name in ("door_handle","door","door_liner"))
    facts.oven_power_on = state.powered
    facts.oven_ready = state.heating_enabled
    facts.oven_running = state.running
    facts.oven_process_complete = state.complete
    facts.oven_temperature_c = state.temperature_c
    facts.oven_dwell = state.process_dwell
    facts.oven_failure_reason = state.failure_reason


def update_drying_oven(env, station, dt):
    if station.drying_oven_state is None:
        return
    closed = _oven_door_angle(station) <= OVEN_DOOR_CLOSED_RAD
    advance_drying_oven(station.drying_oven_state, dt, door_closed=closed,
                        sample_loaded=closed and _oven_sample_loaded(env, station))


def asset_folder(task: str) -> Path:
    from ....config import bundled_asset_root

    return bundled_asset_root() / "instruments" / INSTRUMENTS[task][0]


def articulation(scene, station, task, initial):
    folder = asset_folder(task)
    loader = scene.create_urdf_loader()
    loader.name = station.prefix + INSTRUMENTS[task][0]
    loader.fix_root_link = True
    loader.disable_self_collisions = True
    loader.set_material(0.75, 0.55, 0)
    builder = loader.parse(str(folder / "model.sim.urdf"))["articulation_builders"][0]
    if task == "slide_cleaning":
        # Basket rests on two runners inside the tank. The source basket
        # was fixed to the tank and had no load-bearing supports.
        tank = next(link for link in builder.link_builders if link.name == "tank")
        for x in (-.112, .112):
            box(tank, (.006, .05, .030), (x, 0, .1405), BLUE)
    builder.initial_pose = initial
    station.machine = builder.build(fix_root_link=True)
    links = {link.name: link for link in station.machine.get_links()}
    joints = {joint.name: joint for joint in station.machine.get_active_joints()}
    station.chem = {"folder": folder, "links": links, "joints": joints}
    station.asset_metadata = {
        "model": INSTRUMENTS[task][0],
        "display_name": INSTRUMENTS[task][1],
        "source": "MBZUAI ChemLab-Assets, revision 3b67020dcccb22e60be3235f32b39d03da5959ab",
        "license": "CC BY-NC 4.0",
        "substrate_tooling": {
            "workpiece": "25 x 25 x 2 mm bare glass",
            "tool": "PASCAL 5 x 25 x 1 mm blade inserts on custom 2F-85 adapters",
            "tray": "15 pockets A1-E3, PASCAL storage_v4 square_25-3mm pitch, adapted web",
        },
        "physics": "URDF geometry and collision proxies; process outcome is a timed task-state proxy",
    }
    if task == "slide_cleaning":
        station.asset_metadata["manipulable_parts"] = {
            "cover": {"visual": "model.glb:elma_elmasonics60h__cover + cover_handle",
                      "simulation_mass_kg": 0.45, "mass_status": "engineering estimate"},
            "basket": {"visual": "model.glb:elma_elmasonics60h__basket + bridge and seat",
                       "simulation_mass_kg": 0.35, "mass_status": "engineering estimate"},
            "substrate": {"size_mm": [25, 25, 2], "grip": "bare glass, opposed 1 mm blades on the gripper"},
        }
    station.instrument_size = ((0.331, 0.2465, 0.25) if task == "slide_cleaning"
                               else (0.171, 0.23395, 0.139873))
    for joint in joints.values():
        joint.set_drive_properties(stiffness=0, damping=0.15, force_limit=30)
    if task == "spin_coating":
        root_pose = station.machine.get_links()[0].pose.sp
        body = links["body"]
        station.chem["lid_hinge_root"] = root_pose.inv() * body.pose.sp * joints["lid_joint"].get_pose_in_parent().sp
        station.chem["handle_root"] = root_pose.inv() * links["lid_handle"].pose.sp
        station.lid = links["lid"]
        station.lid_joint = joints["lid_joint"]
        # Passive friction at the hinge, with no position target.
        station.lid_joint.set_friction(.055)
        station.lid_closed_angle = 0.0
        station.spin_joint = joints["chuck_joint"]
        station.spin_joint_index = list(joints).index("chuck_joint")
        station.chuck = links["chuck"]
        station.button = links["button_start"]
        station.button_names = tuple(f"key_menu_{i}" for i in range(10)) + ("button_start", "button_stop")
        station.button_frames["start"] = local_link_pose(station, "button_start")
        station.button_specifications["start"] = {"size_m": [0.026, 0.0085, 0.0024]}
        for i in range(10):
            key = f"key_menu_{i}"
            station.button_frames[key] = local_link_pose(station, key)
            station.button_specifications[key] = {"size_m": [0.0105, 0.0095, 0.001]}
        station.spin_joint.set_drive_properties(
            stiffness=0, damping=0.05, force_limit=.05
        )
    else:
        station.button = links["button_start"]
        station.button_names = ("button_power", "button_sweep", "button_degas", "button_start")
        station.button_frames["start"] = local_link_pose(station, "button_start")
        station.button_specifications["start"] = {"size_m": [0.026, 0.0085, 0.0024]}
        if station.rack_uv:
            from ....wash_labware import build_bath_kit

            build_bath_kit(scene, station, folder, initial)
            station.asset_metadata["substrate_tooling"]["source"] = (
                "15-slot vertical comb, E102 form factor"
            )
            parts = station.asset_metadata["manipulable_parts"]
            parts["basket"]["visual"] = "ChemLab open stainless basket"
            parts["carrier"] = {
                "simulation_mass_kg": 0.049,
                "slots": 13,
                "source": "Round carrier approximated from laboratory photographs",
            }
            parts["beaker"] = {
                "model": "Borosil 1070024",
                "size_mm": [77, 140],
                "initial_liquid": "DI water",
                "assumed_ml": 300,
                "loaded_mass_kg": 0.485,
            }
        else:
            station.basket = _basket(scene, station, folder, initial)
        station.cover = _cover(scene, station, folder, initial)
        station.lid = station.cover
    return station


def build_drying_oven(scene, station, initial):
    """Load the shared BINDER FD 56 forced-convection drying oven."""
    from ....config import bundled_asset_root

    folder = bundled_asset_root() / "instruments" / "binder_fd056"
    loader = scene.create_urdf_loader()
    loader.name = station.prefix + "binder_fd056"
    loader.scale = OVEN_SCALE
    loader.fix_root_link = True
    loader.disable_self_collisions = True
    loader.set_material(0.75, 0.55, 0)
    builder = loader.parse(str(folder / "model.urdf"))["articulation_builders"][0]
    # The imported single AABB for both side guides seals the whole chamber.
    # Split it into two side rails. The original URDF and visuals stay intact.
    parts = {b.name: b for b in builder.link_builders}
    if station.rack_uv:
        # One removable shelf is installed. No motion or resizing during a run.
        parts["rack_3"].collision_records.clear()
        parts["rack_3"].visual_records.clear()
    guides = parts["rack_ladders"]
    guides.collision_records.clear()
    for side in (-1, 1):
        guides.add_box_collision(pose=sapien.Pose(np.array([side * .197, -.052, .322]) * OVEN_SCALE),
                                 half_size=np.array([.002, .1385, .19]) * OVEN_SCALE)
    builder.initial_pose = initial
    oven = builder.build(fix_root_link=True)
    links = {link.name: link for link in oven.get_links()}
    joints = {joint.name: joint for joint in oven.get_active_joints()}
    for joint in joints.values():
        if joint.name.startswith("btn_"):
            # Physical spring return on the controller keys.
            joint.set_drive_properties(stiffness=500, damping=2, force_limit=5)
        else:
            joint.set_drive_properties(stiffness=0, damping=0, force_limit=0)
    joints["door_joint"].set_friction(.15)
    station.drying_oven = oven
    station.hotplate = oven  # compatibility alias for the provisional adapter
    station.drying_oven_state = DryingOvenState()
    station.hotplate_state = station.drying_oven_state
    oven_info = {
        "folder": folder,
        "links": links,
        "joints": joints,
    }
    station.chem["drying_oven"] = oven_info
    station.chem["hotplate"] = oven_info  # compatibility metadata alias
    station.drying_oven_metadata = {
        "model": "binder_fd056",
        "display_name": "BINDER FD 56 forced-convection drying oven",
        "source": "MBZUAI ChemLab-Assets, revision 3b67020dcccb22e60be3235f32b39d03da5959ab",
        "license": "CC BY-NC 4.0",
        "size_xyz_m": list(OVEN_SIZE_M),
        "scale": OVEN_SCALE,
        "layout_yaw_rad": 0.0,
        "rack": "Original fixed lower wire shelf",
        "physics": "Source URDF links and collision proxies; fixed-base kinematics, approximate mass distribution",
        "joint_drive": "Passive door hinge, fixed racks, no door or rack actuator.",
        "process": "Task-level forced-convection thermal dwell proxy; no CFD, humidity, evaporation or film-thickness model",
    }
    station.hotplate_metadata = station.drying_oven_metadata


def build_hotplate(scene, station, initial):
    """Compatibility entry point; the physical asset is now the FD 56 oven."""
    return build_drying_oven(scene, station, initial)


draw_square_substrate = draw_glass


def _basket(scene, station, folder, initial):
    mesh = folder / "task_parts/basket.glb"

    def draw(builder):
        # Keep the perforated GLB visible. Only the added bridge and glass
        # holder below have separate visual geometry.
        builder.add_visual_from_file(str(mesh))
        # Use the open cage dimensions in model.urdf. A centered bridge
        # carries the load without the tipping moment of the old edge grip.
        def wall(half, center):
            builder.add_box_collision(half_size=half, pose=sapien.Pose(center), density=350)

        wall((.129, .059, .0006), (0, 0, -.0006))
        for x in (-.129, .129):
            wall((.0006, .059, .038), (x, 0, .038))
        for y in (-.059, .059):
            wall((.129, .0006, .038), (0, y, .038))
            box(builder, (.012, .003, .006), (0, y, .070), BLUE)
        box(builder, (.011, .059, .003), (0, 0, .060), BLUE)
        box(builder, (.011, .008, .009), (0, 0, .069), BLUE)
        # The raised seat leaves room for the fingers between the basket
        # rim and the bridge. The rails leave 2.5 mm on each side of the glass.
        for y in (-.017, .017):
            box(builder, (.022, .002, .023), (.060, y, .023), BLUE)
        box(builder, (.0165, .014, .020), (.060, 0, .020), BLUE)
        # A low lip across the pinch axis limits sliding under acceleration.
        # Side cutouts expose the unmodified glass edge to the blades.
        for x in (.060 - .0155, .060 + .0155):
            for y in (-.010, .010):
                box(builder, (.001, .004, .00075), (x, y, .04075), BLUE)
        # Source URDF values are engineering estimates, not measured dynamics.
        builder.set_mass_and_inertia(
            .35, sapien.Pose([0, 0, .04185]),
            [.000671947791667, .003011906625, .00325141716667],
        )

    basket = actor(scene, station.prefix + "basket", draw, initial, dynamic=True)
    return basket


def _cover(scene, station, folder, initial):
    cover_mesh = folder / "task_parts/cover.glb"
    handle_mesh = folder / "task_parts/cover_handle.glb"

    def draw(builder):
        builder.add_visual_from_file(str(cover_mesh))
        builder.add_visual_from_file(
            str(handle_mesh), pose=sapien.Pose([0, 0, .0175])
        )
        # The source URDF contains a thin outer cover plate plus a thicker
        # inner collision volume.  The latter starts too low for a free dynamic
        # actor: at cover_home_pose() it penetrates the fixed rim by several
        # millimetres and the solver ejects the cover on the first step.  Keep
        # the visual at the ChemLab frame and use the thin source-like plate
        # as the seated support proxy instead.
        builder.add_box_collision(
            pose=sapien.Pose([0, 0, .0121]),
            half_size=(.1515, .087, .0006),
            density=900,
        )
        # Retain the source inner body proxy for robust grasp contact, but
        # lift it above its original joint-frame location.  The original
        # z=.008 proxy is correct for a constrained URDF cover and penetrates
        # the rim when the cover is a free actor; z=.0141 leaves a small
        # settling clearance while preserving the cover's graspable body.
        builder.add_box_collision(
            pose=sapien.Pose([0, 0, .0141]),
            half_size=(.144, .0695, .0035),
            density=900,
        )
        builder.add_box_collision(
            pose=sapien.Pose([0, 0, .0177]), half_size=(.04, .01, .005), density=350
        )
        # The source asset marks this as an engineering estimate, not a measured mass.
        builder.set_mass_and_inertia(
            .45, sapien.Pose([0, 0, .0086]),
            [.0011906715, .003536859, .0047224875],
        )

    return actor(scene, station.prefix + "cover", draw, initial, dynamic=True)


def cover_home_pose(station):
    return station.machine.get_links()[0].pose.sp * sapien.Pose([0, 0, .256])


def cover_rest_pose(station):
    point = np.asarray(station.world(station.layout["cover_rest"]), dtype=float)
    point[2] -= .0045
    return sapien.Pose(point)


def build_task_station(scene, station, task, initial):
    from ....asset_runtime.primitives import actor

    station.task = task
    station._layout_reset = reset_station
    articulation(scene, station, task, initial)
    if station.rack_uv and task == "spin_coating":
        from ....uv_ozone import build_uv

        build_uv(scene, station, initial)
    # A loaded carrier goes in the wash-side oven. The old, single-glass
    # workflow has its oven on the coating bench instead.
    oven_task = "slide_cleaning" if station.rack_uv else "spin_coating"
    if task == oven_task:
        build_drying_oven(scene, station, initial)
        station.asset_metadata["auxiliary_instrument"] = station.drying_oven_metadata

    for name in ("source_rack", "target_rack"):
        if station.rack_uv and name == "source_rack" and task == "slide_cleaning":
            from ....wash_labware import draw_stock

            station.fixtures[name] = actor(scene, station.prefix + name, draw_stock, initial)
        elif name == "source_rack" and station.upstream is not None:
            station.fixtures[name] = station.upstream.fixtures["target_rack"]
        else:
            station.fixtures[name] = actor(scene, station.prefix + name, draw_tray, initial)
    if task == "slide_cleaning":
        # The old five-long-slide carrier could not be transferred into the
        # square Ossila chuck.  Keep the legacy key as an alias, but make the
        # manipulated object the shared 25 mm square substrate.
        station.objects["substrate"] = actor(
            scene, station.prefix + "substrate", draw_square_substrate, initial, dynamic=True
        )
        if not station.rack_uv:
            station.objects["slide_rack"] = station.objects["substrate"]
        station.stock = {
            slot: actor(scene, station.prefix + f"blank_{i:02d}", draw_glass, initial, dynamic=True)
            for i, slot in enumerate((k for k in SLOTS if k != DEFAULT_SLOT), 1)
        }
        station.objects["basket"] = station.basket
        station.objects["cover"] = station.cover
        if station.rack_uv:
            # Restrict speculative contacts to the millimetre scale of the
            # thin gaps. No rest offsets or collision pair filters are changed.
            for obj in [
                station.fixtures["source_rack"],
                *station.stock.values(),
                *station.objects.values(),
            ]:
                for shape in obj._bodies[0].collision_shapes:
                    shape.contact_offset = 0.0006
    else:
        if station.upstream is None:
            station.objects["substrate"] = actor(
                scene, station.prefix + "substrate", draw_square_substrate, initial, dynamic=True
            )
        else:
            station.objects["substrate"] = station.upstream.objects["substrate"]

        from ....film_visual import FilmVisual
        station.coating_visual = FilmVisual(station.objects["substrate"])

        from ....beaker_asset import draw_precursor_beaker as precursor
        from ....config import bundled_asset_root
        from ....pipette_asset import pipette_stand
        from ....pipette_mechanics import build_hand_pipette

        # Original IKA Plate (RCT digital) 135 mm heating surface. No stir bar.
        # Operator-preheated plate is a boundary condition, not remotely commanded.
        loader = scene.create_urdf_loader()
        loader.name = station.prefix + "ika_plate_rctdigital"
        loader.fix_root_link = True
        loader.disable_self_collisions = True
        path = bundled_asset_root() / "instruments" / "ika_plate_rctdigital" / "model.urdf"
        builder = loader.parse(str(path))["articulation_builders"][0]
        builder.initial_pose = initial
        plate = builder.build(fix_root_link=True)
        station.chem["ika"] = plate
        station.fixtures["anneal_plate"] = plate.links_map["heating_plate"]
        station.fixtures["precursor"] = actor(scene, station.prefix + "precursor", precursor, initial)
        station.fixtures["pipette"] = actor(scene, station.prefix + "stand_pipette", pipette_stand, initial)
        build_hand_pipette(scene, station, initial)
        station.fixtures["handover"] = actor(scene, station.prefix + "handover", draw_nest, initial)
    return station


def reset_station(station, layout):
    station.layout = layout
    station.machine.set_root_pose(sapien.Pose(station.world(layout["instrument"])))
    if station.drying_oven is not None:
        drying_oven_xy = layout.get("drying_oven", layout.get("hotplate"))
        station.drying_oven.set_root_pose(sapien.Pose(
            station.world(drying_oven_xy)
        ))
        oven_qpos = np.zeros(len(station.drying_oven.get_active_joints()), dtype=np.float32)
        station.drying_oven.set_qpos(oven_qpos)
        station.drying_oven.set_qvel(oven_qpos)
        station.drying_oven_state = DryingOvenState()
        station.hotplate_state = station.drying_oven_state
        station.chem["drying_oven"].pop("previous_panel_contacts", None)
    qpos = np.zeros(len(station.machine.get_active_joints()), dtype=np.float32)
    for name, fixture in station.fixtures.items():
        if name == "source_rack" and station.upstream is not None:
            continue  # Only the upstream bench places the shared tray at reset.
        if name == "pipette":
            from ....pipette_mechanics import HOLDER_Q
            fixture.set_pose(sapien.Pose(station.world(layout[name]),HOLDER_Q))
        elif name == "anneal_plate":
            ika = station.chem["ika"]
            ika.set_root_pose(sapien.Pose(station.world(layout[name])))
            zeros = np.zeros(len(ika.get_active_joints()), dtype=np.float32)
            ika.set_qpos(zeros)
            ika.set_qvel(zeros)
        else:
            fixture.set_pose(sapien.Pose(station.world(layout[name])))
    if station.task == "spin_coating":
        qpos[list(station.chem["joints"]).index("lid_joint")] = 0
        qpos[station.spin_joint_index] = 0
    station.machine.set_qpos(qpos)
    if station.task == "spin_coating":
        root_pose = station.machine.get_links()[0].pose.sp
        station.chem["lid_hinge_root"] = (
            root_pose.inv() * station.chem["links"]["body"].pose.sp
            * station.chem["joints"]["lid_joint"].get_pose_in_parent().sp
        )
        station.chem["handle_root"] = (
            root_pose.inv() * station.chem["links"]["lid_handle"].pose.sp
        )
    station.machine.set_qvel(np.zeros_like(qpos))
    for joint in station.machine.get_active_joints():
        joint.set_drive_target(0)
    if station.task == "spin_coating":
        station.spin_joint.set_drive_properties(
            stiffness=0, damping=0.05, force_limit=.05
        )
        station.coating_visual.reset()
        station.power_on = True
        station.spin_angle = 0.0
        station.substrate_follow_relative = None
        station.substrate_follow_error = 0.0
        station.substrate_following = False
        station.chem["previous_menu_contacts"] = {
            f"key_menu_{i}": False for i in range(10)
        }
    seen_objects = set()
    for obj in station.objects.values():
        if station.upstream is not None and obj is station.objects["substrate"]:
            continue
        if id(obj) in seen_objects or obj is station.objects.get("pipette"):
            continue
        seen_objects.add(id(obj))
        obj.set_linear_velocity(np.zeros((1, 3)))
        obj.set_angular_velocity(np.zeros((1, 3)))
    if station.task == "slide_cleaning" and station.rack_uv:
        from ....rack_route import reset_wash

        reset_wash(station)
    elif station.task == "slide_cleaning":
        station.objects["substrate"].set_pose(slot_pose(station.fixtures["source_rack"], station.stock_slot))
        for slot, blank in station.stock.items():
            blank.set_pose(slot_pose(station.fixtures["source_rack"], slot))
            blank.set_linear_velocity(np.zeros((1,3)))
            blank.set_angular_velocity(np.zeros((1,3)))
        station.basket.set_pose(sapien.Pose(station.world(np.asarray(layout["basket_rest"]) + [0, 0, .0012])))
        station.cover.set_pose(cover_home_pose(station))
    else:
        if station.upstream is None:
            station.objects["substrate"].set_pose(slot_pose(station.fixtures["source_rack"]))
        from ....pipette_mechanics import reset_hand_pipette
        reset_hand_pipette(station)
        if station.rack_uv:
            from ....uv_ozone import reset_uv
            reset_uv(station)
    station.lid_locked = False
    station._cleaning_loaded = station._spin_config_taps = 0


def local_link_pose(station, name):
    base = station.machine.get_links()[0].pose.sp
    return base.inv() * station.chem["links"][name].pose.sp


def link_world_pose(station, name):
    return station.chem["links"][name].pose.sp


def basket_substrate_pose(station):
    """Bottom center of the glass resting on the raised basket seat."""
    return station.basket.pose.sp * sapien.Pose([.060, 0, .040])


def bath_basket_pose(station):
    """Runner top at 170.5 mm plus the 1.2 mm basket floor."""
    return station.chem["links"]["tank"].pose.sp * sapien.Pose([0, 0, .1717])


def cleaning_facts(env, facts):
    s, state = env.station, env.task_state
    plate = s.objects["substrate"]
    basket = s.basket
    cover = s.cover
    bath = s.chem["links"]["tank"]
    facts.rack_in_basket = (
        _pose_near(plate.pose.sp, basket_substrate_pose(s), .006)
        and env.contact(plate, basket, threshold=.005)
    )
    facts.basket_in_bath = (
        _pose_near(basket.pose.sp, bath_basket_pose(s), .010)
        and env.contact(basket, bath)
    )
    facts.basket_on_table = (
        _pose_near(basket.pose.sp, env.target_position("basket_table"), .010)
        and env.contact(basket, s.furniture[0])
    )
    facts.cover_open = (
        _pose_near(cover.pose.sp, cover_rest_pose(s), .012)
        and env.contact(cover, s.furniture[0])
        and not env.is_held(cover)
    )
    facts.cover_closed = (
        _pose_near(cover.pose.sp, cover_home_pose(s), .012)
        and (env.contact(cover, bath) or env.contact(cover, s.chem["links"]["rim"]))
        and not env.is_held(cover)
    )
    facts.button_contact = _touch_link(env, s.chem["links"]["button_start"])
    # Keep the shared release, velocity and drop checks from measure_facts.
    facts.cleaned = state.has_cleaned
    facts.substrate_at_input = in_pocket(env, plate, s.fixtures["source_rack"], s.stock_slot)
    facts.substrate_target = in_pocket(env, plate, s.fixtures["target_rack"])
    facts.carrier_target = facts.substrate_target
    # A released glass can still be bracketed by the fingers. Require both
    # tool centers to clear the 25 mm glass before starting the settle timer.
    facts.grippers_clear = all(
        np.linalg.norm(agent.tcp.pose.sp.p - plate.pose.sp.p) > .080
        for agent in env.active_agents
    )

    if s.shared_output:
        # Both wash arms must retreat on their own side, freeing the shared work volume.
        boundary = s.fixtures["target_rack"].pose.sp.p[0]
        right = env.active_agents[1].robot
        facts.grippers_clear &= (all(
            float(agent.tcp.pose.sp.p[0]) < boundary - .47 for agent in env.active_agents
        ) and float(right.links_map["forearm_link"].pose.sp.p[0]) < -.92
            and float(np.linalg.norm(np.asarray(right.get_qvel())[0, :6])) < .04)

    if state.running and facts.basket_in_bath and facts.rack_in_basket:
        facts.cleaned = state.run_dwell >= state.run_required


def spin_facts(env, facts):
    s = env.station
    plate = s.objects["substrate"]
    qpos = np.asarray(s.machine.get_qpos()).reshape(-1)
    qvel = np.asarray(s.machine.get_qvel()).reshape(-1)
    lid_angle = float(qpos[list(s.chem["joints"]).index("lid_joint")])
    facts.lid_open = lid_angle > 1.20
    facts.lid_closed = lid_angle < .08
    chuck = s.chem["links"]["chuck"]
    target = chuck.pose.sp * sapien.Pose([0, 0, .003])
    position_error = float(np.linalg.norm(np.asarray(plate.pose.p)[0] - target.p))
    facts.face_up = bool(plate.pose.sp.to_transformation_matrix()[2, 2] > .97)
    local = chuck.pose.sp.inv() * plate.pose.sp
    facts.substrate_on_chuck = bool(facts.face_up and position_error < .001
            and abs(local.p[2] - .003) < .0004 and env.contact(plate, chuck, threshold=.002))
    facts.loaded = facts.substrate_on_chuck
    facts.substrate_held = env.is_held(plate)
    facts.released = not facts.substrate_held
    facts.stable = bool(np.linalg.norm(np.asarray(plate.linear_velocity)[0]) < .025
                        and np.linalg.norm(np.asarray(plate.angular_velocity)[0]) < .25)
    facts.grippers_clear = all(np.linalg.norm(arm.tcp.pose.sp.p - plate.pose.sp.p) > .08
                          for arm in env.active_agents)
    facts.power_on = bool(s.power_on)
    facts.start_contact = _touch_link(env, s.chem["links"]["button_start"])
    facts.button_contact = facts.start_contact
    facts.stop_contact = _touch_link(env, s.chem["links"]["button_stop"])
    menu_contacts = {
        f"key_menu_{i}": _touch_link(env, s.chem["links"][f"key_menu_{i}"])
        for i in range(10)
    }
    previous = s.chem.setdefault(
        "previous_menu_contacts", {key: False for key in menu_contacts}
    )
    facts.menu_key_edges = tuple(
        key for key, contact in menu_contacts.items()
        if contact and not previous.get(key, False)
    )
    previous.update(menu_contacts)
    facts.menu_contact = any(menu_contacts.values())

    if not env.task_state.running:
        s.substrate_follow_relative = None
    if facts.substrate_on_chuck and facts.released and s.substrate_follow_relative is None:
        s.substrate_follow_relative = chuck.pose.sp.inv() * plate.pose.sp
    if s.substrate_follow_relative is not None and facts.released:
        expected = chuck.pose.sp * s.substrate_follow_relative
        s.substrate_follow_error = float(
            np.linalg.norm(np.asarray(plate.pose.p)[0] - expected.p)
        )
        facts.substrate_follow_error = s.substrate_follow_error
        # A stationary plate centered on a spinning chuck has low translation
        # error too. Check angular agreement as well as the center position.
        facts.chuck_alignment = abs(float(np.dot(expected.q, plate.pose.sp.q)))
        facts.substrate_following = (s.substrate_follow_error < SPIN_SUBSTRATE_ERROR_M
                                     and facts.chuck_alignment > .998)
    else:
        s.substrate_follow_error = position_error
        facts.substrate_follow_error = s.substrate_follow_error
        facts.substrate_following = False

    chuck_speed = abs(float(qvel[s.spin_joint_index]))
    s.spin_angle = float(qpos[s.spin_joint_index])
    facts.chuck_angle = s.spin_angle
    facts.chuck_speed = chuck_speed
    facts.chuck_motion_valid = chuck_speed >= SPIN_MIN_SPEED_RAD_S
    facts.rotor_stopped = chuck_speed < 0.05

    pipette = s.objects["pipette"]
    held = env.is_held(pipette)
    facts.pipette_returned = bool(env.close_to(pipette, env.target_position("pipette"))
                                  and env.contact(pipette, s.fixtures["pipette"]) and not held)
    from ....beaker_asset import PRECURSOR_LEVEL
    from ....pipette_asset import PIPETTE_TIP_LOCAL
    facts.pipette_held = held
    facts.plunger_m = float(s.chem["pipette_tool"].get_qpos()[0,0])
    facts.plunger_contact = _touch_link(env, s.chem["pipette_button"])
    tip = (pipette.pose.sp * sapien.Pose(PIPETTE_TIP_LOCAL)).p
    delta = tip - s.world(s.layout["precursor"])
    facts.pipette_at_source = bool(held and np.linalg.norm(delta[:2]) < .011
                                   and PRECURSOR_LEVEL - .006 < delta[2] < PRECURSOR_LEVEL
                                   and pipette.pose.sp.to_transformation_matrix()[2,2] > .99)
    tip_local = (plate.pose.sp.inv() * sapien.Pose(tip)).p
    facts.tip_over_sample = bool(held and np.linalg.norm(tip_local[:2]) < .008
                                 and .010 < tip_local[2] < .043)
    facts.tip_immersed = facts.pipette_at_source
    facts.tip_over_slide = facts.tip_over_sample
    facts.substrate_at_input = in_pocket(env, plate, s.fixtures["source_rack"])
    facts.substrate_target = in_pocket(env, plate, s.fixtures["target_rack"], s.output_slot)
    facts.on_anneal_plate = bool(env.close_to(plate, env.target_position("anneal_plate"),
                                             xy=.008, z=.002)
                                 and env.contact(plate, s.fixtures["anneal_plate"]))
    facts.dropped = min(float(plate.pose.p[0, 2].item()), float(pipette.pose.p[0, 2].item())) < .68


def update_mechanism(station, state):
    if station.task == "spin_coating":
        # Hinged lid uses gravity and bearing friction only. The actual motor
        # turns the recessed chuck. No drive or weld exists between chuck and glass.
        joint = station.spin_joint
        joint.set_drive_velocity_target(
            SPIN_SPEED_RAD_S if state.running and station.power_on else 0.0
        )


def _touch_link(env, link):
    return any(env.contact(finger, link) for arm in env.active_agents
               for finger in (arm.finger1_link, arm.finger2_link))


def _near(a, b, xy, z):
    pa, pb = np.asarray(a.pose.p)[0], np.asarray(b.pose.p)[0]
    return np.linalg.norm(pa[:2] - pb[:2]) < xy and abs(pa[2] - pb[2]) < z


def _pose_near(actual, target, tolerance):
    delta = np.asarray(actual.p) - np.asarray(target.p)
    upright = actual.to_transformation_matrix()[2, 2] > .97
    return np.linalg.norm(delta) < tolerance and upright
