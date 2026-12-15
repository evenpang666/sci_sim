"""SAPIEN adapters for the ChemLab ultrasonic bath, drying oven and spin coater."""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import sapien

<<<<<<< HEAD
from ....asset_runtime.primitives import BLUE, DARK, ORANGE, WHITE, actor, box, cylinder
=======
from ....asset_runtime.primitives import BLUE, WHITE, actor, box
from ....resources.bundled_assets.labware.geometry import SUBSTRATE_RACK_SUBSTRATE_Z
from ....resources.bundled_assets.labware.model import (
    draw_pipette_stand,
    draw_rack,
    draw_substrate_rack,
)
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b

INSTRUMENTS = {
    "slide_cleaning": ("elmasonic_s60h", "Elma Elmasonic S60H"),
    "spin_coating": ("ossila_spincoater", "Ossila Spin Coater Standard V3"),
}

SPIN_SPEED_RAD_S = 24.0
SPIN_MIN_SPEED_RAD_S = 2.0
SPIN_SUBSTRATE_ERROR_M = 0.004
PIPETTE_MODEL_SCALE = 0.125
PIPETTE_REST_HEIGHT = 0.069
PIPETTE_REST_QUATERNION = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
# The downloaded model's long axis is local Y; its disposable tip is toward
# local -Y.  The actor pose rotates that axis onto world X while resting on
# the two-saddle stand.
PIPETTE_TIP_LOCAL = np.array([0.0, -0.135, 0.0])

# The cleaning/drying/coating workflow uses one shared drying-oven asset in
# both task scenes.  These values are deliberately explicit task-level
# assumptions rather than claims about calibrated heat transfer or drying
# kinetics.  80 °C is a conservative water-rinse drying default; callers
# should replace it when the cleaning liquid and substrate tolerance are known.
OVEN_AMBIENT_C = 25.0
OVEN_AMBIENT_PRESSURE_KPA = 101.3
OVEN_DEFAULT_SETPOINT_C = 80.0
OVEN_DEFAULT_REQUIRED_S = 5.0
OVEN_DEFAULT_TARGET_PRESSURE_KPA = 5.0
OVEN_TEMP_TAU_S = 2.0
OVEN_PRESSURE_TAU_S = 1.5
OVEN_TEMP_TOLERANCE_C = 1.0
OVEN_PRESSURE_TOLERANCE_KPA = 0.75
OVEN_DOOR_OPEN_RAD = 0.90
OVEN_DOOR_CLOSED_RAD = 0.05
OVEN_SAMPLE_XY_TOL_M = 0.035
OVEN_SAMPLE_Z_TOL_M = 0.012
# The source asset exposes four aggregate control-button collision regions.
# The outer regions are used as a task adapter for Stop and Start; the full
# five-key RD4 protocol remains outside this task-level integration.
OVEN_STOP_BUTTON_X_MAX = -0.022
OVEN_START_BUTTON_X_MIN = 0.026


@dataclass
class DryingOvenState:
    """Minimal process state for the shared forced-convection oven adapter."""

    powered: bool = True
    pump_connected: bool = False
    configured: bool = False
    running: bool = False
    complete: bool = False
    failed: bool = False
    failure_reason: str = ""
    setpoint_c: float = OVEN_DEFAULT_SETPOINT_C
    target_pressure_kpa: float = OVEN_AMBIENT_PRESSURE_KPA
    required_s: float = OVEN_DEFAULT_REQUIRED_S
    vacuum_required: bool = False
    temperature_c: float = OVEN_AMBIENT_C
    pressure_kpa: float = OVEN_AMBIENT_PRESSURE_KPA
    process_dwell: float = 0.0


# Compatibility for callers that imported the provisional hotplate adapter.
HotplateState = DryingOvenState


def _oven_fail(state, reason):
    state.failed = True
    state.running = False
    state.failure_reason = reason


def configure_drying_oven(
    station,
    *,
    setpoint_c=OVEN_DEFAULT_SETPOINT_C,
    duration_s=OVEN_DEFAULT_REQUIRED_S,
    vacuum_required=False,
    target_pressure_kpa=OVEN_DEFAULT_TARGET_PRESSURE_KPA,
):
    """Configure the task-level thermal/vacuum process proxy."""
    state = station.drying_oven_state
    if state.running:
        raise RuntimeError("drying_oven_running")
    if not 0.0 < float(duration_s):
        raise ValueError("drying_oven_duration_must_be_positive")
    if not 0.0 <= float(setpoint_c) <= 240.0:
        raise ValueError("drying_oven_setpoint_out_of_range")
    if vacuum_required and not state.pump_connected:
        raise RuntimeError("drying_oven_vacuum_pump_missing")
    state.configured = True
    state.complete = False
    state.failed = False
    state.failure_reason = ""
    state.setpoint_c = float(setpoint_c)
    state.required_s = float(duration_s)
    state.vacuum_required = bool(vacuum_required)
    state.target_pressure_kpa = (
        float(target_pressure_kpa) if vacuum_required else OVEN_AMBIENT_PRESSURE_KPA
    )
    state.process_dwell = 0.0


def start_drying_oven(station, *, door_closed, sample_loaded):
    """Request a run after checking the physical task preconditions."""
    state = station.drying_oven_state
    if not state.powered:
        state.failure_reason = "drying_oven_power_off"
        return False
    if state.failed:
        state.failure_reason = "drying_oven_fault_latched"
        return False
    if not state.configured:
        state.failure_reason = "drying_oven_not_configured"
        return False
    if not door_closed:
        state.failure_reason = "drying_oven_door_open"
        return False
    if not sample_loaded:
        state.failure_reason = "drying_oven_sample_missing"
        return False
    state.running = True
    state.complete = False
    state.process_dwell = 0.0
    state.failure_reason = ""
    return True


def stop_drying_oven(station, reason="drying_oven_stopped"):
    """Stop a run and optionally latch a task-visible failure."""
    state = station.drying_oven_state
    was_running = state.running
    state.running = False
    if reason and was_running:
        _oven_fail(state, reason)
    elif not state.failed:
        state.failure_reason = "drying_oven_stop_idle"


def set_drying_oven_power(station, enabled):
    """Set mains state; removing power aborts a running process."""
    state = station.drying_oven_state
    state.powered = bool(enabled)
    if not state.powered and state.running:
        _oven_fail(state, "drying_oven_power_lost_during_run")


def set_drying_oven_pump(station, connected):
    """Attach/detach the external pump represented by the host boundary."""
    state = station.drying_oven_state
    state.pump_connected = bool(connected)
    if state.running and state.vacuum_required and not state.pump_connected:
        _oven_fail(state, "drying_oven_vacuum_pump_lost")


def advance_drying_oven(state, dt, *, door_closed, sample_loaded):
    """Advance the deterministic process proxy and enforce run interlocks."""
    if not state.running:
        return
    if not state.powered:
        _oven_fail(state, "drying_oven_power_lost_during_run")
        return
    if not door_closed:
        _oven_fail(state, "drying_oven_door_open_during_run")
        return
    if not sample_loaded:
        _oven_fail(state, "drying_oven_sample_removed_during_run")
        return
    if state.vacuum_required and not state.pump_connected:
        _oven_fail(state, "drying_oven_vacuum_pump_lost")
        return

    dt = max(0.0, float(dt))
    temp_alpha = 1.0 - math.exp(-dt / OVEN_TEMP_TAU_S)
    state.temperature_c += (state.setpoint_c - state.temperature_c) * temp_alpha
    if state.vacuum_required:
        pressure_alpha = 1.0 - math.exp(-dt / OVEN_PRESSURE_TAU_S)
        state.pressure_kpa += (state.target_pressure_kpa - state.pressure_kpa) * pressure_alpha
    else:
        state.pressure_kpa = OVEN_AMBIENT_PRESSURE_KPA

    temperature_ready = abs(state.temperature_c - state.setpoint_c) <= OVEN_TEMP_TOLERANCE_C
    pressure_ready = (
        not state.vacuum_required
        or abs(state.pressure_kpa - state.target_pressure_kpa) <= OVEN_PRESSURE_TOLERANCE_KPA
    )
    if temperature_ready and pressure_ready:
        state.process_dwell += dt
    else:
        state.process_dwell = 0.0
    if state.process_dwell >= state.required_s:
        state.running = False
        state.complete = True


def _oven_door_angle(station):
    joints = station.chem.get("drying_oven", {}).get("joints", {})
    door = joints.get("door_joint")
    if door is None:
        return 0.0
    names = [joint.name for joint in station.drying_oven.get_active_joints()]
    qpos = np.asarray(station.drying_oven.get_qpos()).reshape(-1)
    return abs(float(qpos[names.index(door.name)]))


def _oven_sample_pose(station):
    rack = station.chem["drying_oven"]["links"].get("rack_1")
    if rack is None:
        root = station.drying_oven.get_links()[0].pose.sp
        return root * sapien.Pose([0.0, -0.05, 0.196])
    # The substrate is placed on the lower rack.  This is an interaction
    # point, not a claim that every load must use this exact rack.
    return rack.pose.sp * sapien.Pose([0.0, 0.0, 0.007])


def _oven_sample_loaded(env, station):
    sample = station.objects.get("substrate")
    if sample is None or env.is_held(sample):
        return False
    target = _oven_sample_pose(station)
    sample_position = np.asarray(sample.pose.p)[0]
    target_position = np.asarray(target.p)
    if np.linalg.norm(sample_position[:2] - target_position[:2]) >= OVEN_SAMPLE_XY_TOL_M:
        return False
    if abs(float(sample_position[2] - target_position[2])) >= OVEN_SAMPLE_Z_TOL_M:
        return False
    rotation = np.asarray(sample.pose.to_transformation_matrix())[0, :3, :3]
    return bool(rotation[2, 2] > 0.96 and np.linalg.norm(np.asarray(sample.linear_velocity)[0]) < .05)


def _oven_control_contact(env, link, x_predicate):
    """Return whether a robot finger touches a local x-region of a link."""
    if link is None:
        return False
    finger_entities = {
        agent.finger1_link._bodies[0].entity
        for agent in env.active_agents
    }
    finger_entities.update(
        agent.finger2_link._bodies[0].entity
        for agent in env.active_agents
    )
    link_entity = link._bodies[0].entity
    inverse = np.linalg.inv(np.asarray(link.pose.to_transformation_matrix())[0])
    for contact in env.scene.get_contacts():
        entities = {body.entity for body in contact.bodies}
        if link_entity not in entities or not entities.intersection(finger_entities):
            continue
        for point in contact.points:
            position = getattr(point, "position", None)
            if position is None:
                continue
            local = inverse @ np.r_[np.asarray(position).reshape(-1)[:3], 1.0]
            if x_predicate(float(local[0])):
                return True
    return False


def _oven_panel_edges(env, station):
    links = station.chem["drying_oven"]["links"]
    # The real FD 56 uses the R4 controller rather than separate Start/Stop
    # keys.  These two contacts are task-level adapter hooks only; the full
    # controller protocol remains outside the current expert trajectory.
    start_contact = _touch_link(env, links.get("btn_ok"))
    stop_contact = _touch_link(env, links.get("btn_back"))
    previous = station.chem["drying_oven"].setdefault(
        "previous_panel_contacts", {"start": False, "stop": False}
    )
    start_edge = start_contact and not previous["start"]
    stop_edge = stop_contact and not previous["stop"]
    previous.update(start=start_contact, stop=stop_contact)
    return start_contact, stop_contact, start_edge, stop_edge


def measure_drying_oven_facts(env, facts):
    """Expose shared drying-oven facts for either workflow stage."""
    station = env.station
    state = station.drying_oven_state
    door_angle = _oven_door_angle(station)
    start_contact, stop_contact, start_edge, stop_edge = _oven_panel_edges(env, station)
    facts.oven_door_open = door_angle >= OVEN_DOOR_OPEN_RAD
    facts.oven_door_closed = door_angle <= OVEN_DOOR_CLOSED_RAD
    facts.oven_sample_loaded = _oven_sample_loaded(env, station)
    facts.oven_power_on = bool(state.powered)
    facts.oven_pump_connected = bool(state.pump_connected)
    facts.oven_start_contact = start_contact
    facts.oven_stop_contact = stop_contact
    facts.oven_start_edge = start_edge
    facts.oven_stop_edge = stop_edge
    if start_edge:
        start_drying_oven(
            station,
            door_closed=facts.oven_door_closed,
            sample_loaded=facts.oven_sample_loaded,
        )
    if stop_edge and state.running:
        # A valid Stop press is a fault during a run; an idle Stop edge is
        # observable but does not poison the next configured run.
        _oven_fail(state, "drying_oven_stop_pressed_during_run")
    facts.oven_ready = bool(
        state.powered and state.configured and facts.oven_door_closed
        and facts.oven_sample_loaded and not state.failed
    )
    facts.oven_running = bool(state.running)
    facts.oven_process_complete = bool(state.complete)
    facts.oven_temperature_c = float(state.temperature_c)
    facts.oven_pressure_kpa = float(state.pressure_kpa)
    facts.oven_failure_reason = state.failure_reason

    # Keep old field names populated for external callers that have not yet
    # migrated from the provisional hotplate adapter.
    for name, value in {
        "hotplate_sample_loaded": facts.oven_sample_loaded,
        "hotplate_power_on": facts.oven_power_on,
        "hotplate_start_contact": facts.oven_start_contact,
        "hotplate_start_edge": facts.oven_start_edge,
        "hotplate_stop_contact": facts.oven_stop_contact,
        "hotplate_stop_edge": facts.oven_stop_edge,
        "hotplate_ready": facts.oven_ready,
        "hotplate_running": facts.oven_running,
        "hotplate_process_complete": facts.oven_process_complete,
        "hotplate_temperature_c": facts.oven_temperature_c,
        "hotplate_setpoint_c": float(state.setpoint_c),
        "hotplate_failure_reason": facts.oven_failure_reason,
    }.items():
        setattr(facts, name, value)


def update_drying_oven(env, station, dt):
    """Advance the shared oven proxy without coupling it to task success."""
    if station.drying_oven_state is None:
        return
    door_closed = _oven_door_angle(station) <= OVEN_DOOR_CLOSED_RAD
    sample_loaded = _oven_sample_loaded(env, station)
    advance_drying_oven(
        station.drying_oven_state,
        dt,
        door_closed=door_closed,
        sample_loaded=sample_loaded,
    )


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
    if task == "elmasonic_cleaning":
        # Basket rests on two runners inside the tank. The source basket
        # was fixed to the tank and had no load-bearing supports.
        tank = next(link for link in builder.link_builders if link.name == "tank")
        for x in (-.112, .112):
            box(tank, (.006, .05, .030), (x, 0, .1405), BLUE)
    if task == "ossila_coating":
        # A thin chuck pad supports the whole substrate above the 0.8 mm
        # raised lip, avoiding an edge-only contact on a recess marker.
        chuck = next(link for link in builder.link_builders if link.name == "chuck")
        cylinder(chuck, .011, .0006, (0, 0, .0036), BLUE)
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
        "physics": "URDF geometry and collision proxies; process outcome is a timed task-state proxy",
    }
    if task == "slide_cleaning":
        station.asset_metadata["manipulable_parts"] = {
            "cover": {"visual": "model.glb:elma_elmasonics60h__cover + cover_handle",
                      "simulation_mass_kg": 0.45, "mass_status": "engineering estimate"},
            "basket": {"visual": "model.glb:elma_elmasonics60h__basket",
                       "simulation_mass_kg": 0.35, "mass_status": "engineering estimate"},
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
        # A passive end detent holds the open glass lid against gravity.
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
            stiffness=0, damping=0.05, force_limit=30
        )
    else:
        station.button = links["button_start"]
        station.button_names = ("button_power", "button_sweep", "button_degas", "button_start")
        station.button_frames["start"] = local_link_pose(station, "button_start")
        station.button_specifications["start"] = {"size_m": [0.026, 0.0085, 0.0024]}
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
    loader.fix_root_link = True
    loader.disable_self_collisions = True
    loader.set_material(0.75, 0.55, 0)
    builder = loader.parse(str(folder / "model.urdf"))["articulation_builders"][0]
    builder.initial_pose = initial
    oven = builder.build(fix_root_link=True)
    links = {link.name: link for link in oven.get_links()}
    joints = {joint.name: joint for joint in oven.get_active_joints()}
    for joint in joints.values():
        # Keep the door and controller keys at their reset pose until a
        # dedicated oven expert trajectory is enabled.  The state adapter
        # still exposes the door and panel contacts for that future pass.
        joint.set_drive_properties(stiffness=20, damping=2, force_limit=5)
        joint.set_drive_target(0)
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
        "size_xyz_m": [0.560324, 0.565404, 0.625602],
        "layout_yaw_rad": 0.0,
        "rack": "rack_1 lower rack, interaction point only",
        "physics": "Source URDF links and collision proxies; fixed-base kinematics, approximate mass distribution",
        "joint_drive": "Door/controller joints reset-stabilized; dedicated expert door/panel trajectory not yet validated",
        "process": "Task-level forced-convection thermal dwell proxy; no CFD, humidity, evaporation or film-thickness model",
    }
    station.hotplate_metadata = station.drying_oven_metadata


def build_hotplate(scene, station, initial):
    """Compatibility entry point; the physical asset is now the FD 56 oven."""
    return build_drying_oven(scene, station, initial)


def draw_square_substrate(builder):
    """25 mm square substrate shared by Elmasonic and Ossila scenes."""
    box(builder, (.0125, .0125, .001), (0, 0, .001),
        (0.45, 0.62, 0.74, 1), density=2200)


def draw_cleaning_carrier(builder):
    """Compact, graspable slide carrier sized to fit the ChemLab bath basket."""
    for y in (-.014, .014):
        box(builder, (.032, .002, .002), (0, y, .002), WHITE, density=350)
    for x in (-.030, .030):
        box(builder, (.002, .014, .002), (x, 0, .002), WHITE, density=350)
    for x in (-.018, -.009, 0, .009, .018):
        box(builder, (.0007, .012, .030), (x, 0, .034), (.72, .89, .93, .38), density=2200)
        box(builder, (.001, .014, .002), (x, 0, .005), WHITE, density=350)
    for x in (-.030, .030):
        box(builder, (.002, .005, .034), (x, 0, .037), BLUE, density=350)
    box(builder, (.032, .006, .005), (0, 0, .070), BLUE, density=350)


def _basket(scene, station, folder, initial):
    mesh = folder / "task_parts/basket.glb"

    def draw(builder):
        # The ChemLab GLB is the single source of truth for the visible basket.
        # Do not use box() here: box() deliberately creates both a collision
        # shape and a visible procedural mesh, which used to overlay the
        # perforated ChemLab basket with a second white/blue basket.
        builder.add_visual_from_file(str(mesh))
<<<<<<< HEAD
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
        # Locate the carrier clear of the bridge when lifting the loaded basket.
        for y in (-.020, .020):
            box(builder, (.034, .002, .005), (.060, y, .005), BLUE)
=======
        # The OBJ behind the GLB is intentionally authored as 15 disconnected
        # box-like pieces.  Recreate those pieces one-for-one instead of using
        # the older seven-box URDF approximation: the top lips and the three
        # stepped pieces on each side handle are real parts of the ChemLab
        # basket, and are important when the dynamic basket meets the bath rim.
        # These are collision-only; the GLB remains the only visible basket.
        builder.add_box_collision(
            pose=sapien.Pose([0, 0, -0.0006]),
            half_size=(.129, .059, .0006),
            density=350,
        )
        for y in (-.059, .059):
            builder.add_box_collision(
                pose=sapien.Pose([0, y, .038]),
                half_size=(.129, .0006, .038),
                density=350,
            )
        for x in (-.129, .129):
            builder.add_box_collision(
                pose=sapien.Pose([x, 0, .038]),
                half_size=(.0006, .059, .038),
                density=350,
            )

        # Four raised rim segments.  They are slightly wider than the walls in
        # the source mesh, so keeping them separate preserves the visible
        # folded edge without making the whole basket an oversized box.
        for y in (-.0605, .0605):
            builder.add_box_collision(
                pose=sapien.Pose([0, y, .076]),
                half_size=(.132, .002, .0015),
                density=350,
            )
        for x in (-.1305, .1305):
            builder.add_box_collision(
                pose=sapien.Pose([x, 0, .076]),
                half_size=(.002, .062, .0015),
                density=350,
            )

        # Each side handle is three separate source-mesh sections: the short
        # horizontal root, the narrow upright, and the small outer cap.  Keep
        # the collision pieces aligned to their individual bounds rather than
        # replacing them with one large lug.
        for sign in (-1, 1):
            builder.add_box_collision(
                pose=sapien.Pose([sign * .1394, 0, .07525]),
                half_size=(.0084, .006, .00075),
                density=350,
            )
            builder.add_box_collision(
                pose=sapien.Pose([sign * .14855, 0, .0797]),
                half_size=(.00075, .006, .0052),
                density=350,
            )
            builder.add_box_collision(
                pose=sapien.Pose([sign * .1513, 0, .0845]),
                half_size=(.0035, .006, .0004),
                density=350,
            )
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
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
<<<<<<< HEAD
    if task == "ossila_coating":
        build_vd56(scene, station, initial)
        station.asset_metadata["auxiliary_instrument"] = station.drying_oven_metadata
    def tray(builder):
        box(builder, (.053, .040, .005), (0, 0, .005), BLUE)
        box(builder, (.046, .034, .0005), (0, 0, .0105), WHITE)
    for name in ("source_rack", "target_rack"):
        station.fixtures[name] = actor(scene, station.prefix + name, tray, initial)
    if task == "elmasonic_cleaning":
        station.objects["slide_rack"] = actor(
            scene, station.prefix + "slide_rack", draw_cleaning_carrier, initial, dynamic=True
=======
    # The same dryer is deliberately instantiated in both workflow stages.
    build_drying_oven(scene, station, initial)
    station.asset_metadata["auxiliary_instrument"] = station.drying_oven_metadata
    rack_draw = draw_substrate_rack if task == "spin_coating" else draw_rack
    station.fixtures["source_rack"] = actor(scene, station.prefix + "source_rack", rack_draw, initial)
    station.fixtures["target_rack"] = actor(scene, station.prefix + "target_rack", rack_draw, initial)
    if task == "slide_cleaning":
        # The old five-long-slide carrier could not be transferred into the
        # square Ossila chuck.  Keep the legacy key as an alias, but make the
        # manipulated object the shared 25 mm square substrate.
        station.objects["substrate"] = actor(
            scene, station.prefix + "substrate", draw_square_substrate, initial, dynamic=True
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
        )
        station.objects["slide_rack"] = station.objects["substrate"]
        station.objects["basket"] = station.basket
        station.objects["cover"] = station.cover
    else:
<<<<<<< HEAD
        folder = asset_folder(task)
        substrate_mesh = folder / "meshes/ossila_spincoater__substrate.obj"
        def draw_substrate(builder):
            builder.add_visual_from_file(str(substrate_mesh))
            builder.add_box_collision(half_size=(.0125, .0125, .0006), density=2200)
            # Removable handling tab, low enough to clear the closed lid.
            box(builder, (.008, .006, .005), (0, 0, .0056), BLUE, density=500)
=======
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
        station.objects["substrate"] = actor(
            scene, station.prefix + "substrate", draw_square_substrate, initial, dynamic=True
        )
<<<<<<< HEAD
        def pipette_stand(builder):
            box(builder, (.029, .029, .004), (0, 0, .004), BLUE)
            for x in (-.016, .016):
                box(builder, (.003, .022, .035), (x, 0, .043), WHITE)
                box(builder, (.010, .022, .003), (x, 0, .078), BLUE)
            for y in (-.015, .015):
                box(builder, (.006, .009, .003), (0, y, .078), BLUE)
        station.fixtures["pipette"] = actor(scene, station.prefix + "stand_pipette", pipette_stand, initial)

        def draw_pipette(builder):
            # Keep the body and tip visible against the white worktop in shadow.
            box(builder, (.008, .008, .045), (0, 0, .045), BLUE, density=450)
            for z in (.009, .081):
                box(builder, (.0081, .0081, .003), (0, 0, z), WHITE, collision=False)
            box(builder, (.003, .003, .018), (0, 0, -.018), ORANGE, density=450)
            box(builder, (.002, .002, .0185), (0, 0, -.0545), DARK, density=450)
=======

        def draw_pipette(builder):
            from ....config import labware_asset_root

            pipette_root = labware_asset_root() / "digital_micropipette"
            mesh = pipette_root / "model.glb"
            if mesh.is_file():
                builder.add_visual_from_file(
                    str(mesh), scale=[PIPETTE_MODEL_SCALE] * 3
                )
            else:
                # Keep a visible fallback for installations with a prepared
                # local asset root that predates this bundled model.
                box(builder, (.018, .018, .065), (0, 0, 0), WHITE, density=450)
                box(builder, (.012, .012, .012), (0, 0, .075), BLUE, density=450)

            # The visual is detailed, but the dynamic actor uses two simple
            # convex proxies: an octagonal barrel and a separate slender
            # tip.  The source model's long axis is local +Y and its
            # disposable tip points toward local -Y.
            body_proxy = pipette_root / "collision_body.obj"
            if body_proxy.is_file():
                builder.add_convex_collision_from_file(
                    str(body_proxy), density=450
                )
            else:
                # Preserve a usable fallback for older prepared asset roots.
                builder.add_cylinder_collision(
                    pose=sapien.Pose(
                        [0, 0.0125, 0],
                        [math.sqrt(0.5), 0, 0, math.sqrt(0.5)],
                    ),
                    radius=0.021,
                    half_length=0.0575,
                    density=450,
                )

            # Needle: from the barrel shoulder toward the visual tip.  A box
            # is intentional here; it is stable for the parallel fingers and
            # does not introduce a thin, rolling cylinder into the contact.
            builder.add_box_collision(
                pose=sapien.Pose([0, -0.090, 0]),
                half_size=[0.0055, 0.045, 0.0055],
                density=180,
            )

        station.fixtures["pipette_stand"] = actor(
            scene,
            station.prefix + "pipette_stand",
            draw_pipette_stand,
            initial,
        )
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
        station.objects["pipette"] = actor(
            scene, station.prefix + "pipette", draw_pipette, initial, dynamic=True
        )
    return station


def reset_station(station, layout):
    station.layout = layout
    station.machine.set_root_pose(sapien.Pose(station.world(layout["instrument"])))
    drying_oven_xy = layout.get("drying_oven", layout.get("hotplate"))
    station.drying_oven.set_root_pose(sapien.Pose(station.world(drying_oven_xy)))
    oven_joints = station.chem["drying_oven"]["joints"]
    oven_qpos = np.zeros(len(station.drying_oven.get_active_joints()), dtype=np.float32)
    station.drying_oven.set_qpos(oven_qpos)
    station.drying_oven.set_qvel(oven_qpos)
    for joint in oven_joints.values():
        joint.set_drive_target(0)
    station.drying_oven_state = DryingOvenState()
    station.hotplate_state = station.drying_oven_state
    station.chem["drying_oven"].pop("previous_panel_contacts", None)
    qpos = np.zeros(len(station.machine.get_active_joints()), dtype=np.float32)
    for name, fixture in station.fixtures.items():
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
            stiffness=0, damping=0.05, force_limit=30
        )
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
        if id(obj) in seen_objects:
            continue
        seen_objects.add(id(obj))
        obj.set_linear_velocity(np.zeros((1, 3)))
        obj.set_angular_velocity(np.zeros((1, 3)))
<<<<<<< HEAD
    if station.task == "elmasonic_cleaning":
        station.objects["slide_rack"].set_pose(sapien.Pose(
            station.world(np.asarray(layout["source_rack"]) + [0, 0, .011])))
        station.basket.set_pose(sapien.Pose(station.world(np.asarray(layout["basket_rest"]) + [0, 0, .0012])))
=======
    if station.task == "slide_cleaning":
        station.objects["substrate"].set_pose(sapien.Pose(
            station.world(np.asarray(layout["source_rack"]) + [0, 0, SUBSTRATE_RACK_SUBSTRATE_Z])
        ))
        # Park the empty basket in the left-arm front workcell.  The old
        # source-rack +0.66 m rear parking point was outside the arm envelope;
        # this offset leaves a small gap from the source rack and the bath
        # while keeping the real side handle reachable.
        basket_home = np.asarray(layout["source_rack"]) + [0.22, -0.01, 0]
        station.basket.set_pose(sapien.Pose(
            station.world(basket_home)
        ))
        station.basket.set_linear_velocity(np.zeros((1, 3)))
        station.basket.set_angular_velocity(np.zeros((1, 3)))
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
        station.cover.set_pose(cover_home_pose(station))
    else:
<<<<<<< HEAD
        station.objects["substrate"].set_pose(sapien.Pose(
            station.world(np.asarray(layout["source_rack"]) + [0, 0, .0116])))
        station.objects["pipette"].set_pose(sapien.Pose(
            station.world(np.asarray(layout["pipette"]) + [0, 0, .081])))
=======
        substrate = station.objects["substrate"]
        substrate.set_pose(sapien.Pose(
            station.world(np.asarray(layout["source_rack"]) + [0, 0, SUBSTRATE_RACK_SUBSTRATE_Z])
        ))
        pipette = station.objects["pipette"]
        pipette_pose = np.asarray(layout["pipette"], dtype=float).copy()
        pipette_pose[2] += PIPETTE_REST_HEIGHT
        pipette.set_pose(sapien.Pose(
            station.world(pipette_pose),
            PIPETTE_REST_QUATERNION,
        ))
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
    station.lid_locked = False
    station._cleaning_loaded = station._spin_config_taps = 0


def local_link_pose(station, name):
    base = station.machine.get_links()[0].pose.sp
    return base.inv() * station.chem["links"][name].pose.sp


def link_world_pose(station, name):
    return station.chem["links"][name].pose.sp


def cleaning_facts(env, facts):
    s, state = env.station, env.task_state
    rack = s.objects["slide_rack"]
    basket = s.basket
    cover = s.cover
    bath = s.chem["links"]["tank"]
    facts.rack_in_basket = _near(rack, basket, .07, .09)
    target_basket = bath.pose.sp * sapien.Pose([0, 0, .1765])
    facts.basket_in_bath = np.linalg.norm(np.asarray(basket.pose.p)[0] - target_basket.p) < .055
    facts.basket_on_table = np.linalg.norm(np.asarray(basket.pose.p)[0] - (s.world(s.layout["basket_rest"]))) < .025
    facts.cover_open = _pose_near(cover.pose.sp, cover_rest_pose(s), .025) and not env.is_held(cover)
    facts.cover_closed = _pose_near(cover.pose.sp, cover_home_pose(s), .025) and not env.is_held(cover)
    facts.button_contact = _touch_link(env, s.chem["links"]["button_start"])
    facts.released = not any(env.is_held(obj) for obj in (rack, basket, cover))
    facts.stable = max(
        np.linalg.norm(np.asarray(obj.linear_velocity)[0]) for obj in (rack, basket, cover)
    ) < .025
    facts.dropped = min(float(obj.pose.p[0, 2].item()) for obj in (rack, basket, cover)) < .68
    facts.cleaned = state.has_cleaned
<<<<<<< HEAD
    facts.carrier_target = env.close_to(rack, s.world(s.layout["target_rack"]) + [0, 0, .011]) and env.contact(rack, s.fixtures["target_rack"])

=======
    target = s.world(np.asarray(s.layout["target_rack"]) + [0, 0, SUBSTRATE_RACK_SUBSTRATE_Z])
    facts.carrier_target = np.linalg.norm(np.asarray(rack.pose.p)[0] - target) < .10
    facts.substrate_target = facts.carrier_target
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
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
    target = chuck.pose.sp * sapien.Pose([0, 0, .004])
    position_error = float(np.linalg.norm(np.asarray(plate.pose.p)[0] - target.p))
    facts.substrate_on_chuck = position_error < .012 and (
        s.substrate_follow_relative is not None or env.contact(plate, chuck)
    )
    facts.loaded = facts.substrate_on_chuck
    facts.released = not env.is_held(plate)
    facts.stable = np.linalg.norm(np.asarray(plate.linear_velocity)[0]) < .05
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

    if facts.substrate_on_chuck and facts.released and s.substrate_follow_relative is None:
        s.substrate_follow_relative = chuck.pose.sp.inv() * plate.pose.sp
    if s.substrate_follow_relative is not None and not env.is_held(plate):
        expected = chuck.pose.sp * s.substrate_follow_relative
        s.substrate_follow_error = float(
            np.linalg.norm(np.asarray(plate.pose.p)[0] - expected.p)
        )
        facts.substrate_follow_error = s.substrate_follow_error
        facts.substrate_following = s.substrate_follow_error < SPIN_SUBSTRATE_ERROR_M
    else:
        s.substrate_follow_error = float("inf")
        facts.substrate_follow_error = s.substrate_follow_error
        facts.substrate_following = False

    chuck_speed = abs(float(qvel[s.spin_joint_index]))
    s.spin_angle = float(qpos[s.spin_joint_index])
    facts.chuck_angle = s.spin_angle
    facts.chuck_speed = chuck_speed
    facts.chuck_motion_valid = chuck_speed >= SPIN_MIN_SPEED_RAD_S
    facts.rotor_stopped = chuck_speed < 0.05

    pipette = s.objects["pipette"]
<<<<<<< HEAD
    facts.pipette_returned = (env.close_to(pipette, s.world(s.layout["pipette"]) + [0, 0, .081])
                              and env.contact(pipette, s.fixtures["pipette"])
                              and not env.is_held(pipette))
    facts.pipette_at_source = (
        np.linalg.norm(np.asarray(pipette.pose.p)[0] - (s.world(s.layout["pipette"]) + [0, 0, .081])) < .035
=======
    tip = pipette.pose.sp * sapien.Pose(PIPETTE_TIP_LOCAL)
    tip_point = np.asarray(tip.p)
    facts.pipette_at_source = (
        np.linalg.norm(tip_point - s.world(s.layout["pipette"])) < .05
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
        and env.is_held(pipette)
    )
    facts.tip_over_sample = (np.linalg.norm(tip_point[:2] - np.asarray(plate.pose.p)[0, :2]) < .045
                             and tip_point[2] > np.asarray(plate.pose.p)[0, 2] + .04
                             and tip_point[2] < np.asarray(plate.pose.p)[0, 2] + .20
                             and env.is_held(pipette))
    facts.substrate_target = env.close_to(plate, env.target_position("substrate")) and env.contact(plate, s.fixtures["target_rack"])
    facts.dropped = min(float(plate.pose.p[0, 2].item()), float(pipette.pose.p[0, 2].item())) < .68


def update_mechanism(station, state):
    if station.task == "spin_coating":
        joint = station.spin_joint
        joint.set_drive_velocity_target(
            SPIN_SPEED_RAD_S if state.running and station.power_on else 0.0
        )


def sync_substrate_follow(env, station, state):
    """Apply the task-level rigid substrate/chuck relation before physics."""
    if station.task != "spin_coating" or not state.running:
        return
<<<<<<< HEAD
    # A spring catch engages near the open stop. The robot must overcome
    # the catch through handle contact to start the closing stroke.
    if station.lid_angle > 1.45:
        station.lid_joint.set_drive_properties(stiffness=1.5, damping=.15, force_limit=.10)
        station.lid_joint.set_drive_target(1.65)
    else:
        station.lid_joint.set_drive_properties(stiffness=0, damping=.15, force_limit=30)
    joint = station.spin_joint
    # Source chuck is bounded to +/- pi and 1 rad/s. Ramp up and down
    # within its joint limits instead of driving into the end stop.
    speed = 0.
    if state.running:
        elapsed = state.run_dwell
        speed = max(0., min(1., elapsed / .4, (state.run_required - elapsed) / .4))
    joint.set_drive_velocity_target(speed)
=======
    relative = station.substrate_follow_relative
    substrate = station.objects["substrate"]
    if relative is None or env.is_held(substrate):
        return
    expected = station.chuck.pose.sp * relative
    substrate.set_pose(expected)
    substrate.set_linear_velocity(np.zeros((1, 3)))
    substrate.set_angular_velocity(np.zeros((1, 3)))
    station.substrate_following = True


def validate_ossila_layout(station):
    """Validate the table-level clearances before robot planning starts."""
    required = {"source_rack", "target_rack", "instrument", "drying_oven", "pipette"}
    missing = required.difference(station.layout)
    if missing:
        raise ValueError(f"ossila_layout_missing_{sorted(missing)}")
    sizes = {
        "source_rack": np.array([.11, .09]),
        "target_rack": np.array([.11, .09]),
        "instrument": np.array([.171, .234]),
        "drying_oven": np.array([.560324, .565404]),
        # This entry represents the pipette cradle footprint.  The pipette
        # itself is much thinner and rests above the cradle.
        "pipette": np.array([.17, .09]),
    }
    names = tuple(sizes)
    for index, name in enumerate(names):
        point = np.asarray(station.layout[name], dtype=float)[:2]
        for other in names[index + 1:]:
            other_point = np.asarray(station.layout[other], dtype=float)[:2]
            if np.all(np.abs(point - other_point) <
                      (sizes[name] + sizes[other]) / 2 + .012):
                raise ValueError(f"ossila_layout_footprint_overlap_{name}_{other}")


def tap_ossila_key(expert, name, arm=1):
    station = expert.base.station
    link = station.chem["links"][name]
    frame = station.machine.get_links()[0].pose.sp.inv() * link.pose.sp
    root = station.machine.get_links()[0].pose.sp
    frame_world = root * frame
    matrix = frame_world.to_transformation_matrix()
    normal, width_axis = matrix[:3, 0], matrix[:3, 1]
    tcp_z = -normal
    tcp_x = np.cross(width_axis, tcp_z)
    rotation = np.column_stack((tcp_x, width_axis, tcp_z))
    from scipy.spatial.transform import Rotation
    quaternion = Rotation.from_matrix(rotation).as_quat()[[3, 0, 1, 2]]
    depth = station.button_specifications[name]["size_m"][2]
    target = sapien.Pose(frame_world.p + normal * (depth / 2 + .0105), quaternion)
    expert.grippers[arm] = expert.CLOSED
    expert.hold(.15)
    expert.move(arm, sapien.Pose(target.p + normal * .04, target.q))
    expert.move(arm, target, linear=True, touch=[link])
    expert.hold(.16)
    expert.move(arm, sapien.Pose(target.p + normal * .04, target.q), linear=True, touch=[link])
    expert.hold(.18)


def run_slide_cleaning(expert):
    station = expert.base.station
    expert.pick("cover", arm=0)
    expert.place("cover", cover_rest_pose(station), arm=0, support=station.furniture[0])
    expert.pick("slide_rack", arm=1)
    carrier_target = station.basket.pose.sp * sapien.Pose([0, 0, .030])
    expert.place("slide_rack", carrier_target, arm=1)
    # The basket is parked in the left-arm workcell.  Arm 1 loads the carrier
    # first, then arm 0 takes the basket by its left-side ChemLab handle.
    expert.pick("basket", arm=0)
    bath_target = station.chem["links"]["tank"].pose.sp * sapien.Pose([0, 0, .1765])
    expert.place("basket", bath_target, arm=0, support=station.chem["links"]["tank"])
    expert.pick("cover", arm=0)
    expert.place("cover", cover_home_pose(station), arm=0, support=station.chem["links"]["rim"])
    expert.press_start(arm=0)
    expert.pick("cover", arm=0)
    expert.place("cover", cover_rest_pose(station), arm=0, support=station.furniture[0])
    expert.pick("basket", arm=0)
    table_target = sapien.Pose(station.world(np.asarray(station.layout["target_rack"])))
    expert.place("basket", table_target, arm=0, support=station.furniture[0])
    expert.pick("slide_rack", arm=1)
    output = sapien.Pose(station.world(
        np.asarray(station.layout["target_rack"]) + [0, 0, SUBSTRATE_RACK_SUBSTRATE_Z]
    ))
    expert.place("slide_rack", output, arm=1)


def run_spin_coating(expert):
    station = expert.base.station
    validate_ossila_layout(station)
    # Use the arm on the same side as the coater for the lid, substrate and
    # chuck operations.  The workcell was moved from the right side toward
    # the table centre, so a fixed right-arm assignment would make that arm
    # cross the rear robot stand before reaching the lid handle.  Select the
    # service arm independently from the pipette cradle side below.
    instrument_x = float(np.asarray(station.layout["instrument"])[0])
    pipette_x = float(np.asarray(station.layout["pipette"])[0])
    ossila_arm = int(instrument_x >= 0.0)
    # The pipette can be parked on either side of the coater.  Use the arm
    # nearest its actual cradle; after the substrate is placed the coater arm
    # is free and can also service a left-side cradle.
    service_arm = int(pipette_x >= 0.0)
    expert.operate_lid(True, arm=ossila_arm)
    expert.pick("substrate", arm=ossila_arm)
    chuck_target = station.chem["links"]["chuck"].pose.sp * sapien.Pose([0, 0, .004])
    expert.place("substrate", chuck_target, arm=ossila_arm)
    expert.pick("pipette", arm=service_arm)
    substrate = station.objects["substrate"]
    held = station.objects["pipette"]
    relative = held.pose.sp.inv() * expert.agents[service_arm].tcp.pose.sp
    sample_target = sapien.Pose(np.asarray(substrate.pose.p)[0] + [0, 0, .13], [1, 0, 0, 0])
    pipette_goal = sample_target * relative
    expert.move(service_arm, sapien.Pose(pipette_goal.p + [0, 0, .06], pipette_goal.q))
    expert.move(service_arm, pipette_goal, linear=True, touch=[substrate])
    expert.hold(.55)
    pipette_rest = np.asarray(station.layout["pipette"], dtype=float).copy()
    pipette_rest[2] += PIPETTE_REST_HEIGHT
    expert.place(
        "pipette",
        sapien.Pose(station.world(pipette_rest), PIPETTE_REST_QUATERNION),
        arm=service_arm,
        support=station.fixtures["pipette_stand"],
    )
    tap_ossila_key(expert, "key_menu_0", arm=service_arm)
    tap_ossila_key(expert, "key_menu_1", arm=service_arm)
    expert.operate_lid(False, arm=ossila_arm)
    expert.press_start(arm=service_arm)
    expert.operate_lid(True, arm=ossila_arm)
    expert.pick("substrate", arm=ossila_arm)
    output = sapien.Pose(station.world(
        np.asarray(station.layout["target_rack"]) + [0, 0, SUBSTRATE_RACK_SUBSTRATE_Z]
    ))
    expert.place("substrate", output, arm=ossila_arm)
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b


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
