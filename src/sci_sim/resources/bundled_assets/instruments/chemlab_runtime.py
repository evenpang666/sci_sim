"""SAPIEN adapters for the ChemLab ultrasonic bath and spin coater."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import sapien

from ....asset_runtime.primitives import BLUE, DARK, ORANGE, WHITE, actor, box, cylinder

INSTRUMENTS = {
    "elmasonic_cleaning": ("elmasonic_s60h", "Elma Elmasonic S60H"),
    "ossila_coating": ("ossila_spincoater", "Ossila Spin Coater Standard V3"),
}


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
    if task == "elmasonic_cleaning":
        station.asset_metadata["manipulable_parts"] = {
            "cover": {"visual": "model.glb:elma_elmasonics60h__cover + cover_handle",
                      "simulation_mass_kg": 0.45, "mass_status": "engineering estimate"},
            "basket": {"visual": "model.glb:elma_elmasonics60h__basket",
                       "simulation_mass_kg": 0.35, "mass_status": "engineering estimate"},
        }
    station.instrument_size = ((0.331, 0.2465, 0.25) if task == "elmasonic_cleaning"
                               else (0.171, 0.23395, 0.139873))
    for joint in joints.values():
        joint.set_drive_properties(stiffness=0, damping=0.15, force_limit=30)
    if task == "ossila_coating":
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
        station.chuck = links["chuck"]
        station.button = links["button_start"]
        station.button_names = tuple(f"key_menu_{i}" for i in range(10)) + ("button_start", "button_stop")
        station.button_frames["start"] = local_link_pose(station, "button_start")
        station.button_specifications["start"] = {"size_m": [0.026, 0.0085, 0.0024]}
        for i in range(10):
            key = f"key_menu_{i}"
            station.button_frames[key] = local_link_pose(station, key)
            station.button_specifications[key] = {"size_m": [0.0105, 0.0095, 0.001]}
    else:
        station.button = links["button_start"]
        station.button_names = ("button_power", "button_sweep", "button_degas", "button_start")
        station.button_frames["start"] = local_link_pose(station, "button_start")
        station.button_specifications["start"] = {"size_m": [0.026, 0.0085, 0.0024]}
        station.basket = _basket(scene, station, folder, initial)
        station.cover = _cover(scene, station, folder, initial)
        station.lid = station.cover
    return station


def build_vd56(scene, station, initial):
    """Load the source BINDER URDF as a fixed-base auxiliary instrument."""
    from ....config import bundled_asset_root

    folder = bundled_asset_root() / "instruments" / "binder_vd56"
    loader = scene.create_urdf_loader()
    loader.name = station.prefix + "binder_vd56"
    loader.fix_root_link = True
    loader.disable_self_collisions = True
    loader.set_material(0.75, 0.55, 0)
    builder = loader.parse(str(folder / "model.urdf"))["articulation_builders"][0]
    # The source door swings outward toward -Y. A quarter turn keeps its
    # complete sweep on the tabletop and points the chamber opening into the
    # open gap between the oven and the spin coater.
    builder.initial_pose = initial * sapien.Pose(
        q=[math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
    )
    oven = builder.build(fix_root_link=True)
    links = {link.name: link for link in oven.get_links()}
    joints = {joint.name: joint for joint in oven.get_active_joints()}
    for joint in joints.values():
        # The source URDF declares 1 N·m effort for each movable joint.
        # Gains below only stabilize the closed/reset pose; they are not a
        # calibrated model of the real door or valve mechanics.
        joint.set_drive_properties(stiffness=20, damping=2, force_limit=1)
        joint.set_drive_target(0)
    station.drying_oven = oven
    station.chem["drying_oven"] = {
        "folder": folder,
        "links": links,
        "joints": joints,
    }
    station.drying_oven_metadata = {
        "model": "binder_vd56",
        "display_name": "BINDER VD 56 vacuum drying chamber",
        "source": "MBZUAI ChemLab-Assets, revision 3b67020dcccb22e60be3235f32b39d03da5959ab",
        "license": "CC BY-NC 4.0",
        "size_xyz_m": [0.638, 0.461, 0.815],
        "layout_yaw_rad": math.pi / 2,
        "door_sweep_xy_m": [0.62, 0.74],
        "physics": "Source URDF links and collision proxies; fixed-base kinematics, uncalibrated articulated mass distribution",
        "joint_drive": "Closed-pose stability gains are an uncalibrated scene assumption; force limit follows source URDF effort=1 N m",
        "process": "Not connected to a vacuum pump or drying controller",
    }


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
        # Locate the carrier clear of the bridge when lifting the loaded basket.
        for y in (-.020, .020):
            box(builder, (.034, .002, .005), (.060, y, .005), BLUE)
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
        builder.add_box_collision(
            pose=sapien.Pose([0, 0, .008]), half_size=(.1515, .087, .0035), density=900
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
        )
        station.objects["basket"] = station.basket
        station.objects["cover"] = station.cover
    else:
        folder = asset_folder(task)
        substrate_mesh = folder / "meshes/ossila_spincoater__substrate.obj"
        def draw_substrate(builder):
            builder.add_visual_from_file(str(substrate_mesh))
            builder.add_box_collision(half_size=(.0125, .0125, .0006), density=2200)
            # Removable handling tab, low enough to clear the closed lid.
            box(builder, (.008, .006, .005), (0, 0, .0056), BLUE, density=500)
        station.objects["substrate"] = actor(
            scene, station.prefix + "substrate", draw_substrate, initial, dynamic=True
        )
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
        station.objects["pipette"] = actor(
            scene, station.prefix + "pipette", draw_pipette, initial, dynamic=True
        )
    return station


def reset_station(station, layout):
    station.layout = layout
    station.machine.set_root_pose(sapien.Pose(station.world(layout["instrument"])))
    if station.task == "ossila_coating":
        yaw = float(layout.get("drying_oven_yaw", math.pi / 2))
        oven_pose = sapien.Pose(
            station.world(layout["drying_oven"]),
            [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)],
        )
        station.drying_oven.set_root_pose(oven_pose)
        oven_joints = station.chem["drying_oven"]["joints"]
        oven_qpos = np.zeros(len(station.drying_oven.get_active_joints()), dtype=np.float32)
        station.drying_oven.set_qpos(oven_qpos)
        station.drying_oven.set_qvel(oven_qpos)
        for joint in oven_joints.values():
            joint.set_drive_target(0)
    qpos = np.zeros(len(station.machine.get_active_joints()), dtype=np.float32)
    for name, fixture in station.fixtures.items():
        fixture.set_pose(sapien.Pose(station.world(layout[name])))
    if station.task == "ossila_coating":
        qpos[list(station.chem["joints"]).index("lid_joint")] = 0
    station.machine.set_qpos(qpos)
    if station.task == "ossila_coating":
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
    for obj in station.objects.values():
        obj.set_linear_velocity(np.zeros((1, 3)))
        obj.set_angular_velocity(np.zeros((1, 3)))
    if station.task == "elmasonic_cleaning":
        station.objects["slide_rack"].set_pose(sapien.Pose(
            station.world(np.asarray(layout["source_rack"]) + [0, 0, .011])))
        station.basket.set_pose(sapien.Pose(station.world(np.asarray(layout["basket_rest"]) + [0, 0, .0012])))
        station.cover.set_pose(cover_home_pose(station))
    else:
        station.objects["substrate"].set_pose(sapien.Pose(
            station.world(np.asarray(layout["source_rack"]) + [0, 0, .0116])))
        station.objects["pipette"].set_pose(sapien.Pose(
            station.world(np.asarray(layout["pipette"]) + [0, 0, .081])))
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
    facts.carrier_target = env.close_to(rack, s.world(s.layout["target_rack"]) + [0, 0, .011]) and env.contact(rack, s.fixtures["target_rack"])

    if state.running and facts.basket_in_bath and facts.rack_in_basket:
        facts.cleaned = state.run_dwell >= state.run_required


def spin_facts(env, facts):
    s = env.station
    plate = s.objects["substrate"]
    lid_angle = float(np.asarray(s.machine.get_qpos()).reshape(-1)[list(s.chem["joints"]).index("lid_joint")])
    facts.lid_open = lid_angle > 1.20
    facts.lid_closed = lid_angle < .08
    chuck = s.chem["links"]["chuck"]
    target = chuck.pose.sp * sapien.Pose([0, 0, .004])
    facts.substrate_on_chuck = np.linalg.norm(np.asarray(plate.pose.p)[0] - target.p) < .012 and env.contact(plate, chuck)
    facts.loaded = facts.substrate_on_chuck
    facts.released = not env.is_held(plate)
    facts.stable = np.linalg.norm(np.asarray(plate.linear_velocity)[0]) < .05
    facts.button_contact = _touch_link(env, s.chem["links"]["button_start"])
    facts.stop_contact = _touch_link(env, s.chem["links"]["button_stop"])
    facts.menu_contact = any(_touch_link(env, s.chem["links"][f"key_menu_{i}"]) for i in range(10))
    pipette = s.objects["pipette"]
    facts.pipette_returned = (env.close_to(pipette, s.world(s.layout["pipette"]) + [0, 0, .081])
                              and env.contact(pipette, s.fixtures["pipette"])
                              and not env.is_held(pipette))
    facts.pipette_at_source = (
        np.linalg.norm(np.asarray(pipette.pose.p)[0] - (s.world(s.layout["pipette"]) + [0, 0, .081])) < .035
        and env.is_held(pipette)
    )
    facts.tip_over_sample = (np.linalg.norm(np.asarray(pipette.pose.p)[0, :2] - np.asarray(plate.pose.p)[0, :2]) < .045
                             and np.asarray(pipette.pose.p)[0, 2] > np.asarray(plate.pose.p)[0, 2] + .04
                             and env.is_held(pipette))
    facts.substrate_target = env.close_to(plate, env.target_position("substrate")) and env.contact(plate, s.fixtures["target_rack"])
    facts.dropped = min(float(plate.pose.p[0, 2].item()), float(pipette.pose.p[0, 2].item())) < .68


def update_mechanism(station, state):
    if station.task != "ossila_coating":
        return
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
