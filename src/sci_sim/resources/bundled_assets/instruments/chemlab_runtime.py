"""SAPIEN adapters for the ChemLab ultrasonic bath and spin coater."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import sapien

from ....asset_runtime.primitives import BLUE, WHITE, actor, box
from ....resources.bundled_assets.labware.model import draw_rack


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
    # raised, broad handle remains pinchable above the basket rim
    box(builder, (.020, .003, .003), (0, .025, .005), BLUE, density=350)
    box(builder, (.020, .003, .003), (0, .025, .050), BLUE, density=350)
    for x in (-.018, .018):
        box(builder, (.002, .003, .022), (x, .025, .028), BLUE, density=350)


def _basket(scene, station, folder, initial):
    mesh = folder / "task_parts/basket.glb"

    def draw(builder):
        builder.add_visual_from_file(str(mesh))
        # Open collision cage from the dataset geometry; the fingertip rail is a
        # task adapter added for repeatable robotic handling.
        box(builder, (.145, .055, .003), (0, 0, .002), WHITE, density=350)
        for x in (-.148, .148):
            box(builder, (.003, .058, .040), (x, 0, .043), WHITE, density=350)
        for y in (-.058, .058):
            box(builder, (.145, .003, .040), (0, y, .043), WHITE, density=350)
        box(builder, (.075, .008, .006), (0, -.071, .090), BLUE, density=350)
        box(builder, (.075, .008, .006), (0, -.071, .103), BLUE, density=350)
        for x in (-.068, .068):
            box(builder, (.007, .008, .012), (x, -.071, .097), BLUE, density=350)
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
    return station.machine.get_links()[0].pose.sp * sapien.Pose([0, 0, .25])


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
    station.fixtures["source_rack"] = actor(scene, station.prefix + "source_rack", draw_rack, initial)
    station.fixtures["target_rack"] = actor(scene, station.prefix + "target_rack", draw_rack, initial)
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
            box(builder, (.0115, .0115, .001), (0, 0, 0), (0.45, 0.62, 0.74, 1), density=2200)
        station.objects["substrate"] = actor(
            scene, station.prefix + "substrate", draw_substrate, initial, dynamic=True
        )
        def draw_pipette(builder):
            box(builder, (.008, .008, .045), (0, 0, .045), WHITE, density=450)
            box(builder, (.003, .003, .018), (0, 0, .105), BLUE, density=450)
            box(builder, (.002, .002, .020), (0, 0, .143), WHITE, density=450)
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
    for i, obj in enumerate(station.objects.values()):
        obj.set_pose(sapien.Pose(station.world(np.asarray(layout["source_rack"]) + [0, i*.05, .012])))
    if station.task == "elmasonic_cleaning":
        station.objects["slide_rack"].set_pose(sapien.Pose(station.world(np.asarray(layout["source_rack"]))))
        station.basket.set_pose(sapien.Pose(station.world(np.asarray(layout["source_rack"]) + [0, .22, 0])))
        station.basket.set_linear_velocity(np.zeros((1, 3)))
        station.basket.set_angular_velocity(np.zeros((1, 3)))
        station.cover.set_pose(cover_home_pose(station))
        station.cover.set_linear_velocity(np.zeros((1, 3)))
        station.cover.set_angular_velocity(np.zeros((1, 3)))
    else:
        substrate = station.objects["substrate"]
        substrate.set_pose(sapien.Pose(station.world(np.asarray(layout["source_rack"]) + [0, 0, .008])))
        pipette = station.objects["pipette"]
        # Use the sampled tabletop location; the layout keeps it clear of the
        # instrument and the VD 56 door sweep.
        pipette.set_pose(sapien.Pose(
            station.world(layout["pipette"]),
            [math.sqrt(.5), 0, math.sqrt(.5), 0],
        ))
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
    facts.basket_on_table = np.linalg.norm(np.asarray(basket.pose.p)[0] - (s.world(np.asarray(s.layout["target_rack"]) + [0, 0, 0]))) < .08
    facts.cover_open = _pose_near(cover.pose.sp, cover_rest_pose(s), .025) and not env.is_held(cover)
    facts.cover_closed = _pose_near(cover.pose.sp, cover_home_pose(s), .025) and not env.is_held(cover)
    facts.button_contact = _touch_link(env, s.chem["links"]["button_start"])
    facts.released = not any(env.is_held(obj) for obj in (rack, basket, cover))
    facts.stable = max(
        np.linalg.norm(np.asarray(obj.linear_velocity)[0]) for obj in (rack, basket, cover)
    ) < .025
    facts.dropped = min(float(obj.pose.p[0, 2].item()) for obj in (rack, basket, cover)) < .68
    facts.cleaned = state.has_cleaned
    facts.carrier_target = np.linalg.norm(np.asarray(rack.pose.p)[0] - s.world(np.asarray(s.layout["target_rack"]) + [0, 0, .01])) < .10
    facts.substrate_target = np.linalg.norm(np.asarray(rack.pose.p)[0] - s.world(np.asarray(s.layout["target_rack"]) + [0, 0, .01])) < .10
    if state.running and facts.basket_in_bath and facts.rack_in_basket:
        facts.cleaned = state.run_dwell >= state.run_required


def spin_facts(env, facts):
    s, state = env.station, env.task_state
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
    facts.pipette_at_source = (
        np.linalg.norm(np.asarray(pipette.pose.p)[0] - s.world(s.layout["pipette"])) < .035
        and env.is_held(pipette)
    )
    facts.tip_over_sample = (np.linalg.norm(np.asarray(pipette.pose.p)[0, :2] - np.asarray(plate.pose.p)[0, :2]) < .045
                             and np.asarray(pipette.pose.p)[0, 2] > np.asarray(plate.pose.p)[0, 2] + .04
                             and env.is_held(pipette))
    facts.substrate_target = np.linalg.norm(np.asarray(plate.pose.p)[0] - s.world(np.asarray(s.layout["target_rack"]) + [0, 0, .014])) < .09
    facts.dropped = min(float(plate.pose.p[0, 2].item()), float(pipette.pose.p[0, 2].item())) < .68


def update_mechanism(station, state):
    if station.task != "ossila_coating":
        return
    joint = station.spin_joint
    joint.set_drive_velocity_target(24.0 if state.running else 0.0)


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


def run_elmasonic_cleaning(expert):
    station = expert.base.station
    expert.pick("cover", arm=0)
    expert.place("cover", cover_rest_pose(station), arm=0, support=station.furniture[0])
    expert.pick("slide_rack", arm=1)
    carrier_target = station.basket.pose.sp * sapien.Pose([0, 0, .030])
    expert.place("slide_rack", carrier_target, arm=1)
    expert.pick("basket", arm=1)
    bath_target = station.chem["links"]["tank"].pose.sp * sapien.Pose([0, 0, .1765])
    expert.place("basket", bath_target, arm=1, support=station.chem["links"]["tank"])
    expert.pick("cover", arm=0)
    expert.place("cover", cover_home_pose(station), arm=0, support=station.chem["links"]["rim"])
    expert.press_start(arm=0)
    expert.pick("cover", arm=0)
    expert.place("cover", cover_rest_pose(station), arm=0, support=station.furniture[0])
    expert.pick("basket", arm=1)
    table_target = sapien.Pose(station.world(np.asarray(station.layout["target_rack"])))
    expert.place("basket", table_target, arm=1, support=station.furniture[0])
    expert.pick("slide_rack", arm=1)
    output = sapien.Pose(station.world(np.asarray(station.layout["target_rack"]) + [0, 0, .01]))
    expert.place("slide_rack", output, arm=1)


def run_ossila_coating(expert):
    station = expert.base.station
    expert.operate_lid(True, arm=0)
    expert.pick("substrate", arm=0)
    chuck_target = station.chem["links"]["chuck"].pose.sp * sapien.Pose([0, 0, .004])
    expert.place("substrate", chuck_target, arm=0)
    expert.pick("pipette", arm=1)
    substrate = station.objects["substrate"]
    held = station.objects["pipette"]
    relative = held.pose.sp.inv() * expert.agents[1].tcp.pose.sp
    sample_target = sapien.Pose(np.asarray(substrate.pose.p)[0] + [0, 0, .13], [1, 0, 0, 0])
    pipette_goal = sample_target * relative
    expert.move(1, sapien.Pose(pipette_goal.p + [0, 0, .06], pipette_goal.q))
    expert.move(1, pipette_goal, linear=True, touch=[substrate])
    expert.hold(.55)
    output_point = station.world(np.asarray(station.layout["target_rack"]) + [0, 0, .08])
    expert.place("pipette", output_point, arm=1)
    tap_ossila_key(expert, "key_menu_0", arm=1)
    tap_ossila_key(expert, "key_menu_1", arm=1)
    expert.operate_lid(False, arm=1)
    expert.press_start(arm=1)
    expert.operate_lid(True, arm=1)
    expert.pick("substrate", arm=0)
    output = sapien.Pose(station.world(np.asarray(station.layout["target_rack"]) + [0, 0, .008]))
    expert.place("substrate", output, arm=0)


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
