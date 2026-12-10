"""SAPIEN adapter for AutoBio's eccentric head and three-position controls."""

import math
from dataclasses import dataclass

import numpy as np
import sapien

from ...labware.geometry import RACK_SLOTS


@dataclass
class VortexMechanism:
    platform: object
    pivot: object
    orbit: object
    switch: object
    knob: object
    indices: dict
    running: bool = False
    speed_rad_s: float = 0


def reset_layout(station, layout):
    station.layout = layout
    for name, obj in station.fixtures.items():
        obj.set_pose(sapien.Pose(station.world(layout[name])))
    station.machine.set_root_pose(sapien.Pose(station.world(layout["instrument"])))
    positions = np.zeros(len(station.machine.get_active_joints()), dtype=np.float32)
    settings = station.mixer_settings
    positions[station.mixer.indices["switch"]] = settings["switch_angle"]
    positions[station.mixer.indices["knob"]] = settings["knob_angle"]
    station.machine.set_qpos(positions)
    station.machine.set_qvel(np.zeros_like(positions))
    station.mixer.switch.set_drive_target(settings["switch_angle"])
    station.mixer.knob.set_drive_target(settings["knob_angle"])
    station.mixer.pivot.set_drive_velocity_target(0)
    station.mixer.running = False
    station.mixer.speed_rad_s = 0
    for index, obj in enumerate(station.objects.values()):
        point = np.asarray(layout["source_rack"]) + RACK_SLOTS[index]
        obj.set_pose(sapien.Pose(station.world(point)))
        obj.set_linear_velocity(np.zeros((1, 3)))
        obj.set_angular_velocity(np.zeros((1, 3)))


def update_mechanism(scene, station):
    """Apply control targets at physics frequency without assigning joint positions."""
    mechanism = station.mixer
    positions = np.asarray(station.machine.get_qpos()).reshape(-1)
    switch_angle = positions[mechanism.indices["switch"]]
    knob_angle = positions[mechanism.indices["knob"]]
    switch_step = int(np.clip(np.rint((switch_angle + 0.4) / 0.4), 0, 2))
    knob_step = int(np.clip(np.rint(knob_angle / 0.46), 0, 10))
    mechanism.switch.set_drive_target(-0.4 + switch_step * 0.4)
    mechanism.knob.set_drive_target(knob_step * 0.46)
    touching = any(
        np.linalg.norm(scene.get_pairwise_contact_forces(obj, mechanism.platform).cpu().numpy())
        > 0.02
        for obj in station.objects.values()
    )
    running = knob_step > 0 and (switch_step == 2 or (switch_step == 0 and touching))
    rpm = float(np.interp(knob_step, [1, 10], [600, 3200])) if running else 0
    speed = rpm * 2 * math.pi / 60
    mechanism.pivot.set_drive_velocity_target(speed)
    mechanism.running, mechanism.speed_rad_s = running, speed


def build(scene, station, folder, data, initial):
    loader = scene.create_urdf_loader()
    loader.name = station.prefix + data["model"]
    loader.fix_root_link = True
    loader.disable_self_collisions = True
    loader.set_material(0.8, 0.6, 0)
    builder = loader.parse(str(folder / data["urdf"]))["articulation_builders"][0]
    builder.initial_pose = initial
    for link in builder.link_builders:
        if link.joint_record.name in ("platform_pivot", "platform_orbit"):
            # Tendons require continuous joint coordinates across full turns.
            link.joint_record.joint_type = "revolute_unwrapped"
    station.machine = builder.build(fix_root_link=True)
    joints = {joint.name: joint for joint in station.machine.get_active_joints()}
    links = {link.name: link for link in station.machine.get_links()}
    indices = {joint.name: i for i, joint in enumerate(station.machine.get_active_joints())}
    for name in ("platform_pivot", "platform_orbit"):
        joints[name].set_drive_properties(stiffness=0, damping=0.01, force_limit=0.2)
    for name in ("switch", "knob"):
        joints[name].set_drive_properties(stiffness=0.04, damping=0.002, force_limit=0.02)
    station.mixer = VortexMechanism(
        links["platform"],
        joints["platform_pivot"],
        joints["platform_orbit"],
        joints["switch"],
        joints["knob"],
        indices,
    )
    station.mixer_settings = data["runtime"]
    station.mixer_local = np.array(data["sites"]["platform-function"]) + [0, 0, 0.024]
    station._layout_reset = reset_layout
    return station
