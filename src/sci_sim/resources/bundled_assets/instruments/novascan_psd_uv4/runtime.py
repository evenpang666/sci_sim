"""Load the Blender-authored PSD-UV4 and bind its existing task interfaces."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import sapien

from .....asset_runtime.primitives import material
from .....bundled_assets import load_asset_contract

FOLDER = Path(__file__).resolve().parent
INTERACTION = json.loads((FOLDER / "interaction.json").read_text())
SIZE = (0.3937, 0.3048, 0.2667)
HINGE = tuple(INTERACTION["hinge_root_m"])
HANDLE = tuple(INTERACTION["handle_hood_m"])
STAGE = tuple(INTERACTION["stage_surface_root_m"])
OPEN_ANGLE = INTERACTION["open_angle_rad"]
ROCKER = tuple(INTERACTION["rocker_root_m"])
THROW = INTERACTION["rocker_half_throw_rad"]
KEYS = INTERACTION["key_origins_root_m"]


class PanelLights:
    """Overlay only the five indicator windows actually present in the photograph."""

    def __init__(self, station):
        self.lights = {}
        if not station.chem["uv"]["instrument"].scene.can_render():
            return
        root = station.chem["uv"]["links"]["base"]._bodies[0].entity
        # SAPIEN cylinders are X-aligned; map X to the panel's outward normal.
        from scipy.spatial.transform import Rotation

        normal = np.asarray(INTERACTION["key_outward_normal_root"])
        up = np.cross(normal, [1, 0, 0])
        rotation = Rotation.from_matrix(np.column_stack((normal, [1, 0, 0], up)))
        for name, position in INTERACTION["indicator_positions_root_m"].items():
            led = sapien.render.RenderBodyComponent()
            color = (0.12, 0.95, 0.42, 1) if name == "power" else (0.98, 0.30, 0.035, 1)
            shape = sapien.render.RenderShapeCylinder(
                INTERACTION["indicator_radius_m"], 0.00008, material(color, 1.8)
            )
            shape.local_pose = sapien.Pose(position, rotation.as_quat(scalar_first=True))
            led.attach(shape)
            led.name = f"psd_signal_{name}"
            led.visibility = 0
            root.add_component(led)
            self.lights[name] = led

    def sync(self, powered=False, minutes=0, running=False):
        # The existing process has 45/90-minute presets but this photographed
        # panel has no such windows. Do not light an incorrectly labelled LED.
        for name, led in self.lights.items():
            led.visibility = int(powered and (name == "power" or name == str(minutes)))


def build_uv(scene, station, initial):
    loader = scene.create_urdf_loader()
    loader.name = station.prefix + "novascan_psd_uv4"
    loader.fix_root_link = True
    loader.disable_self_collisions = True
    loader.set_material(0.75, 0.55, 0)
    builder = loader.parse(str(FOLDER / "model.sim.urdf"))["articulation_builders"][0]
    for link in builder.link_builders:
        link.set_name(station.prefix + "uv_" + link.name)
    builder.initial_pose = initial
    unit = builder.build(name=loader.name, fix_root_link=True)
    links = {link.name.removeprefix(station.prefix + "uv_"): link for link in unit.get_links()}
    joints = unit.get_active_joints()
    index = {joint.name: i for i, joint in enumerate(joints)}
    if list(index) != INTERACTION["runtime_joint_order"]:
        raise ValueError(f"PSD-UV4 recording joint order changed: {list(index)}")
    for joint in joints:
        if joint.name == "uv_hinge":
            joint.set_drive_properties(stiffness=0, damping=0.42, force_limit=50)
            joint.set_friction(0.025)
        elif joint.name == "uv_master":
            joint.set_friction(0.007)
            joint.set_drive_properties(stiffness=0, damping=0.005, force_limit=0.03)
        else:
            joint.set_drive_properties(stiffness=1200, damping=3, force_limit=8)
            joint.set_drive_target(0)
    station.chem["uv"] = {"instrument": unit, "links": links, "indices": index, "folder": FOLDER}
    station.chem["uv"]["lights"] = PanelLights(station)
    station.asset_metadata["auxiliary_instrument"] = {
        **load_asset_contract("instruments/novascan_psd_uv4"),
        "model": "Novascan PSD-UV4",
        "size_xyz_m": list(SIZE),
        "grid_m": [0.1016, 0.1016],
        "runtime_model": str(FOLDER / "model.sim.urdf"),
        "stage_surface_root_m": list(STAGE),
        "physics": "Blender visuals; compound collision; passive manual hood; spring keys; timed process",
    }


def reset_uv(station):
    unit = station.chem["uv"]["instrument"]
    unit.set_root_pose(sapien.Pose(station.world(station.layout["ozone"])))
    positions = np.zeros(len(unit.get_active_joints()), dtype=np.float32)
    positions[station.chem["uv"]["indices"]["uv_master"]] = -THROW
    unit.set_qvel(np.zeros_like(positions))
    unit.set_qpos(positions)
    station.chem["uv"]["lights"].sync()


def uv_stage(station):
    """Lower-face target of the workpiece on the separately loaded support link."""
    return station.chem["uv"]["links"]["stage"].pose.sp * sapien.Pose(
        INTERACTION["stage_surface_link_m"]
    )


def handle_pose(station, angle):
    origin = station.chem["uv"]["instrument"].pose.sp * sapien.Pose(HINGE)
    return (
        origin
        * sapien.Pose(q=[math.cos(angle / 2), -math.sin(angle / 2), 0, 0])
        * sapien.Pose(HANDLE)
    )


def key_surface(station, name):
    """Measured moving-key surface and outward normal in world coordinates."""
    link = station.chem["uv"]["links"][name]
    pose = link.pose.sp
    rotation = pose.to_transformation_matrix()[:3, :3]
    normal = rotation @ np.asarray(INTERACTION["key_outward_normal_root"])
    return pose.p + normal * INTERACTION["key_contact_surface_offset_m"], normal
