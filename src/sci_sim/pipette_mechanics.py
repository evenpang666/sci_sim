"""Free handheld pipette. Only a physical push can compress the plunger."""

from __future__ import annotations

import math

import numpy as np
import sapien

from .pipette_asset import PIPETTE_BUTTON_LOCAL, PIPETTE_REST_HEIGHT, draw_button, draw_pipette

HOLDER_Q = [math.sqrt(0.5), 0, 0, -math.sqrt(0.5)]


def build_hand_pipette(scene, station, initial):
    from .bundled_assets import load_asset_contract

    builder = scene.create_articulation_builder()
    body = builder.create_link_builder()
    body.set_name(station.prefix + "pipette")
    draw_pipette(body, include_button=False)
    cap = builder.create_link_builder(body)
    cap.set_name(station.prefix + "pipette_plunger")
    cap.set_joint_name("thumb_plunger")
    axis = [math.sqrt(0.5), 0, math.sqrt(0.5), 0]
    cap.set_joint_properties(
        "prismatic",
        limits=[[0.0, 0.009]],
        pose_in_parent=sapien.Pose(PIPETTE_BUTTON_LOCAL, axis),
        pose_in_child=sapien.Pose(q=axis),
    )
    draw_button(cap)
    builder.initial_pose = initial
    tool = builder.build(name=station.prefix + "hand_pipette", fix_root_link=False)
    joint = tool.get_active_joints()[0]
    # Spring to the released stop. Travel and stiffness are engineering estimates.
    joint.set_drive_properties(stiffness=340.0, damping=2.0, force_limit=4.0)
    joint.set_drive_target(0.0)
    station.chem["pipette_tool"] = tool
    station.chem["pipette_button"] = tool.get_links()[1]
    station.objects["pipette"] = tool.get_links()[0]
    station.asset_metadata["hand_pipette"] = {
        **load_asset_contract("labware/manual_p200"),
        "loaded_mass_kg": float(sum(link.mass.item() for link in tool.get_links())),
    }


def reset_hand_pipette(station):
    tool = station.chem["pipette_tool"]
    tool.set_root_pose(
        sapien.Pose(
            station.world(station.layout["pipette"]) + [0, 0, PIPETTE_REST_HEIGHT], HOLDER_Q
        )
    )
    tool.set_root_linear_velocity(np.zeros(3, dtype=np.float32))
    tool.set_root_angular_velocity(np.zeros(3, dtype=np.float32))
    tool.set_qpos(np.zeros(1, dtype=np.float32))
    tool.set_qvel(np.zeros(1, dtype=np.float32))
