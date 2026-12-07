"""Shared lab table and robot-support assembly."""

import math

import numpy as np
import sapien

from ....asset_runtime.primitives import DARK, STEEL, WHITE, actor, box, cylinder, material
from ....config import STAND_CROSSBAR_Z, STAND_TUBE_DIAMETER, TABLE_SIZE, TABLE_TOP
from .geometry import crossbar_mesh_file


def build_table_and_stand(scene, origin, prefix):
    def table(builder):
        box(
            builder,
            (TABLE_SIZE[0] / 2, TABLE_SIZE[1] / 2, TABLE_SIZE[2] / 2),
            (0, 0, TABLE_TOP - TABLE_SIZE[2] / 2),
        )
        for x in (-0.60, 0.60):
            for y in (-0.30, 0.30):
                box(builder, (0.028, 0.028, 0.355), (x, y, 0.355), STEEL)
        box(builder, (0.61, 0.025, 0.045), (0, 0.30, 0.57), STEEL)
        for y in (-0.4508, 0.4508):
            box(builder, (0.70, 0.001, 0.007), (0, y, TABLE_TOP - 0.009), DARK, collision=False)
        for x in (-0.66, 0.66):
            for y in (-0.41, 0.41):
                cylinder(builder, 0.003, 0.0002, (x, y, TABLE_TOP + 0.0003), STEEL, collision=False)

    def stand(builder):
        box(builder, (0.48, 0.35, 0.025), (0, -0.85, 0.13), DARK)
        box(builder, (0.45, 0.32, 0.26), (0, -0.85, 0.415), WHITE)
        for x in (-0.46, 0.46):
            for y in (-1.18, -0.52):
                box(builder, (0.018, 0.018, 0.285), (x, y, 0.435), STEEL)
                wheel_pose = sapien.Pose([x, y, 0.075], [math.sqrt(0.5), 0, 0, math.sqrt(0.5)])
                builder.add_cylinder_visual(
                    pose=wheel_pose, radius=0.045, half_length=0.022, material=material(DARK)
                )
                builder.add_cylinder_collision(pose=wheel_pose, radius=0.045, half_length=0.022)
                box(builder, (0.025, 0.025, 0.03), (x, y, 0.11), STEEL)
        for x in (-0.218, 0.218):
            box(builder, (0.212, 0.009, 0.245), (x, -1.179, 0.415), (0.77, 0.79, 0.73, 1))
            box(builder, (0.012, 0.014, 0.046), (x * 0.19, -1.195, 0.415), DARK)
        box(builder, (0.49, 0.36, 0.023), (0, -0.85, 0.735), STEEL)
        for y in np.linspace(-1.18, -0.52, 24):
            box(builder, (0.465, 0.0018, 0.001), (0, y, 0.759), DARK, collision=False)
        cylinder(builder, 0.115, 0.012, (0, -0.74, 0.772), WHITE)
        radius = STAND_TUBE_DIAMETER / 2
        bottom = 0.784
        cylinder(
            builder,
            radius,
            (STAND_CROSSBAR_Z - bottom) / 2,
            (0, -0.74, (STAND_CROSSBAR_Z + bottom) / 2),
            WHITE,
        )
        horizontal = sapien.Pose([0, -0.74, STAND_CROSSBAR_Z])
        crossbar = crossbar_mesh_file()
        builder.add_visual_from_file(crossbar, pose=horizontal, material=material(WHITE))
        builder.add_convex_collision_from_file(crossbar, pose=horizontal)

    return [
        actor(scene, prefix + "table", table, sapien.Pose(origin)),
        actor(scene, prefix + "stand", stand, sapien.Pose(origin)),
    ]
