"""Common visual and collision helpers used by asset builders."""

import math

import numpy as np
import sapien

WHITE = (0.86, 0.89, 0.89, 1)
STEEL = (0.30, 0.36, 0.39, 1)
DARK = (0.055, 0.075, 0.095, 1)
ORANGE = (0.98, 0.39, 0.07, 1)
BLUE = (0.08, 0.46, 0.67, 1)
RED = (0.44, 0.07, 0.10, 1)


def material(color, emission=0):
    glass = color[3] < 1
    metal = (
        not glass
        and min(color[:3]) > 0.25
        and max(color[:3]) < 0.84
        and max(color[:3]) - min(color[:3]) < 0.14
    )
    return sapien.render.RenderMaterial(
        base_color=color,
        roughness=0.16 if glass else 0.32 if metal else 0.58,
        metallic=0.65 if metal else 0,
        emission=[*(emission * np.asarray(color[:3])), 1],
    )


def box(builder, half, p=(0, 0, 0), color=WHITE, collision=True, q=(1, 0, 0, 0), density=500):
    pose = sapien.Pose(p, q)
    if collision and color[3] == 1 and min(half) >= 0.008 and max(half) >= 0.045:
        from ..asset_geometry import chamfered_box

        builder.add_visual_from_file(
            chamfered_box(tuple(half)), pose=pose, material=material(color)
        )
    else:
        builder.add_box_visual(pose=pose, half_size=half, material=material(color))
    if collision:
        builder.add_box_collision(pose=pose, half_size=half, density=density)


def cylinder(
    builder, radius, half_length, p=(0, 0, 0), color=WHITE, collision=True, density=500, emission=0
):
    pose = sapien.Pose(p, [math.sqrt(0.5), 0, math.sqrt(0.5), 0])
    builder.add_cylinder_visual(
        pose=pose,
        radius=radius,
        half_length=half_length,
        material=material(color, emission=emission),
    )
    if collision:
        builder.add_cylinder_collision(
            pose=pose, radius=radius, half_length=half_length, density=density
        )


def ring(builder, radius, thickness, height, z, color, segments=32, collision=True):
    for i in range(segments):
        angle = 2 * math.pi * i / segments
        box(
            builder,
            (thickness / 2, math.pi * radius / segments + 0.0003, height / 2),
            (radius * math.cos(angle), radius * math.sin(angle), z),
            color,
            collision,
            q=(math.cos(angle / 2), 0, 0, math.sin(angle / 2)),
        )


def actor(scene, name, draw, pose, dynamic=False):
    builder = scene.create_actor_builder()
    draw(builder)
    builder.initial_pose = pose
    return builder.build(name=name) if dynamic else builder.build_kinematic(name=name)
