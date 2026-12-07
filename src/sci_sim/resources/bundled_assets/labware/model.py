"""Common laboratory consumable and fixture builders."""

import numpy as np

from ....asset_runtime.primitives import BLUE, ORANGE, box, cylinder, material
from ....config import labware_asset_root
from .geometry import graduations, microtube, tube_rack, vessel


def draw_rack(builder):
    tube_rack(builder)


def draw_tube(builder, color=BLUE):
    microtube(builder, color)


def draw_plate(builder):
    mesh = labware_asset_root() / "plate.obj"
    if mesh.is_file():
        builder.add_visual_from_file(str(mesh), material=material((0.56, 0.76, 0.50, 1)))
        builder.add_box_collision(half_size=[0.057, 0.038, 0.005], density=80)
        return
    box(builder, (0.057, 0.038, 0.005), (0, 0, 0), (0.56, 0.76, 0.50, 1), density=80)
    for i in range(12):
        for j in range(8):
            cylinder(
                builder,
                0.0028,
                0.001,
                ((i - 5.5) * 0.009, (j - 3.5) * 0.009, 0.006),
                (0.18, 0.34, 0.24, 1),
                collision=False,
            )


def draw_plate_nest(builder):
    box(builder, (0.040, 0.022, 0.020), (0, 0, 0.020), ORANGE)
    for x in (-0.060, 0.060):
        box(builder, (0.0015, 0.030, 0.006), (x, 0, 0.046), ORANGE)


def draw_beaker(builder):
    vessel(builder, 0.025, 0.070)
    graduations(builder, 0.025, np.linspace(0.015, 0.060, 10), BLUE)
