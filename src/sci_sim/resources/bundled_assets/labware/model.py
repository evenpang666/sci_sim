"""Common laboratory consumable and fixture builders."""

import numpy as np
import sapien

from ....asset_runtime.primitives import BLUE, ORANGE, box, cylinder, material
from ....config import labware_asset_root
from .geometry import (
    PCR_PLATE_PROXY_BOTTOM_HALF,
    PCR_PLATE_PROXY_HEIGHT,
    PCR_PLATE_PROXY_TOP_HALF,
    graduations,
    microtube,
    pcr_well_centers,
    square_frustum_proxy,
    tube_rack,
    vessel,
)


def draw_rack(builder):
    tube_rack(builder)


def draw_tube(builder, color=BLUE):
    microtube(builder, color)


def draw_plate(builder, precision=False):
    mesh = labware_asset_root() / "plate.obj"
    if mesh.is_file():
        builder.add_visual_from_file(str(mesh), material=material((0.56, 0.76, 0.50, 1)))
        if not precision:
            builder.add_box_collision(half_size=[0.057, 0.038, 0.005], density=80)
            return
        # The visual mesh supplies the thin moulded plate.  For the precision
        # variant keep only perimeter rails as the plate-level collision so the
        # 96 downward proxies can enter the matching sockets.
        edge_half_z = 0.0055
        edge_half_x = 0.057
        edge_half_y = 0.038
        edge = 0.0015
        for y in (-edge_half_y + edge, edge_half_y - edge):
            builder.add_box_collision(
                pose=sapien.Pose([0, y, 0.001]),
                half_size=[edge_half_x, edge, edge_half_z],
                density=80,
            )
        for x in (-edge_half_x + edge, edge_half_x - edge):
            builder.add_box_collision(
                pose=sapien.Pose([x, 0, 0.001]),
                half_size=[edge, edge_half_y - edge, edge_half_z],
                density=80,
            )
        proxy = square_frustum_proxy(
            PCR_PLATE_PROXY_TOP_HALF,
            PCR_PLATE_PROXY_BOTTOM_HALF,
            PCR_PLATE_PROXY_HEIGHT,
        )
        for x, y in pcr_well_centers():
            builder.add_convex_collision_from_file(
                proxy,
                pose=sapien.Pose([x, y, -0.010]),
                density=80,
            )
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
