"""Common laboratory consumable and fixture builders."""

import sapien

from ....asset_runtime.primitives import BLUE, ORANGE, box, cylinder, material
from ....config import labware_asset_root
from .geometry import (
    PCR_PLATE_PROXY_BOTTOM_HALF,
    PCR_PLATE_PROXY_HEIGHT,
    PCR_PLATE_PROXY_TOP_HALF,
    PCR_PLATE_PROXY_Z,
    SUBSTRATE_RACK_SIZE,
    SUBSTRATE_RACK_SLOTS,
    microtube,
    pcr_well_centers,
    square_frustum_proxy,
    tube_rack,
)


def draw_rack(builder):
    tube_rack(builder)


def draw_substrate_rack(builder):
    """Build a shallow holder for separate 25 mm square Ossila substrates.

    The holder is intentionally different from ``tube_rack`` and from the
    five-slide cleaning carrier: it presents three open, flat pockets with a
    low front lip and a raised rear stop.  The substrate remains a separate
    dynamic actor and can be grasped from above/through the front opening.
    """
    from ....asset_runtime.primitives import DARK, WHITE

    width, depth, _height = SUBSTRATE_RACK_SIZE
    half_x, half_y = width / 2, depth / 2
    polymer = (0.80, 0.84, 0.82, 1.0)
    edge = (0.60, 0.68, 0.67, 1.0)

    # Low solid base: a substrate is supported on a broad flat surface rather
    # than suspended over a tube opening.
    box(builder, (half_x, half_y, 0.003), (0, 0, 0.003), polymer, density=650)

    # Raised side and rear stops.  The front is deliberately low/open so the
    # gripper has a clean line to the substrate edge.
    box(builder, (0.0025, half_y, 0.004), (-half_x + 0.0025, 0, 0.009), edge, density=650)
    box(builder, (0.0025, half_y, 0.004), (half_x - 0.0025, 0, 0.009), edge, density=650)
    box(builder, (half_x - 0.0025, 0.0025, 0.004), (0, half_y - 0.0025, 0.009), edge, density=650)

    # Two separators create three square pockets.  Their 3 mm width leaves
    # roughly 1 mm of clearance per side around a 25 mm substrate.
    for x in (-0.0145, 0.0145):
        box(builder, (0.0015, half_y - 0.004, 0.0035), (x, 0, 0.008), edge, density=650)

    # Three short front lips retain the substrate while keeping its front edge
    # exposed.  The gaps between them act as visual and fingertip notches.
    for x in (-0.029, 0.0, 0.029):
        box(builder, (0.0105, 0.002, 0.0015), (x, -half_y + 0.002, 0.0045), edge, density=650)

    # Small dark/blue pocket floor marks make the three positions readable in
    # the Xbox view without turning them into collision geometry.
    for x, y, _ in SUBSTRATE_RACK_SLOTS:
        box(builder, (0.0105, 0.0105, 0.0002), (x, y, 0.0063), DARK, collision=False)
        box(builder, (0.006, 0.0004, 0.0003), (x, -0.020, 0.007), WHITE, collision=False)


def draw_pipette_stand(builder):
    """Use the same open fork as the active coating station."""
    from ....pipette_asset import pipette_stand

    pipette_stand(builder)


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
                pose=sapien.Pose([x, y, PCR_PLATE_PROXY_Z]),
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
    from ....beaker_asset import draw_beaker as draw_low_form_beaker

    draw_low_form_beaker(builder)
