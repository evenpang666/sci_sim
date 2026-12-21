"""Passive indexed square-substrate tray for the two film stations.

PASCAL storage_v4 square_25-3mm has 3 columns, 5 rows and pitches of
27.5/30.3 mm. Here the long dimension runs along world X for access
with the robot's parallel jaws. The web and base fit the local bench.
"""

from __future__ import annotations

import numpy as np
import sapien

from .asset_runtime.primitives import box, cylinder, material

ROWS = "ABCDE"
COLS = "123"
SLOTS = tuple(r + c for r in ROWS for c in COLS)
DEFAULT_SLOT = "C2"
PITCH_X = 0.0303
PITCH_Y = 0.0275
FLOOR = 0.011
TRAY_SIZE = (0.1651, 0.099)
SIDE = 0.025
THICKNESS = 0.002
LIP = 0.0012
# Slot is 26.4 mm wide. The two opposite stop pairs have a gap for the fingers.
SLOT_CLEAR = 0.0264
WINDOW = 0.011
_PLATE = (0.56, 0.61, 0.66, 1.0)
_FRAME = (0.028, 0.083, 0.125, 1.0)
_WEB = (0.049, 0.17, 0.226, 1.0)
_INK = (0.91, 0.96, 0.98, 1.0)


def slot_offset(slot=DEFAULT_SLOT):
    if slot not in SLOTS:
        raise ValueError(f"Unknown substrate slot {slot!r}. Choose A1 through E3")
    return np.array(
        [(ROWS.index(slot[0]) - 2) * PITCH_X, (COLS.index(slot[1]) - 1) * PITCH_Y, FLOOR]
    )


def slot_pose(rack, slot=DEFAULT_SLOT):
    return rack.pose.sp * sapien.Pose(slot_offset(slot))


def _print_path():
    """Screen-printed indexing on the frame, as one visual mesh in XY."""
    from pathlib import Path
    from tempfile import NamedTemporaryFile

    import trimesh
    from PIL import Image, ImageDraw, ImageFont

    from .config import asset_root

    path = asset_root() / "generated" / "frame-25mm-3x5-v1.obj"
    if path.is_file():
        return str(path)
    ppm = 16  # texels per mm of the print template
    width, height = [round(d * 1000 * ppm) for d in TRAY_SIZE]
    mask = Image.new("1", (width, height))
    pen = ImageDraw.Draw(mask)

    def print_at(x, y, text, size):
        try:
            font = ImageFont.truetype("DejaVuSans-Bold.ttf", round(size * ppm))
        except OSError:
            font = ImageFont.load_default(int(size * ppm))
        pen.text((width / 2 + x * ppm, height / 2 - y * ppm), text, font=font, anchor="mm", fill=1)

    for i, row in enumerate(ROWS):
        print_at((i - 2) * PITCH_X * 1000, -45.6, row, 5.5)
    for j, col in enumerate(COLS):
        for side in (-1, 1):
            print_at(side * 80.25, (j - 1) * PITCH_Y * 1000, col, 4.15)
    print_at(0, 45.85, "25 × 25 mm      /      15", 4.25)
    # Convert vertical ink spans to triangles. No labels on the glass faces.
    spans = np.diff(np.pad(np.asarray(mask, dtype=np.int8)[::-1].T, ((0, 0), (1, 1))), axis=1)
    col, lo = np.where(spans == 1)
    _, hi = np.where(spans == -1)
    x = np.column_stack((col, col + 1, col + 1, col)).ravel() - width / 2
    y = np.column_stack((lo, lo, hi, hi)).ravel() - height / 2
    vertices = np.column_stack((x, y, np.zeros(len(y)))) * (0.001 / ppm)
    faces = np.arange(len(col))[:, None] * 4 + np.array([0, 1, 2, 0, 2, 3])
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces.reshape(-1, 3), process=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        tmp.write(mesh.export(file_type="obj", include_normals=True).encode())
    Path(tmp.name).replace(path)
    return str(path)


def draw_tray(builder):
    """Full-depth metal floor with divided pockets and finger reliefs on both sides."""
    hx, hy = np.array(TRAY_SIZE) * 0.5
    from .asset_runtime.geometry import chamfered_box

    base = (hx, hy, 0.0045)
    centre = sapien.Pose([0, 0, 0.0045])
    builder.add_visual_from_file(chamfered_box(base), pose=centre, material=material(_FRAME))
    builder.add_box_collision(pose=centre, half_size=base)
    builder.add_visual_from_file(
        _print_path(), pose=sapien.Pose([0, 0, FLOOR + LIP + 0.00004]), material=material(_INK)
    )
    box(builder, (hx - 0.001, hy - 0.001, 0.001), (0, 0, 0.010), _PLATE)
    # Narrow longitudinal webs, and paired, interrupted perpendicular ribs.
    for j in range(4):
        box(
            builder,
            (0.07575, (PITCH_Y - SLOT_CLEAR) / 2, LIP / 2),
            (0, (j - 1.5) * PITCH_Y, FLOOR + LIP / 2),
            _WEB,
        )
    for i in range(6):
        x = (i - 2.5) * PITCH_X
        for j in range(3):
            y = (j - 1) * PITCH_Y
            for side in (-1, 1):
                box(
                    builder,
                    ((PITCH_X - SLOT_CLEAR) / 2, (SLOT_CLEAR - WINDOW) / 4, LIP / 2),
                    (x, y + side * (SLOT_CLEAR + WINDOW) / 4, FLOOR + LIP / 2),
                    _WEB,
                )
    for sign in (-1, 1):
        box(builder, (hx, 0.00385, LIP / 2), (0, sign * (hy - 0.00385), FLOOR + LIP / 2), _FRAME)
        box(
            builder,
            (0.00235, hy - 0.0077, LIP / 2),
            (sign * (hx - 0.00235), 0, FLOOR + LIP / 2),
            _FRAME,
        )
        for sign2 in (-1, 1):
            cylinder(
                builder,
                0.0018,
                0.0001,
                (sign * (hx - 0.0035), sign2 * (hy - 0.0037), FLOOR + LIP),
                _PLATE,
                collision=False,
            )
            box(
                builder,
                (0.00112, 0.00018, 0.00007),
                (sign * (hx - 0.0035), sign2 * (hy - 0.0037), FLOOR + LIP + 0.00011),
                _FRAME,
                collision=False,
            )
    for sign in (-1, 1):
        box(
            builder,
            (0.023, 0.000105, 0.00002),
            (sign * 0.047, 0.0458, FLOOR + LIP + 0.00005),
            _PLATE,
            collision=False,
        )
    for i in range(4):
        box(
            builder,
            (0.00011, 0.00125, 0.00002),
            ((i - 1.5) * PITCH_X, -0.0433, FLOOR + LIP + 0.00005),
            _PLATE,
            collision=False,
        )
    # Pointer to A1 on the robot-facing side.
    for k in range(3):
        box(
            builder,
            (0.0023 - k * 0.00068, 0.00039, 0.00005),
            (-0.0716, -0.0463 + k * 0.00079, FLOOR + LIP + 0.000055),
            (0.98, 0.49, 0.043, 1),
            collision=False,
        )


def draw_nest(builder):
    """Single, accessible hand-off pocket. Same floor datum as the production trays."""
    box(builder, (0.032, 0.026, 0.0045), (0, 0, 0.0045), _FRAME)
    box(builder, (0.031, 0.025, 0.001), (0, 0, 0.010), _PLATE)
    for sign in (-1, 1):
        box(builder, (0.021, 0.002, 0.0008), (0, sign * 0.0157, FLOOR + 0.0008), _WEB)
        for k in (-1, 1):
            box(builder, (0.002, 0.0038, 0.0008), (sign * 0.0157, k * 0.0097, FLOOR + 0.0008), _WEB)


def draw_glass(builder):
    """One unmodified glass square, with its origin at the centre of the lower face."""
    box(
        builder,
        (SIDE / 2, SIDE / 2, THICKNESS / 2),
        (0, 0, THICKNESS / 2),
        (0.54, 0.79, 0.86, 0.27),
        density=2500,
    )
    # Polished edges catch light in the raster preview. These hairlines are
    # inset into the glass, never load-bearing and have no collision geometry.
    for side in (-1, 1):
        for i in (0, 1):
            dims = [0.01248, 0.000105, 0.00098]
            centre = [0, side * 0.01239, 0.001]
            if i:
                dims[:2] = dims[1::-1]
                centre[:2] = centre[1::-1]
            # Builders retain references to half_size until build(). Freeze
            # the cut edge before reusing the list for the thin bevel below.
            # The inset edge remains visible behind a translucent bath.
            box(builder, tuple(dims), centre, (0.21, 0.47, 0.45, 0.57), collision=False)
            # A narrow polished bevel around the upper perimeter.
            dims[2] = 0.000025
            centre[2] = THICKNESS - dims[2]
            box(builder, dims, centre, (0.68, 0.93, 0.95, 1.0), collision=False)


def fits_pocket(relative, slot=DEFAULT_SLOT):
    """Check the four corners, floor height and orientation, in the tray frame."""
    delta = relative.p - slot_offset(slot)
    rot = relative.to_transformation_matrix()[:3, :3]
    extent = np.abs(rot[:2, :2]).sum(axis=1) * SIDE / 2
    return bool(
        rot[2, 2] > 0.9999
        and abs(delta[2]) < 0.00015
        and np.all(np.abs(delta[:2]) + extent <= SLOT_CLEAR / 2 + 0.00005)
    )


def in_pocket(env, glass, rack, slot=DEFAULT_SLOT):
    source = env.station.upstream or env.station
    if (
        source.rack_uv
        and source.task == "slide_cleaning"
        and rack is source.fixtures["source_rack"]
    ):
        from .wash_labware import stock_pose

        delta = stock_pose(rack, slot).inv() * glass.pose.sp
        return (
            np.linalg.norm(delta.p) < 0.0005
            and abs(delta.q[0]) > 0.999
            and env.contact(glass, rack, threshold=0.005)
        )
    return fits_pocket(rack.pose.sp.inv() * glass.pose.sp, slot) and env.contact(
        glass, rack, threshold=0.005
    )


def measure_stock(station, facts):
    """All unused blanks must remain seated in their own indexed pockets."""
    if not station.stock:
        return
    rack = station.fixtures["source_rack"]
    frame = rack.pose.sp.inv()
    for slot, glass in station.stock.items():
        part = glass._bodies[0].entity
        rel = frame * part.pose
        error = np.linalg.norm(rel.p[:2] - slot_offset(slot)[:2])
        facts.stock_max_xy_m = max(facts.stock_max_xy_m, float(error))
        if not fits_pocket(rel, slot) or error > 0.00025:
            facts.stock_disturbed = True
