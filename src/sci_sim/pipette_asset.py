"""Single-channel manual micropipette, disposable tip and open bench stand.

Original geometry, following a Gilson PIPETMAN Classic P200 (nominal 253 mm, 108 g)
and a D200 tip (51 mm). The insertion depth, envelopes and weight distribution
are estimates. The fork is a custom passive acrylic support. See:

https://www.gilson.com/pub/media/docs/PIPETMAN_CLASSIC_Specifications_LT801627_A.pdf#page=2
https://gb.gilson.com/pub/media/docs/Product_Guide_2024.pdf#page=18
https://www.starlabgroup.com/Documents/eng/154759.pdf#page=7

The tool frame lies on the flat underside of the blue handle collar. The tip
points down -Z, the counter faces -Y. The fork opens toward -Y. The button
frame lies at the plunger's top face. Geometry alone cannot transfer a dose.
The active asset contract is labware/manual_p200/asset.contract.json;
digital_micropipette/model.glb is an unused alternative, not this geometry.
"""

from __future__ import annotations

from functools import lru_cache
from hashlib import sha256
from tempfile import NamedTemporaryFile

import numpy as np

PIPETTE_REST_HEIGHT = 0.194
PIPETTE_GRASP_OFFSET = 0.052
PIPETTE_TIP_LOCAL = np.array([0.0, 0.0, -0.169])
PIPETTE_BUTTON_LOCAL = np.array([0.0, 0.0, 0.127])
PIPETTE_STAND_XY = (0.090, 0.090)

# Material colours are linear RGB.
_BLUE = (0.024, 0.122, 0.355, 1.0)
_GRIP = (0.012, 0.056, 0.176, 1.0)
_WHITE = (0.935, 0.948, 0.950, 1.0)
_TIP = (0.965, 0.830, 0.380, 0.64)
_YELLOW = (1.0, 0.657, 0.045, 1.0)
_STEEL = (0.633, 0.672, 0.703, 1.0)
_BLACK = (0.012, 0.021, 0.039, 1.0)
_ACRYLIC = (0.245, 0.647, 0.831, 0.48)
_EDGE = (0.035, 0.342, 0.588, 0.91)
_RUBBER = (0.084, 0.125, 0.170, 1.0)


def _shell(profile, center=(0, 0), *, exponent=1.0, sections=48, flutes=0, annular=False):
    """Closed loft from (Z, X-radius[, Y-radius[, local-Y]]) rings in mm."""
    import trimesh

    a = np.arange(sections) * (2 * np.pi / sections)
    x, y = np.cos(a), np.sin(a)
    scale = 1 + 0.037 * np.cos(flutes * a) if flutes else 1
    x = np.sign(x) * np.abs(x) ** exponent * scale
    y = np.sign(y) * np.abs(y) ** exponent * scale
    verts = []
    for params in profile:
        z, rx, *extra = params
        ry = extra[0] if extra else rx
        dy = extra[1] if len(extra) > 1 else 0.0
        verts.append(np.column_stack((x * rx + center[0], y * ry + center[1] + dy, z + a * 0)))
    i = np.arange((len(profile) - 1) * sections)
    j = i + 1 - ((i + 1) % sections == 0) * sections
    # Bridge the last and first rings on hollow parts (the open tip and rim).
    high = len(i)
    faces = [
        np.column_stack((i, j, i + sections)),
        np.column_stack((j, j + sections, i + sections)),
    ]
    if annular:
        i = np.arange(sections)
        j = (i + 1) % sections
        faces.extend([np.column_stack((i + high, j + high, i)), np.column_stack((j + high, j, i))])
    else:
        lo = np.arange(1, sections - 1)
        faces.extend(
            [np.column_stack((lo * 0, lo + 1, lo)), np.column_stack((lo * 0, lo, lo + 1)) + high]
        )
    faces = np.vstack(faces)
    return trimesh.Trimesh(np.vstack(verts), faces, process=False)


def _plate(x, y, z, w, d, h, bevel=0):
    """Rounded plate in mm."""
    if bevel:
        low, high = z - h / 2, z + h / 2
        a, b = w / 2, d / 2
        t = min(bevel, h * 0.4, a * 0.4, b * 0.4)
        return _shell(
            [(low, a - t, b - t), (low + t, a, b), (high - t, a, b), (high, a - t, b - t)],
            (x, y),
            exponent=0.38,
        )
    import trimesh

    mesh = trimesh.creation.box(extents=(w, d, h))
    mesh.apply_translation([x, y, z])
    return mesh


def _digits(parts):
    """Three inset mechanical number wheels. Their static value is illustrative."""
    parts[_BLACK].append(_plate(0, -14.8, 61, 10.8, 2.1, 25.4, 0.6))
    for index, code in enumerate(("bc", "abcdef", "abcdef")):
        z = 68.2 - index * 7.2
        parts[_WHITE].append(_plate(0, -16, z, 7.8, 0.5, 6.8, 0.12))
        for key, x, offset_z in (
            ("a", 0, 2.4),
            ("b", 1.55, 1.2),
            ("c", 1.55, -1.2),
            ("d", 0, -2.4),
            ("e", -1.55, -1.2),
            ("f", -1.55, 1.2),
            ("g", 0, 0),
        ):
            if key in code:
                dx, dz = (0.66, 2.4) if x else (3.2, 0.66)
                parts[_BLACK].append(_plate(x, -16.36, z + offset_z, dx, 0.23, dz))

    # Small raised identification on the handgrip, separate from the readout.
    parts[_GRIP].append(_plate(0, -14.3, 30, 16, 1.7, 6.6, 0.52))
    for letter, code in enumerate(("abefg", "abdeg", "abcdef", "abcdef")):
        origin = -5.55 + 3.7 * letter
        for key, x, z in (
            ("a", 0, 1.8),
            ("b", 1.1, 0.9),
            ("c", 1.1, -0.9),
            ("d", 0, -1.8),
            ("e", -1.1, -0.9),
            ("f", -1.1, 0.9),
            ("g", 0, 0),
        ):
            if key in code:
                dx, dz = (0.42, 1.82) if x else (2.3, 0.42)
                parts[_WHITE].append(_plate(origin + x, -15.26, 30 + z, dx, 0.23, dz))
    # µL mark under the counter.
    parts[_GRIP].append(_plate(0, -14.45, 43, 9.6, 1.5, 6.9, 0.3))
    for x, z, w, h in (
        (-2.8, -0.5, 0.48, 3.9),
        (-1.7, -1, 2.2, 0.48),
        (-0.6, 0.25, 0.48, 2.8),
        (1.1, 0.6, 0.49, 4),
        (2.15, -1.3, 2.6, 0.49),
    ):
        parts[_WHITE].append(_plate(x, -15.29, 43 + z, w, 0.24, h))


def _button(parts):
    parts[_STEEL].append(_shell([(-30, 3.65), (-8.7, 3.65)]))
    parts[_GRIP].append(_shell([(-10.1, 4.5), (-9.2, 7.9), (-7.6, 8.7), (-5.5, 8.7)]))
    parts[_YELLOW].append(
        _shell([(-6.7, 8.8), (-5.9, 9.4), (-1.6, 9.4), (-0.3, 8.5), (-0.10, 7.7)])
    )
    parts[_GRIP].append(_shell([(-0.1, 5.9), (0, 5.8)]))


def _body(parts):
    # The tip overlaps the cone by 8 mm. The inner lumen and ejector ring are visible.
    parts[_TIP].append(
        _shell(
            [
                (-169, 0.47),
                (-168.8, 0.50),
                (-143, 2.14),
                (-131, 3.17),
                (-129.5, 3.55),
                (-121, 3.9),
                (-120.6, 4.1),
                (-118, 4.1),
                (-118, 3.3),
                (-127, 2.7),
                (-143, 1.62),
                (-169, 0.29),
            ],
            annular=True,
        )
    )
    parts[_YELLOW].append(
        _shell(
            [(-121.5, 3.9), (-121, 4.11), (-119.8, 4.11), (-119.8, 3.85), (-121.5, 3.80)],
            annular=True,
        )
    )
    parts[_WHITE].append(
        _shell(
            [
                (-126, 2.3),
                (-118, 3.1),
                (-111, 3.6),
                (-64, 4.2),
                (-40, 4.9),
                (-28, 5.0),
                (-24, 6.2),
                (-18, 6.5),
                (-17, 7.0),
                (-2, 7.1),
                (3, 8),
            ]
        )
    )
    # Separate metal tip-ejector sleeve and eccentric push rod.
    parts[_STEEL].append(
        _shell(
            [
                (-117.8, 4.3),
                (-117, 4.65),
                (-110, 4.65),
                (-109, 4.15),
                (-109, 3.75),
                (-117.8, 3.75),
            ],
            annular=True,
        )
    )
    parts[_STEEL].append(_shell([(-114, 1.2), (-22, 1.2)], (0, 5.2)))
    parts[_WHITE].append(_shell([(-113, 1.3, 2.2), (-110, 1.4, 2.3)], (0, 4.5)))
    parts[_GRIP].append(_shell([(-18, 6.9), (-17.6, 7.35), (-16, 7.35)]))
    parts[_STEEL].append(_shell([(-11, 7.25), (-5, 7.25)]))
    parts[_BLUE].append(_shell([(0, 13.9), (0.9, 14.3), (6, 14.3), (7, 13.5)]))
    parts[_WHITE].append(_shell([(6.8, 13.2), (7.3, 13.6), (9.6, 13.6), (10, 13.2)]))
    parts[_BLUE].append(
        _shell(
            [
                (9.8, 13, 13),
                (14, 13.6, 14.0),
                (26, 13.3, 14.6),
                (36, 12.5, 14.4),
                (43, 12.7, 14.7),
                (68, 12.7, 15),
                (76, 13.5, 15.8),
                (85, 14.9, 16.2),
                (90, 14.9, 16.2),
                (92, 14, 15.7),
            ],
            exponent=0.72,
        )
    )
    for side in [-1, 1]:
        parts[_GRIP].append(_plate(side * 12.1, -0.7, 52, 2.1, 16.1, 45, 0.7))
        for z in [35, 38, 41, 63, 66, 69]:
            parts[_BLUE].append(_plate(side * 13.06, -0.7, z, 0.32, 11.7, 0.83))
    _digits(parts)
    # Thumb-side ejector and a swept finger hook behind the handle.
    parts[_WHITE].append(
        _shell(
            [
                (62, 4.8, 3.0, 26.5),
                (64, 6, 3.5, 26.4),
                (72, 7.9, 4.1, 25.8),
                (76, 8.6, 5.0, 24.8),
                (79, 9.3, 7.1, 22),
                (81, 10, 12.3, 17.1),
                (86, 10.7, 12.7, 16.7),
                (89, 9, 11, 16.8),
            ],
            exponent=0.85,
        )
    )
    parts[_WHITE].append(
        _shell(
            [
                (87, 14.8, 16.3),
                (90, 15.2, 16.7),
                (94, 14.9, 16.5),
                (97, 12.7, 14.9),
                (99, 11.8, 13.1),
                (100, 10.1, 11.1),
            ],
            exponent=0.79,
        )
    )
    parts[_WHITE].append(_shell([(83, 5.7, 4.1), (94, 5.6, 4.5)], (0, -15.6)))
    parts[_GRIP].append(_shell([(93.8, 5, 3.5), (99, 5, 3.4)], (0, -16)))
    parts[_WHITE].append(
        _shell(
            [
                (98.7, 6.8, 4),
                (100.3, 7.5, 4.5),
                (102.1, 7.5, 4.5),
                (103, 6.9, 4.1),
            ],
            (0, -16.3),
        )
    )
    parts[_BLUE].append(_shell([(99, 9.5), (102, 9.5), (103, 8.8)]))
    parts[_GRIP].append(
        _shell(
            [
                (102, 8.7),
                (102.8, 9.1),
                (106.5, 9.1),
                (107.3, 8.7),
            ],
            sections=120,
            flutes=30,
        )
    )
    parts[_WHITE].append(_shell([(107.2, 7.8), (108, 7.8)]))


def _stand(parts):
    # Rounded, weighted foot with rubber pads and raised splash rim.
    parts[_GRIP].append(_plate(0, 0, 6, 90, 90, 8, 2.2))
    parts[_STEEL].append(_plate(0, 0, 4.2, 90.1, 90.1, 1.3, 0.3))
    for x in [-29, 29]:
        for y in [-28, 28]:
            parts[_RUBBER].append(_shell([(0, 6.3), (2.5, 6.5)], (x, y)))
    parts[_WHITE].append(_shell([(10.05, 24), (10.7, 25), (11, 24)], (0, -5)))
    parts[_EDGE].append(
        _shell([(10, 25.6), (11.8, 25.6), (12.2, 24.2), (11, 23.5)], (0, -5), annular=True)
    )
    # Clear upright, edge tint and two recessed fixing screws.
    parts[_ACRYLIC].append(_plate(0, 35.5, 101.8, 53, 8, 184, 1.2))
    for side in [-1, 1]:
        parts[_EDGE].append(_plate(side * 26.0, 35.5, 101.8, 0.9, 7.7, 181.8, 0.32))
        parts[_STEEL].append(_shell([(16, 2.9), (18, 3.2)], (side * 18, 30)))
    parts[_WHITE].append(_plate(0, 33, 13, 63, 17, 7, 1.7))
    # Open front with 18 mm between the parallel lined fork tines.
    parts[_ACRYLIC].append(_plate(0, 22, 189.5, 52, 19, 7, 1.1))
    for side in [-1, 1]:
        parts[_ACRYLIC].append(_plate(side * 17.5, -2.45, 189.5, 17, 30, 7, 1.0))
        parts[_EDGE].append(_plate(side * 25.65, 7, 189.5, 0.9, 45, 6.7, 0.36))
        parts[_EDGE].append(_plate(side * 17.5, -17.5, 189.5, 14.8, 2.2, 6.9, 0.76))
        parts[_RUBBER].append(_plate(side * 14.25, -0.4, 193.5, 10.5, 25.2, 1, 0.24))
    parts[_EDGE].append(_plate(0, 39.45, 190, 50, 1.1, 7.4, 0.4))


@lru_cache(8)
def _visuals(which):
    from collections import defaultdict
    from pathlib import Path

    import trimesh

    from .config import asset_root

    parts = defaultdict(list)
    {"body": _body, "button": _button, "stand": _stand}[which](parts)
    root = asset_root() / "generated"
    root.mkdir(parents=True, exist_ok=True)
    files = []
    for color, groups in parts.items():
        mesh = trimesh.util.concatenate(groups)
        mesh.apply_scale(0.001)
        data = mesh.export(file_type="obj", include_normals=True).encode("utf-8")
        path = root / f"pipette-{which}-{sha256(data).hexdigest()[:16]}.obj"
        if not path.exists():
            with NamedTemporaryFile(dir=root, delete=False) as tmp:
                tmp.write(data)
            Path(tmp.name).replace(path)
        files.append((color, str(path)))
    return files


def _add_visuals(builder, which, offset=(0, 0, 0)):
    import sapien

    for color, path in _visuals(which):
        mat = sapien.render.RenderMaterial(
            base_color=color,
            metallic=0.7 if color == _STEEL else 0,
            roughness=0.23 if color == _STEEL or color[3] < 1 else 0.42,
        )
        builder.add_visual_from_file(path, pose=sapien.Pose(offset), material=mat)


def _box(builder, center, size, density=800):
    import sapien

    builder.add_box_collision(
        pose=sapien.Pose(np.asarray(center) * 0.001),
        half_size=np.asarray(size) * 0.0005,
        density=density,
    )


def _cyl(builder, radius, low, high, density=800):
    import sapien

    builder.add_cylinder_collision(
        pose=sapien.Pose([0, 0, (low + high) * 0.0005], [np.sqrt(0.5), 0, np.sqrt(0.5), 0]),
        radius=radius * 0.001,
        half_length=(high - low) * 0.0005,
        density=density,
    )


@lru_cache(1)
def _cap_sector():
    """A circular segment bounded by a 90-degree arc and its chord (metres)."""
    from pathlib import Path

    import trimesh

    from .config import asset_root

    path = asset_root() / "generated" / "p200-cap-quadrant-9.3x8.obj"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        angle = np.linspace(-np.pi / 4, np.pi / 4, 17)
        arc = .0093 * np.column_stack((np.cos(angle), np.sin(angle)))
        mesh = trimesh.convex.convex_hull(np.vstack([
            np.column_stack((arc, np.full(len(arc), z))) for z in (-.004, .004)
        ]))
        with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
            tmp.write(mesh.export(file_type="obj").encode("utf-8"))
        Path(tmp.name).replace(path)
    return str(path)


def _plunger(builder, top):
    import sapien

    _add_visuals(builder, "button", (0, 0, top * 0.001))
    # The plane of the thumb cap needs a stable axial contact normal
    # under narrow flat fingers. Tile that same 18.6 x 8 mm cylinder with
    # an inscribed square and four non-overlapping circular segments.
    centre = [0, 0, (top - 4) * .001]
    a = .0093 / np.sqrt(2)
    builder.add_box_collision(pose=sapien.Pose(centre), half_size=(a, a, .004), density=1400)
    for i in range(4):
        half_angle = i * np.pi / 4
        q = [np.cos(half_angle), 0, 0, np.sin(half_angle)]
        builder.add_convex_collision_from_file(
            _cap_sector(), pose=sapien.Pose(centre, q), density=1400
        )
    _cyl(builder, 3.65, top - 18.7, top - 8, 2200)


def draw_button(builder):
    """Independent plunger cap with local origin at the upper contact surface."""
    _plunger(builder, 0)


def draw_pipette(builder, *, include_button=True):
    """Add the manual body and fitted tip to a SAPIEN actor or link builder."""
    _add_visuals(builder, "body")
    _cyl(builder, 14, 0, 10, 1300)
    _box(builder, (0, 0, 44), (26.1, 28.7, 68), 1250)
    _cyl(builder, 15, 78, 99, 1210)
    _cyl(builder, 9, 99, 108)
    _box(builder, (0, -16, 94), (12, 8, 18), 670)
    _box(builder, (0, 20.5, 84), (18, 17, 9), 620)
    _box(builder, (0, 26, 72), (14, 6, 17), 620)
    _cyl(builder, 7.2, -23, 0)
    _cyl(builder, 5.1, -118, -23, 820)
    _cyl(builder, 3.83, -133, -118, 420)
    _cyl(builder, 2.7, -146, -133, 350)
    _cyl(builder, 1.45, -161, -146, 350)
    _cyl(builder, 0.67, -169, -161, 350)
    if include_button:
        _plunger(builder, PIPETTE_BUTTON_LOCAL[2] * 1000)


def pipette_stand(builder):
    """Passive fork and its stand. There is no snap, attachment or position drive."""
    _add_visuals(builder, "stand")
    _box(builder, (0, 0, 5), (89, 89, 10))
    _box(builder, (0, 35.5, 102), (53, 8, 184))
    _box(builder, (0, 21, 190), (52, 20, 8))
    for side in [-1, 1]:
        _box(builder, (side * 17.5, -3.5, 190), (17, 29, 8))
