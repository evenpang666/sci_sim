"""Metre-scale labware: open vessels and hollow moulded microtubes.

Dimensions and deliberately retained robot handling adapters are documented in
``docs/LABWARE_ASSETS.md``. Cached meshes never supply a solid vessel hull.
"""

import math
from functools import lru_cache
from hashlib import sha256

import numpy as np
import sapien
import trimesh

from ....config import asset_root

GLASS = (0.72, 0.89, 0.93, 0.28)
TUBE_BOTTOM = -0.024
TUBE_RADIUS = 0.0050
TUBE_TOP = 0.020
RACK_SIZE = (0.112, 0.072, 0.028)
RACK_SLOTS = [(x, y, 0.030) for y in (-0.018, 0.018) for x in (-0.036, 0, 0.036)]
SLIDE_CENTERS = (-0.020, -0.010, 0, 0.010, 0.020)

# Ossila's 25 mm square substrate is not a tube.  This is a compact, shallow
# cassette with three horizontal pockets and open front access.  The geometry
# is a task-scale PTFE/PP holder approximation, not a claim about a supplied
# Ossila accessory.  The actor remains a separate substrate so a robot can
# remove one piece at a time.
SUBSTRATE_RACK_SIZE = (0.100, 0.066, 0.014)
SUBSTRATE_RACK_SLOTS = [(-0.029, 0.0, 0.007), (0.0, 0.0, 0.007), (0.029, 0.0, 0.007)]
SUBSTRATE_RACK_SUBSTRATE_Z = 0.007

# Standard 96-well plate layout. These are engineering proxies for the
# precision-contact task; the source visual mesh remains the appearance source.
PCR_ROWS = 8
PCR_COLUMNS = 12
PCR_WELL_PITCH_X = 0.009
PCR_WELL_PITCH_Y = 0.009
PCR_SOCKET_HEIGHT = 0.006
PCR_SOCKET_TOP_HALF = 0.0040
PCR_SOCKET_BOTTOM_HALF = 0.00325
PCR_SOCKET_WALL = 0.0006
PCR_PLATE_PROXY_HEIGHT = 0.006
# Keep the plate-side proxy inside the socket at both ends.  The slightly
# smaller section and stronger taper leave roughly 0.45--0.60 mm per-side
# clearance against the socket's 3.25--4.00 mm half-widths.
PCR_PLATE_PROXY_TOP_HALF = 0.00340
PCR_PLATE_PROXY_BOTTOM_HALF = 0.00280
# ``plate.obj`` reaches z=-5 mm at the bottom of its visible wells.  The
# collision frustum starts at that same local height so the visual and physics
# bottoms share a datum instead of the proxy hanging 5 mm below the mesh.
PCR_PLATE_PROXY_Z = -0.005


def pcr_well_centers():
    """Return 96 row-major well centers in the plate/model frame."""
    return tuple(
        ((column - (PCR_COLUMNS - 1) / 2) * PCR_WELL_PITCH_X,
         (row - (PCR_ROWS - 1) / 2) * PCR_WELL_PITCH_Y)
        for row in range(PCR_ROWS)
        for column in range(PCR_COLUMNS)
    )


def _cached_convex_proxy(name, vertices, key_parts):
    """Cache a small convex collision proxy in the writable generated root."""
    key = sha256(repr((name, tuple(key_parts))).encode()).hexdigest()[:16]
    path = asset_root() / "generated" / f"{name}-{key}.obj"
    if not path.is_file():
        mesh = trimesh.convex.convex_hull(np.asarray(vertices, dtype=float))
        path.parent.mkdir(parents=True, exist_ok=True)
        mesh.export(path)
    return str(path)


def square_frustum_proxy(top_half, bottom_half, height):
    """Return a solid, convex truncated-square proxy, bottom at local z=0."""
    top_half = float(top_half)
    bottom_half = float(bottom_half)
    height = float(height)
    vertices = [
        [-bottom_half, -bottom_half, 0],
        [bottom_half, -bottom_half, 0],
        [bottom_half, bottom_half, 0],
        [-bottom_half, bottom_half, 0],
        [-top_half, -top_half, height],
        [top_half, -top_half, height],
        [top_half, top_half, height],
        [-top_half, top_half, height],
    ]
    return _cached_convex_proxy(
        "pcr-square-frustum",
        vertices,
        (top_half, bottom_half, height),
    )


def square_socket_wall_proxy(side, top_half, bottom_half, wall, height):
    """Return one convex tapered wall of a hollow square socket.

    ``side`` is one of ``north``, ``south``, ``east`` or ``west``. The four
    returned walls are assembled around a hole by the C1000 builder; keeping
    them separate preserves the negative space needed for insertion.
    """
    top_half = float(top_half)
    bottom_half = float(bottom_half)
    wall = float(wall)
    height = float(height)
    if side in ("north", "south"):
        sign = 1 if side == "north" else -1
        vertices = [
            [-bottom_half, sign * bottom_half, 0],
            [bottom_half, sign * bottom_half, 0],
            [bottom_half, sign * (bottom_half + wall), 0],
            [-bottom_half, sign * (bottom_half + wall), 0],
            [-top_half, sign * top_half, height],
            [top_half, sign * top_half, height],
            [top_half, sign * (top_half + wall), height],
            [-top_half, sign * (top_half + wall), height],
        ]
    elif side in ("east", "west"):
        sign = 1 if side == "east" else -1
        vertices = [
            [sign * bottom_half, -bottom_half, 0],
            [sign * (bottom_half + wall), -bottom_half, 0],
            [sign * (bottom_half + wall), bottom_half, 0],
            [sign * bottom_half, bottom_half, 0],
            [sign * top_half, -top_half, height],
            [sign * (top_half + wall), -top_half, height],
            [sign * (top_half + wall), top_half, height],
            [sign * top_half, top_half, height],
        ]
    else:
        raise ValueError(f"invalid square socket wall side: {side}")
    return _cached_convex_proxy(
        f"pcr-socket-wall-{side}",
        vertices,
        (side, top_half, bottom_half, wall, height),
    )


@lru_cache(maxsize=128)
def lathe_mesh(profile, spout=0.0):
    """Closed surface of revolution; the optional pouring lip deforms only its top."""
    mesh = trimesh.creation.revolve(np.asarray(profile), sections=96)
    if spout:
        vertices = mesh.vertices
        height = vertices[:, 2].max()
        angle = np.arctan2(vertices[:, 1], vertices[:, 0])
        weight = np.clip((vertices[:, 2] - height + 0.018) / 0.018, 0, 1)
        delta = spout * np.exp(-((angle / 0.22) ** 2)) * weight**2
        vertices[:, 0] += delta
    mesh.fix_normals()
    key = sha256(repr((profile, spout)).encode()).hexdigest()[:16]
    path = asset_root() / "generated" / f"labware-v1-{key}.obj"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        mesh.export(path)
    return str(path)


def turned(b, profile, color, p=(0, 0, 0), spout=0):
    from ....asset_runtime.primitives import material

    path = lathe_mesh(tuple(tuple(point) for point in profile), spout)
    b.add_visual_from_file(path, pose=sapien.Pose(p), material=material(color))
    return path


def vessel(b, radius, height, floor=0.002, wall=0.0015, color=GLASS):
    """Continuous thin glass, flat base, rolled lip and spout; physically open inside."""
    turned(
        b,
        [
            (0, 0),
            (radius - 0.001, 0),
            (radius, 0.001),
            (radius, height - 0.002),
            (radius + 0.0007, height - 0.0007),
            (radius, height),
            (radius - wall, height - 0.001),
            (radius - wall, floor),
            (0, floor),
        ],
        color,
        spout=0.004,
    )
    q = [math.sqrt(0.5), 0, math.sqrt(0.5), 0]
    b.add_cylinder_collision(
        radius=radius, half_length=floor / 2, pose=sapien.Pose([0, 0, floor / 2], q), density=2500
    )
    # Tangential wall pieces preserve the opening, unlike a convex hull of the glass.
    n = 40
    for i in range(n):
        a = i * 2 * math.pi / n
        r = radius - wall / 2
        b.add_box_collision(
            half_size=[wall / 2, math.pi * r / n + 0.0001, (height - floor) / 2],
            pose=sapien.Pose(
                [r * math.cos(a), r * math.sin(a), (height + floor) / 2],
                [math.cos(a / 2), 0, 0, math.sin(a / 2)],
            ),
            density=2500,
        )


@lru_cache(maxsize=32)
def graduation_mesh(radius, heights):
    """Merge curved ink strokes into one render mesh instead of dozens of boxes."""
    vertices, faces = [], []
    for i, z in enumerate(heights):
        width = 0.010 if i % 2 == 0 else 0.006
        angles = np.linspace(-width / (2 * radius), width / (2 * radius), 13)
        start = len(vertices)
        for a in angles:
            for edge in (-0.00025, 0.00025):
                vertices.append(
                    [(radius + 0.00015) * math.sin(a), -(radius + 0.00015) * math.cos(a), z + edge]
                )
        for j in range(12):
            k = start + j * 2
            faces.extend([(k, k + 2, k + 3), (k, k + 3, k + 1)])
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
    key = sha256(repr((radius, heights)).encode()).hexdigest()[:16]
    path = asset_root() / "generated" / f"graduations-v1-{key}.obj"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        mesh.export(path)
    return str(path)


def graduations(b, radius, heights, color=(0.88, 0.94, 0.95, 1)):
    from ....asset_runtime.primitives import material

    b.add_visual_from_file(graduation_mesh(radius, tuple(heights)), material=material(color))


def microtube(b, color):
    from ....asset_runtime.primitives import box, cylinder

    # 10.8 mm barrel, 44 mm overall; a rounded conical end replaces the old stub.
    profile = [
        (0, TUBE_BOTTOM),
        (0.0012, TUBE_BOTTOM),
        (0.002, -0.0225),
        (TUBE_RADIUS, -0.010),
        (TUBE_RADIUS, 0.014),
        (0.0048, 0.015),
        (0.0048, -0.0095),
        (0.001, -0.022),
        (0, -0.022),
    ]
    turned(b, profile, (0.82, 0.91, 0.91, 0.64))
    # The collision cone follows the silhouette; the barrel is a conservative
    # solid proxy with reduced density to represent hollow polypropylene.
    cone = lathe_mesh(((0, TUBE_BOTTOM), (0.0012, TUBE_BOTTOM), (TUBE_RADIUS, -0.010), (0, -0.010)))
    b.add_convex_collision_from_file(cone, density=450)
    q = [math.sqrt(0.5), 0, math.sqrt(0.5), 0]
    b.add_cylinder_collision(
        radius=TUBE_RADIUS, half_length=0.012, pose=sapien.Pose([0, 0, 0.002], q), density=450
    )
    cylinder(b, 0.0075, 0.003, (0, 0, 0.017), color, density=1000)
    for a in np.linspace(0, 2 * math.pi, 24, endpoint=False):
        box(
            b,
            (0.0003, 0.00035, 0.0023),
            (0.0075 * math.cos(a), 0.0075 * math.sin(a), 0.017),
            color,
            collision=False,
            q=(math.cos(a / 2), 0, 0, math.sin(a / 2)),
        )
    graduations(b, TUBE_RADIUS, (-0.006, -0.001, 0.004, 0.009))
    # Subtle writing patch on the rear face.
    box(b, (0.0022, 0.00015, 0.004), (0, 0.0053, 0.006), (0.9, 0.95, 0.94, 1), collision=False)


def tube_rack(b):
    from ....asset_runtime.primitives import BLUE, DARK, box, cylinder

    polymer = (0.22, 0.53, 0.66, 1)
    box(b, (0.056, 0.036, 0.003), (0, 0, 0.003), polymer)
    # Two open decks joined by corner pillars; circular sleeves support tubes.
    for z in (0.010, 0.025):
        for y in (-0.033, 0, 0.033):
            box(b, (0.054, 0.0015, 0.0015), (0, y, z), polymer)
        for x in (-0.053, -0.018, 0.018, 0.053):
            box(b, (0.0015, 0.033, 0.0015), (x, 0, z), polymer)
        for x, y, _ in RACK_SLOTS:
            tube_collar(b, (x, y, z), polymer, lower=z < 0.02)
            for dx in (-0.013, 0.013):
                box(b, (0.004, 0.0013, 0.0015), (x + dx, y, z), polymer)
    for x in (-0.052, 0.052):
        for y in (-0.032, 0.032):
            cylinder(b, 0.0025, 0.011, (x, y, 0.017), polymer)
            cylinder(b, 0.0035, 0.0006, (x, y, 0.0006), DARK, collision=False)
    for i, (x, y, _) in enumerate(RACK_SLOTS):
        for tick in range(i % 3 + 1):
            box(
                b,
                (0.0005, 0.002, 0.00015),
                (x + (tick - 1) * 0.002, y - 0.014, 0.0267),
                BLUE,
                collision=False,
            )


def tube_collar(b, p, color, lower=False):
    """A stepped insert shared by the benchtop rack and rotor wells."""
    inner = 0.0038 if lower else 0.0062
    low = -0.0015 if lower else -0.005
    profile = ((inner, low), (0.009, low), (0.009, 0.0015), (inner, 0.0015), (inner, low))
    turned(b, profile, color, p)
    r = (inner + 0.009) / 2
    for i in range(12):
        a = i * 2 * math.pi / 12
        b.add_box_collision(
            half_size=[(0.009 - inner) / 2, math.pi * r / 12 + 0.0001, (0.0015 - low) / 2],
            pose=sapien.Pose(
                [p[0] + r * math.cos(a), p[1] + r * math.sin(a), p[2] + (0.0015 + low) / 2],
                [math.cos(a / 2), 0, 0, math.sin(a / 2)],
            ),
        )


def tube_well(b, tube_center, color):
    center = np.asarray(tube_center)
    tube_collar(b, center + [0, 0, -0.020], color, lower=True)
    tube_collar(b, center + [0, 0, -0.005], color)
