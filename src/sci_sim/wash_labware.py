"""Free-standing glass, slotted dip carrier and open 500 mL beaker, in metres.

The reference photographs establish shape, not dimensions.  See docs/RACK_UV.md
for the fit assumptions and the referenced commercial vessels.  No parent-child
constraint connects any two of the glass, carrier, beaker, basket or gripper.
"""

from __future__ import annotations

import math

import numpy as np
import sapien

from .asset_runtime.primitives import actor, box, cylinder, material
from .beaker_asset import _meshes, _save
from .config import asset_root
from .substrate_tray import SIDE, SLOTS, THICKNESS

# 1070024 tall form with lip. The simulator includes the initial water mass.
CUP_R = 0.0385
CUP_H = 0.140
WALL = 0.00165
FLOOR = 0.0026
DI_ML = 300.0
DI_LEVEL = FLOOR + DI_ML * 1e-6 / (math.pi * (CUP_R - WALL) ** 2)
BATH_LEVEL = 0.227
BASKET_Z = 0.1717
RADIUS = 0.032
BASE = 0.0028
HEIGHT = 0.0115
HANDLE_Y = 0.026
HANDLE_Z = 0.180
HANDLE_RADIUS = 0.005
GROOVE = 0.0028
CHANNELS = tuple(i * 0.0038 for i in range(-7, 6))
WORK_Y = CHANNELS[1]
STOCK_PITCH = 0.0055
STOCK_BASE = 0.003
STOCK_SLOT = 0.0033
GRAY = (0.29, 0.32, 0.34, 1)
FIBRE = (0.21, 0.24, 0.25, 1)
WATER = (0.37, 0.75, 0.87, 0.39)
STEEL = (0.5, 0.54, 0.59, 1)
VERTICAL_Q = [math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0]


def groove_fit(number, *, side=SIDE, thickness=THICKNESS):
    """Static, axis-aligned fit of a glass in the loaded collision opening.

    Numbering is one-based from the front. The collision end caps leave a
    straight opening; the extra rounded visual ends are not usable clearance.
    Positive clearance says nothing about gripper access or insertion paths.
    """
    if not isinstance(number, (int, np.integer)) or not 1 <= number <= len(CHANNELS):
        raise ValueError(f"Groove must be an integer from 1 to {len(CHANNELS)}")
    y = CHANNELS[number - 1]
    length = 2 * math.sqrt((RADIUS - 0.0030) ** 2 - y * y)
    clearance = ((length - side) / 2, (GROOVE - thickness) / 2)
    return {
        "groove": int(number),
        "straight_opening_m": length,
        "side_clearance_m": list(clearance),
        "fits": min(clearance) > 0,
    }


def usable_grooves():
    """Grooves with positive nominal glass clearance, without path guarantees."""
    return tuple(n for n in range(1, len(CHANNELS) + 1) if groove_fit(n)["fits"])


def upright(y, floor):
    """Glass material face points towards -Y, its centre plane is at y."""
    return sapien.Pose([0, y + THICKNESS / 2, floor + SIDE / 2], VERTICAL_Q)


def stock_pose(rack, slot):
    return rack.pose.sp * upright((SLOTS.index(slot) - 7) * STOCK_PITCH, STOCK_BASE)


def carrier_glass(rack, y=WORK_Y):
    return rack.pose.sp * upright(y, BASE)


def draw_stock(b):
    # E102-size comb. Exact web shape, floor and pitch are model assumptions.
    shell = (0.83, 0.85, 0.84, 1)
    box(b, (0.016, 0.043, STOCK_BASE / 2), (0, 0, STOCK_BASE / 2), shell)
    for side in (-1, 1):
        box(b, (0.0015, 0.043, 0.0085), (side * 0.0145, 0, 0.0115), shell)
    for i in range(16):
        box(
            b,
            (0.013, (STOCK_PITCH - STOCK_SLOT) / 2, 0.0085),
            (0, (i - 7.5) * STOCK_PITCH, 0.0115),
            shell,
        )


def _disc_file():
    """Triangulate a circular top and its capsule-shaped openings without a CAD dependency."""
    from scipy.spatial import Delaunay
    import trimesh

    paths = [asset_root() / "generated" / f"dip-disc-64-13-v2-{i}.obj" for i in range(3)]
    if all(p.exists() for p in paths):
        return paths
    a = np.arange(180) * 2 * math.pi / 180
    contours = [RADIUS * np.column_stack((np.cos(a), np.sin(a)))]
    half = GROOVE / 2
    arcs = np.linspace(-math.pi / 2, math.pi / 2, 17)
    cuts = []
    for y in CHANNELS:
        length = math.sqrt((RADIUS - 0.0030) ** 2 - y * y)
        arc = np.column_stack((length + half * np.cos(arcs), half * np.sin(arcs)))
        line = np.column_stack(
            (
                np.linspace(length, -length, 1 + math.ceil(2 * length / 0.001))[1:-1],
                np.full(math.ceil(2 * length / 0.001) - 1, half),
            )
        )
        contours.append(np.vstack([arc, line, -arc, -line])[::-1] + [0, y])
        cuts.append((length, y))
    xy = np.concatenate(contours)
    triangles = Delaunay(xy).simplices
    x, y = xy[triangles].mean(axis=1).T
    keep = np.ones(len(x), dtype=bool)
    for length, mid in cuts:
        keep &= np.maximum(0, np.abs(x) - length) ** 2 + (y - mid) ** 2 > half**2
    n = len(xy)
    faces = [triangles[keep] + n, triangles[keep][:, ::-1]]
    start = 0
    for contour in contours:
        i = np.arange(len(contour)) + start
        j = np.roll(i, -1)
        faces.extend([np.c_[i, j, j + n], np.c_[i, j + n, i + n]])
        start += len(contour)
    v = np.vstack([np.c_[xy, np.full(n, z)] for z in (BASE, HEIGHT)])
    mesh = trimesh.Trimesh(v, np.vstack(faces), process=False)
    if not mesh.is_watertight:
        raise ValueError("Nonmanifold wash carrier")
    # Separate the top and walls to preserve sharp printed edges. The
    # darker internal faces represent occlusion inside these 2.8 mm slots.
    top_count = len(faces[0])
    offsets = np.cumsum([0, 2 * top_count, 2 * len(contours[0]), 2 * (len(xy) - len(contours[0]))])
    for out, a, b in zip(paths, offsets, offsets[1:]):
        patch = trimesh.Trimesh(mesh.vertices.copy(), mesh.faces[a:b], process=False)
        patch.remove_unreferenced_vertices()
        _save(out, patch)
    return paths


def draw_carrier(b):
    from .beaker_asset import _lathe

    for part, color in zip(
        _disc_file(),
        ((0.35, 0.39, 0.41, 1.0), (0.19, 0.218, 0.226, 1.0), (0.062, 0.074, 0.079, 1.0)),
    ):
        b.add_visual_from_file(
            str(part),
            material=sapien.render.RenderMaterial(
                base_color=color, roughness=0.72, metallic=0, specular=0.21
            ),
        )
    cylinder(b, RADIUS, BASE / 2, (0, 0, BASE / 2), (0.056, 0.064, 0.07, 1.0), collision=False)
    cylinder(b, RADIUS + 0.00007, 0.00078, (0, 0, 0.00127), FIBRE, collision=False)
    # A single planar support avoids redundant overlapping contacts.
    floor = sapien.Pose([0, 0, BASE / 2], [math.sqrt(0.5), 0, math.sqrt(0.5), 0])
    b.add_cylinder_collision(pose=floor, radius=RADIUS, half_length=BASE / 2)
    limits = [-RADIUS]
    for y in CHANNELS:
        limits.extend((y - GROOVE / 2, y + GROOVE / 2))
    limits.append(RADIUS)
    for a, bottom in zip(limits[::2], limits[1::2]):
        span = np.linspace(a, bottom, max(2, int((bottom - a) / 0.002) + 1))
        for lo, hi in zip(span, span[1:]):
            half = math.sqrt(RADIUS**2 - ((lo + hi) / 2) ** 2)
            b.add_box_collision(
                pose=sapien.Pose([0, (lo + hi) / 2, (HEIGHT + BASE) / 2]),
                half_size=[half, (hi - lo) / 2, (HEIGHT - BASE) / 2],
            )
    for y in CHANNELS:
        x = math.sqrt((RADIUS - 0.0030) ** 2 - y * y)
        rim = math.sqrt(RADIUS**2 - y * y)
        for side in (-1, 1):
            b.add_box_collision(
                pose=sapien.Pose([side * (x + rim) / 2, y, (HEIGHT + BASE) / 2]),
                half_size=[(rim - x) / 2, GROOVE / 2, (HEIGHT - BASE) / 2],
            )
    # A long post with small flats, as on the printed handle in the photos.
    z = (HANDLE_Z + HEIGHT) / 2
    half = (HANDLE_Z - HEIGHT) / 2
    path = asset_root() / "generated" / "dip-post-180-v1.obj"
    if not path.exists():
        _save(
            path,
            _lathe(
                [
                    (0, HEIGHT),
                    (0.0052, HEIGHT),
                    (0.0052, HANDLE_Z - 0.0009),
                    (0.0048, HANDLE_Z - 0.0002),
                    (0.0042, HANDLE_Z),
                    (0, HANDLE_Z),
                ]
            ),
        )
    b.add_visual_from_file(str(path), pose=sapien.Pose([0, HANDLE_Y, 0]), material=material(FIBRE))
    for i in range(4):
        a = i * math.pi / 4
        b.add_box_collision(
            pose=sapien.Pose([0, HANDLE_Y, z], [math.cos(a / 2), 0, 0, math.sin(a / 2)]),
            half_size=[HANDLE_RADIUS, 0.00206, half],
        )
    cylinder(b, 0.0057, 0.0005, (0, HANDLE_Y, HEIGHT + 0.0005), GRAY, collision=False)
    # Effective printed polymer mass and principal moments are estimates.
    b.set_mass_and_inertia(0.049, sapien.Pose([0, 0.0075, 0.031]), [0.000130, 0.000123, 0.000026])


def draw_cup(b):
    paths = _meshes(asset_root(), CUP_R, CUP_H, WALL, FLOOR, 500, DI_LEVEL)
    colors = {
        "glass": (0.68, 0.81, 0.84, 0.13),
        "rim": (0.62, 0.76, 0.78, 0.55),
        "heel": (0.57, 0.73, 0.75, 0.43),
        "print": (0.98, 0.99, 0.99, 1.0),
        "liquid": WATER,
    }
    for name in ("liquid", "heel", "rim", "glass", "print"):
        path = paths[name]
        b.add_visual_from_file(
            str(path), material=material(colors[name], 0.24 if name == "print" else 0)
        )
    # Thin contact line makes the clear fill legible against a bright bench.
    a = np.linspace(0, 2 * math.pi, 14)
    path = asset_root() / "generated" / f"beaker-500-contact-{DI_LEVEL:g}.obj"
    if not path.exists():
        from .beaker_asset import _lathe

        _save(
            path,
            _lathe(
                np.c_[
                    CUP_R - WALL - 0.00036 + 0.0003 * np.cos(a),
                    DI_LEVEL + 0.00036 + 0.00033 * np.sin(a),
                ]
            ),
        )
    b.add_visual_from_file(str(path), material=material((0.06, 0.33, 0.416, 0.75), 0.17))
    # A dynamic rigid vessel needs a compound collider, not a closed convex hull.
    # Use a flat inner floor and tangent wall facets, with a rolled rim and pour lip.
    axis = sapien.Pose([0, 0, FLOOR / 2], [math.sqrt(0.5), 0, math.sqrt(0.5), 0])
    b.add_cylinder_collision(pose=axis, radius=CUP_R - 0.0006, half_length=FLOOR / 2)
    n = 24
    for i in range(n):
        a = i * 2 * math.pi / n
        q = [math.cos(a / 2), 0, 0, math.sin(a / 2)]

        def wall(r, thickness, z, h):
            b.add_box_collision(
                half_size=[thickness / 2, (r + thickness / 2) * math.tan(math.pi / n), h / 2],
                pose=sapien.Pose([r * math.cos(a), r * math.sin(a), z], q),
            )

        wall(CUP_R - WALL / 2, WALL, (FLOOR + CUP_H - 0.002) / 2, CUP_H - 0.002 - FLOOR)
        wall(CUP_R + 0.0001, 0.0028, CUP_H - 0.001, 0.002)
    b.add_box_collision(half_size=[0.007, 0.005, 0.0012], pose=sapien.Pose([0.045, 0, 0.136]))
    # 185 g empty glass and the 300 mL fill. No additional force carries the rack.
    b.set_mass_and_inertia(
        0.185 + DI_ML / 1000, sapien.Pose([0, 0, 0.048]), [0.00094, 0.00094, 0.00046]
    )


def build_bath_kit(scene, s, folder, initial):
    from .bundled_assets import load_asset_contract

    s.asset_metadata["wash_carrier"] = {
        **load_asset_contract("labware/round_wash_carrier"),
        "groove_fit": [groove_fit(i) for i in range(1, len(CHANNELS) + 1)],
        "usable_grooves": list(usable_grooves()),
    }

    def basket(b):
        b.add_visual_from_file(str(folder / "task_parts" / "basket.glb"))
        b.add_box_collision(half_size=(0.129, 0.059, 0.0006), pose=sapien.Pose([0, 0, -0.0006]))
        for i in (-1, 1):
            b.add_box_collision(
                half_size=(0.0006, 0.059, 0.038), pose=sapien.Pose([i * 0.129, 0, 0.038])
            )
            b.add_box_collision(
                half_size=(0.129, 0.0006, 0.038), pose=sapien.Pose([0, i * 0.059, 0.038])
            )
        b.set_mass_and_inertia(0.35, sapien.Pose([0, 0, 0.037]), [0.00067, 0.00301, 0.00325])

    s.basket = actor(scene, s.prefix + "mesh_basket", basket, initial, dynamic=True)
    s.fixtures["bath_fill"] = actor(
        scene,
        s.prefix + "coupling_water",
        lambda b: box(
            b,
            (0.148, 0.074, (BATH_LEVEL - 0.111) / 2),
            (0, 0, (BATH_LEVEL + 0.111) / 2),
            (0.34, 0.70, 0.83, 0.20),
            collision=False,
        ),
        initial,
    )
    s.objects["di_beaker"] = actor(
        scene, s.prefix + "di_beaker_500", draw_cup, initial, dynamic=True
    )
    s.objects["slide_rack"] = actor(
        scene, s.prefix + "dip_carrier", draw_carrier, initial, dynamic=True
    )


def check_stock(s, facts):
    if not s.stock:
        return
    source = s.fixtures["source_rack"]
    for slot, glass in s.stock.items():
        error = stock_pose(source, slot).inv() * glass.pose.sp
        delta = float(np.linalg.norm(error.p))
        facts.stock_max_xy_m = max(facts.stock_max_xy_m, float(np.linalg.norm(error.p[[0, 2]])))
        if delta > 0.00025 or abs(error.q[0]) < 0.9999:
            facts.stock_disturbed = True
