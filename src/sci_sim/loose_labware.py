"""Free-standing, empty labware for opt-in film-line disturbances (metres).

Nominal sizes and model assumptions are documented in docs/FILM_OBSTACLES.md.
The origin of each rigid body is the centre of its underside.
"""

import math
from functools import lru_cache

import numpy as np
import sapien
import trimesh
from PIL import Image, ImageDraw, ImageFont

from .asset_runtime.primitives import material
from .beaker_asset import _save
from .config import asset_root

# Capacity: outer diameter, overall height, minor scale interval, foot circumradius,
# approximate wall thickness. Foot and wall dimensions are model assumptions.
CYLINDERS = {
    25: (0.021, 0.167, 0.5, 0.024, 0.0014),
    100: (0.029, 0.256, 1, 0.034, 0.0017),
    250: (0.039, 0.331, 2, 0.043, 0.0019),
}
BLUE = (0.016, 0.18, 0.56, 1)
GLASS = (0.38, 0.69, 0.82, 0.26)
RIM = (0.28, 0.60, 0.73, 0.67)


def _print_mesh(radius, height, capacity):
    """Wrap graduations and numerals around a cylinder, without colliding ink."""
    w, h = 384, 1536
    mask = Image.new("1", (w, h))
    draw = ImageDraw.Draw(mask)

    def label(x, z, text, size):
        try:
            font = ImageFont.truetype("DejaVuSans-Bold.ttf", size)
        except OSError:
            font = ImageFont.load_default(size)
        draw.text((x, int(h * (1 - z))), text, font=font, fill=1, anchor="lm")

    if capacity:
        _, _, interval, _, wall = CYLINDERS[capacity]
        for i in range(1, round(capacity / interval) + 1):
            volume = interval * i
            z = (0.012 + volume * 1e-6 / (math.pi * (radius - wall) ** 2)) / height
            y = int(h * (1 - z))
            major = i % 10 == 0 or volume == capacity
            draw.line(
                (0 if major else 56 if i % 5 == 0 else 87, y, 163, y),
                fill=1,
                width=6 if major else 3,
            )
            if major:
                label(175, z, f"{volume:g}", 42)
        label(61, 0.934, f"{capacity} mL", 51)
    else:
        draw.rounded_rectangle((50, 505, 339, 828), radius=21, outline=1, width=7)
        label(85, 0.57, "H2O", 88)
        label(91, 0.485, "250 mL", 51)
    spans = np.diff(np.pad(np.asarray(mask)[::-1].T.astype(int), ((0, 0), (1, 1))), axis=1)
    i, lo = np.where(spans == 1)
    _, hi = np.where(spans == -1)
    theta = np.linspace(-1.19, 1.19, w + 1)[np.c_[i, i + 1, i + 1, i].ravel()]
    z = np.c_[lo, lo, hi, hi].ravel() * (height / h)
    vertices = np.c_[np.sin(theta) * (radius + 0.00010), -np.cos(theta) * (radius + 0.00010), z]
    faces = (np.arange(len(i))[:, None] * 4 + [0, 1, 2, 0, 2, 3]).reshape(-1, 3)
    return trimesh.Trimesh(vertices=vertices, faces=faces, process=False)


@lru_cache(maxsize=8)
def _meshes(root, capacity):
    folder = root / "generated" / f"loose-v1-{capacity}"
    paths = {}

    def part(name, mesh):
        paths[name] = folder / (name + ".obj")
        if not paths[name].is_file():
            _save(paths[name], mesh)

    if capacity:
        d, h, _, foot, wall = CYLINDERS[capacity]
        r = d / 2
        part(
            "foot",
            trimesh.creation.cylinder(radius=foot, height=0.006, sections=6).apply_translation(
                [0, 0, 0.003]
            ),
        )

        def tube(name, profile):
            mesh = trimesh.creation.revolve(profile, sections=96)
            x, y, z = mesh.vertices.T
            # The local pouring lip grows out of the last centimetre of the rim.
            mesh.vertices[:, 0] += (
                0.006
                * np.clip((z - h + 0.010) / 0.010, 0, 1) ** 2
                * np.exp(-((np.arctan2(y, x) / 0.30) ** 2))
            )
            part(name, mesh)

        tube(
            "glass",
            [
                (0, 0.006),
                (r + 0.002, 0.006),
                (r, 0.013),
                (r, h - 0.001),
                (r - wall, h - 0.001),
                (r - wall, 0.014),
                (r - wall - 0.002, 0.012),
                (0, 0.012),
            ],
        )
        tube(
            "rim",
            [
                (r - wall, h - 0.002),
                (r + 0.0008, h - 0.002),
                (r + 0.0008, h - 0.0004),
                (r, h),
                (r - wall, h),
                (r - wall, h - 0.002),
            ],
        )
    else:
        r, h = 0.0305, 0.122
        part(
            "bottle",
            trimesh.creation.revolve(
                [
                    (0, 0),
                    (0.027, 0),
                    (r, 0.004),
                    (r, 0.095),
                    (0.030, 0.098),
                    (0.027, 0.102),
                    (0.014, 0.11),
                    (0.012, 0.112),
                    (0.012, h),
                    (0, h),
                ],
                sections=64,
            ),
        )
    part("ink", _print_mesh(r, h, capacity))
    return paths


def _draw_cylinder(builder, capacity, friction):
    paths = _meshes(asset_root(), capacity)
    for key, color in (("foot", RIM), ("glass", GLASS), ("rim", RIM), ("ink", BLUE)):
        builder.add_visual_from_file(str(paths[key]), material=material(color))
    # A hexagonal base and thin tangent walls keep the mouth open. Densities
    # produce mass and inertia for the *shell*, not a solid glass column.
    d, h, _, _, wall = CYLINDERS[capacity]
    r = d / 2
    props = {"density": 2230.0, "material": friction}
    builder.add_convex_collision_from_file(str(paths["foot"]), **props)
    builder.add_cylinder_collision(
        radius=r,
        half_length=0.003,
        pose=sapien.Pose([0, 0, 0.009], [2**-0.5, 0, 2**-0.5, 0]),
        **props,
    )
    for i in range(20):
        a = 2 * math.pi * i / 20
        builder.add_box_collision(
            half_size=[wall / 2, r * math.tan(math.pi / 20), (h - 0.012) / 2],
            pose=sapien.Pose(
                [(r - wall / 2) * math.cos(a), (r - wall / 2) * math.sin(a), (h + 0.012) / 2],
                [math.cos(a / 2), 0, 0, math.sin(a / 2)],
            ),
            **props,
        )
    # The spout is part of the outer contact envelope, unlike the paint.
    builder.add_box_collision(
        half_size=[0.003, 0.003, 0.001], pose=sapien.Pose([r + 0.003, 0, h - 0.001]), **props
    )


def _draw_bottle(builder, friction):
    paths = _meshes(asset_root(), 0)
    builder.add_visual_from_file(str(paths["bottle"]), material=material((0.86, 0.93, 0.96, 0.87)))
    builder.add_visual_from_file(str(paths["ink"]), material=material(BLUE))
    builder.add_convex_collision_from_file(str(paths["bottle"]), material=friction)

    def tube(start, end, radius, color):
        v = np.array(end) - np.array(start)
        angle = math.atan2(-v[2], v[0])
        pose = sapien.Pose(
            np.asarray(start) + v / 2, [math.cos(angle / 2), 0, math.sin(angle / 2), 0]
        )
        spec = {"pose": pose, "radius": radius, "half_length": float(np.linalg.norm(v)) / 2}
        builder.add_cylinder_visual(**spec, material=material(color))
        builder.add_cylinder_collision(**spec, material=friction)

    tube((0, 0, 0.111), (0, 0, 0.129), 0.014, BLUE)
    tube((0, 0, 0.129), (0, 0, 0.171), 0.004, BLUE)
    tube((0, 0, 0.171), (0.012, 0, 0.171), 0.004, BLUE)
    tube((0.012, 0, 0.171), (0.060, 0, 0.148), 0.0035, BLUE)
    tube((0.060, 0, 0.148), (0.071, 0, 0.142), 0.0022, (0.83, 0.94, 0.98, 1))
    for a in np.linspace(0, 2 * np.pi, 36, endpoint=False):
        builder.add_box_visual(
            half_size=[0.00045, 0.00040, 0.007],
            pose=sapien.Pose(
                [0.014 * math.cos(a), 0.014 * math.sin(a), 0.120],
                [math.cos(a / 2), 0, 0, math.sin(a / 2)],
            ),
            material=material((0.038, 0.3, 0.73, 1)),
        )
    # Empty flexible container approximated as a single rigid shell.
    builder.set_mass_and_inertia(
        0.036, sapien.Pose([0.001, 0, 0.063]), [0.000082, 0.000086, 0.000029]
    )


def build_loose(scene, key, capacity, pose):
    builder = scene.create_actor_builder()
    friction = sapien.physx.PhysxMaterial(0.45, 0.32, 0.05)
    if capacity:
        _draw_cylinder(builder, capacity, friction)
    else:
        _draw_bottle(builder, friction)
    builder.initial_pose = pose
    return builder.build(name="loose_" + key)
