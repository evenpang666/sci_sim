"""Procedural low-form glass beakers with an open mouth and an integral spout.

Nominal OD and height follow the DURAN 21106 family (see docs/BEAKER.md).
Other profile details and the volume scale are visual approximations. All sizes
are in metres. The vessel origin is at the table, on the centreline.
"""

import math
from functools import lru_cache
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
import sapien
import trimesh
from PIL import Image, ImageDraw, ImageFont

from .config import asset_root

PRECURSOR_HEIGHT = 0.050
PRECURSOR_RADIUS = 0.017
PRECURSOR_LEVEL = 0.034
PRECURSOR_FLOOR = 0.002
PRECURSOR_WALL = 0.0012
PRECURSOR_INNER = PRECURSOR_RADIUS - PRECURSOR_WALL


def _save(path, shape):
    # Parallel environments can independently build the same asset on first use.
    path.parent.mkdir(exist_ok=True, parents=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        tmp.write(trimesh.exchange.obj.export_obj(shape, include_normals=True).encode())
    Path(tmp.name).replace(path)


def _lathe(profile, height=None):
    mesh = trimesh.creation.revolve(profile, sections=144)
    if height:
        x, y, z = mesh.vertices.T
        theta = np.arctan2(y, x)
        # Pouring channel grows continuously out of the glass wall near +X.
        t = np.clip((z - height * 0.78) / (height * 0.22), 0.0, 1.0)
        lip = np.exp(-((theta / 0.26) ** 2)) * t**1.7
        mesh.vertices[:, 0] += 0.094 * height * lip
        mesh.vertices[:, 2] -= 0.021 * height * lip
    return mesh


def _labels(radius, height, wall, floor, capacity):
    """Wrap locally generated, solid white ink strokes around the exterior."""
    # Run lengths of the monochrome mask become curved strips. This avoids an
    # alpha-atlas obscuring the glass or adding collision to the graduations.
    w, h = 480, 640
    mask = Image.new("1", (w, h))
    draw = ImageDraw.Draw(mask)

    def label(x, y, text, size, anchor="mm"):
        try:
            font = ImageFont.truetype("DejaVuSans-Bold.ttf", size)
        except OSError:
            font = ImageFont.load_default(size)
        draw.text((x, y), text, font=font, anchor=anchor, fill=1)

    interval = capacity // 5
    for n in range(2, 11):
        ml = n * interval / 2
        z = floor + ml * 1e-6 / (math.pi * (radius - wall) ** 2)
        y = round(h * (1 - z / height))
        draw.line((24 if n % 2 == 0 else 60, y, 128, y), 1, 6 if n % 2 == 0 else 4)
        if n % 2 == 0:
            label(149, y, str(int(ml)), 40, "lm")
    label(125, 137 if capacity == 25 else 580, "APPROX.", 25)
    label(357, 170, f"{capacity} mL", 47)
    label(356, 221, "BORO 3.3", 27)
    draw.rounded_rectangle((264, 267, 451, 387), radius=22, fill=1)
    alpha = np.linspace(-1.16, 1.16, w + 1) + 0.5
    x = (radius + 0.00006) * np.sin(alpha)
    y = -(radius + 0.00006) * np.cos(alpha)
    # Array row zero is the top, so reverse it before computing spans.
    active = np.asarray(mask)[::-1].T
    spans = np.diff(np.pad(active.astype(int), ((0, 0), (1, 1))), axis=1)
    i, lo = np.where(spans == 1)
    _, hi = np.where(spans == -1)
    columns = np.column_stack((i, i + 1, i + 1, i)).ravel()
    z = np.column_stack((lo, lo, hi, hi)).ravel() * (height / h)
    vertices = np.column_stack((x[columns], y[columns], z))
    faces = np.arange(len(i))[:, None] * 4 + np.array([0, 1, 2, 0, 2, 3])
    return trimesh.Trimesh(vertices=vertices, faces=faces.reshape(-1, 3), process=False)


@lru_cache(maxsize=8)
def _meshes(root, radius, height, wall, floor, capacity, level):
    folder = root / "generated" / f"beaker-v2-{capacity}"
    paths = {name: folder / (name + ".obj") for name in ("glass", "rim", "heel", "print")}
    if level:
        paths["liquid"] = folder / f"liquid-{level:g}.obj"
    inner = radius - wall
    if not paths["glass"].exists():
        r, h, w = radius, height, wall
        body = [
            (0, 0),
            (r - 2 * w, 0),
            (r - w, 0.25 * w),
            (r - 0.35 * w, 0.8 * w),
            (r, 1.8 * w),
            (r, h * 0.78),
            (r, h * 0.85),
            (r, h * 0.90),
            (r, h - 2 * w),
            (r + 0.2 * w, h - 1.25 * w),
            (r + 0.85 * w, h - 0.85 * w),
            (r + 0.85 * w, h - 0.35 * w),
            (r + 0.55 * w, h),
            (r, h),
            (r - 0.6 * w, h - 0.38 * w),
            (r - 0.94 * w, h - 1.12 * w),
            (inner, h - 2 * w),
            (inner, h * 0.90),
            (inner, h * 0.85),
            (inner, h * 0.78),
            (inner, floor + w),
            (inner - 0.35 * w, floor + 0.25 * w),
            (inner - w, floor),
            (0, floor),
        ]
        _save(paths["glass"], _lathe(body, h))
    if not paths["rim"].exists():
        # Subtle optical density at the turned lip and the curved bottom edge.
        a = np.linspace(0, 2 * math.pi, 15)
        lip = np.c_[
            radius + wall * (0.32 + 0.58 * np.cos(a)), height + wall * (-0.46 + 0.46 * np.sin(a))
        ]
        _save(paths["rim"], _lathe(lip, height))
    if not paths["heel"].exists():
        a = np.linspace(0, 2 * math.pi, 15)
        heel = np.c_[inner + wall * 0.8 * np.cos(a), floor * (0.53 + 0.40 * np.sin(a))]
        _save(paths["heel"], _lathe(heel))
    if not paths["print"].exists():
        _save(paths["print"], _labels(radius, height, wall, floor, capacity))
    if level and not paths["liquid"].exists():
        # Rounded edge of a wetting liquid, no physical cap across the opening.
        r = inner - 0.00008
        liquid = [
            (0, floor + 0.00004),
            (r - wall, floor + 0.00004),
            (r, floor + wall),
            (r, level + 0.0008),
            (r - 0.00023, level + 0.0003),
            (r - 0.00065, level + 0.0001),
            (r - 0.0014, level),
            (0, level),
        ]
        _save(paths["liquid"], _lathe(liquid))
    return paths


def _draw(builder, radius, height, wall, floor, capacity, level=None):
    paths = _meshes(asset_root(), radius, height, wall, floor, capacity, level)
    colors = {
        "glass": (0.44, 0.67, 0.77, 0.17),
        "rim": (0.36, 0.58, 0.66, 0.66),
        "heel": (0.32, 0.52, 0.61, 0.56),
        "print": (0.98, 0.99, 0.99, 1.0),
        "liquid": (0.82, 0.30, 0.013, 1.0),
    }
    for key, path in paths.items():
        ink = key == "print"
        mat = sapien.render.RenderMaterial(
            base_color=colors[key],
            roughness=0.51 if ink else 0.12,
            specular=0.18 if ink else 0.65,
            emission=[0.33, 0.33, 0.33, 1] if ink else [0, 0, 0, 1],
        )
        builder.add_visual_from_file(str(path), material=mat)
    # Both vessels are fixed at their workstations. A triangle mesh preserves the
    # concave interior and flared spout for both PhysX contacts and FCL planning.
    # Only the glass collides, never the printed ink or liquid.
    builder.add_nonconvex_collision_from_file(str(paths["glass"]))


def draw_precursor_beaker(builder):
    """25 mL vessel at the existing precursor station, with a static liquid surface."""
    _draw(
        builder,
        PRECURSOR_RADIUS,
        PRECURSOR_HEIGHT,
        PRECURSOR_WALL,
        PRECURSOR_FLOOR,
        25,
        PRECURSOR_LEVEL,
    )


def draw_beaker(builder):
    """100 mL reference vessel for stations using the standard empty beaker."""
    _draw(builder, 0.025, 0.070, 0.0015, 0.002, 100)
