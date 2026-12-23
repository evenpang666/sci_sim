"""Fixed chassis, engraved keycaps, bent handle and live panel light for PSD-UV4.

The handle shares its centreline with compound capsule contacts. The hinge,
switch and key strokes are defined by the rigid bodies in uv_ozone.
"""

from __future__ import annotations

import math
from itertools import pairwise

import numpy as np
import sapien
import trimesh

from .asset_runtime.primitives import box, material
from .beaker_asset import _save
from .config import asset_root


def _ink(name, legends):
    from PIL import Image, ImageDraw, ImageFont

    path = asset_root() / "generated" / ("psd-uv4-" + name + "-v1.obj")
    if path.exists():
        return str(path)
    ppm = 10
    w, h = 360 * ppm, 100 * ppm
    mask = Image.new("1", (w, h))
    pen = ImageDraw.Draw(mask)
    for x, y, text, mm in legends:
        try:
            font = ImageFont.truetype("DejaVuSans-Bold.ttf", round(mm * ppm))
        except OSError:
            font = ImageFont.load_default(round(mm * ppm))
        pen.text((w / 2 + x * ppm, h / 2 - y * ppm), text, font=font, anchor="mm", fill=1)
    spans = np.diff(np.pad(np.asarray(mask, dtype=np.int8)[::-1].T, ((0, 0), (1, 1))), axis=1)
    i, lo = np.where(spans == 1)
    _, hi = np.where(spans == -1)
    x = np.c_[i, i + 1, i + 1, i].ravel() - w / 2
    y = np.c_[lo, lo, hi, hi].ravel() - h / 2
    vertices = np.c_[x, y, np.zeros(len(x))] * (0.001 / ppm)
    faces = np.arange(len(i))[:, None] * 4 + np.array([0, 1, 2, 0, 2, 3])
    _save(path, trimesh.Trimesh(vertices, faces.reshape(-1, 3), process=False))
    return str(path)


def panel_print(b, panel):
    from .uv_ozone import INK, NAVY, SIZE

    wedge = asset_root() / "generated" / "psd-uv4-fold-v1.obj"
    if not wedge.exists():
        edge = [(-0.151, 0.015), (-0.089, 0.015), (-0.089, 0.101), (-0.094, 0.101)]
        points = [[x, y, z] for x in (-SIZE[0] / 2 + 0.0003, SIZE[0] / 2 - 0.0003) for y, z in edge]
        _save(wedge, trimesh.convex.convex_hull(np.array(points)))
    b.add_visual_from_file(str(wedge), material=material(NAVY))
    labels = [
        (46, 27, "PSD-UV4   Ultraviolet / Ozone System", 8.5),
        (116, -22, "novascan", 11),
        (-112, 9, "TIME", 4.2),
        (-76, 9, "RUN", 4.2),
    ]
    labels += [
        (-139 + 18 * i, -31, str(value), 4.2) for i, value in enumerate((15, 30, 45, 60, 90, 120))
    ]
    labels += [(-28, -31, "min", 4.0)]
    pose = panel * sapien.Pose([0, 0, 0.00476])
    b.add_visual_from_file(_ink("panel", labels), pose=pose, material=material(INK, 0.25))
    for i in range(6):
        spot = panel * sapien.Pose([-0.139 + 0.018 * i, -0.024, 0.00464])
        box(b, (0.0022, 0.0012, 0.00018), spot.p, (0.16, 0.07, 0.066, 1), q=spot.q, collision=False)
    for x in (-0.112, -0.076):
        border = panel * sapien.Pose([x, -0.009, 0.00455])
        box(
            b,
            (0.0146, 0.0136, 0.00013),
            border.p,
            (0.44, 0.46, 0.51, 1),
            q=border.q,
            collision=False,
        )


def key_print(b, k, q):
    text = (
        [(0, 0, "TIME", 5.3)] if k == "time" else [(0, 3.3, "START", 4.9), (0, -3.3, "STOP", 4.9)]
    )
    b.add_visual_from_file(
        _ink(k, text),
        pose=sapien.Pose(q=q) * sapien.Pose([0, 0, 0.0021]),
        material=material((0.93, 0.94, 0.96, 1), 0.36),
    )


def handle_centerline():
    """Shared visual/collision centreline in the hood link frame (metres)."""
    t = np.linspace(0, math.pi / 2, 20)
    left = np.c_[-0.083 - 0.020 * np.cos(t), -0.241 - 0.020 * np.sin(t)]
    xy = np.vstack([[-0.103, -0.217], left, left[::-1] * [-1, 1], [0.103, -0.217]])
    return np.c_[xy, np.full(len(xy), 0.076)]


def bent_handle(b, color):
    # Two quarter bends and the central run, with contact geometry following
    # the same tube instead of spanning empty space outside the bends.
    centers = handle_centerline()
    for start, end in pairwise(centers):
        direction = end - start
        angle = math.atan2(direction[1], direction[0])
        b.add_capsule_collision(
            pose=sapien.Pose((start + end) / 2, [math.cos(angle / 2), 0, 0, math.sin(angle / 2)]),
            radius=0.008,
            half_length=float(np.linalg.norm(direction)) / 2,
        )
    path = asset_root() / "generated" / "psd-uv4-bent-v2.obj"
    if not path.exists():
        vertices = []
        faces = []
        n = 32
        for i, p in enumerate(centers):
            tangent = centers[min(i + 1, len(centers) - 1)] - centers[max(0, i - 1)]
            x, y = (tangent / np.linalg.norm(tangent))[:2]
            for j in range(n):
                a = 2 * math.pi * j / n
                vertices.append(
                    [
                        p[0] - 0.008 * y * math.cos(a),
                        p[1] + 0.008 * x * math.cos(a),
                        p[2] + 0.008 * math.sin(a),
                    ]
                )
                if i > 0:
                    lo = (i - 1) * n + j
                    hi = (i - 1) * n + (j + 1) % n
                    faces.extend([(lo, hi, hi + n), (lo, hi + n, lo + n)])
        # Close the two tube ends. This is a visual repair; the capsules above
        # provide rounded, conservative end caps for contact.
        for offset, reverse in ((0, True), ((len(centers) - 1) * n, False)):
            for i in range(1, n - 1):
                triangle = (offset, offset + i, offset + i + 1)
                faces.append(triangle[::-1] if reverse else triangle)
        _save(path, trimesh.Trimesh(vertices, faces, process=False))
    b.add_visual_from_file(str(path), material=material(color))


class PanelLights:
    def __init__(self, s):
        from .uv_ozone import PANEL, Q_PANEL, PRESETS

        self.lights = {}
        if not s.chem["uv"]["instrument"].scene.can_render():
            return
        root = s.chem["uv"]["links"]["base"]._bodies[0].entity
        panel = sapien.Pose(PANEL, Q_PANEL)
        for i, key in enumerate((*PRESETS, "run")):
            p = [-0.139 + 0.018 * i, -0.024, 0.00493] if key != "run" else [-0.076, 0.014, 0.00493]
            color = (0.98, 0.24, 0.034, 1.0) if key != "run" else (0.10, 0.90, 0.48, 1.0)
            led = sapien.render.RenderBodyComponent()
            shape = sapien.render.RenderShapeBox([0.0022, 0.00122, 0.00018], material(color, 1.8))
            shape.local_pose = panel * sapien.Pose(p)
            led.name = f"psd_signal_{key}"
            led.attach(shape)
            led.visibility = 0
            root.add_component(led)
            self.lights[key] = led

    def sync(self, powered=False, minutes=0, running=False):
        for key, light in self.lights.items():
            light.visibility = int(powered and (running if key == "run" else key == minutes))
