"""Render the original editable nest with an optional local board reference.

The presentation imports board.glb only in memory and never overwrites either
editable source project. CAD-derived board restrictions remain in sources.json.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assets", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1 :])
    folder = args.assets.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=str(folder / "guided_test_nest.blend"))
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = 32
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = 1400, 1000
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = "AgX"
    scene.world.color = (0.18, 0.18, 0.18)
    for name, position, energy, size in [
        ("Key", (0.04, -0.09, 0.17), 0.7, 0.13),
        ("Fill", (-0.09, 0.05, 0.12), 0.4, 0.10),
        ("Rim", (0.07, 0.10, 0.15), 0.5, 0.08),
    ]:
        data = bpy.data.lights.new(name, "AREA")
        data.energy, data.shape, data.size = energy, "DISK", size
        light = bpy.data.objects.new(name, data)
        scene.collection.objects.link(light)
        light.location = position
        light.rotation_euler = (
            (Vector((0, 0, 0.018)) - light.location).to_track_quat("-Z", "Y").to_euler()
        )
    data = bpy.data.cameras.new("Nest review")
    camera = bpy.data.objects.new("Nest review", data)
    scene.collection.objects.link(camera)
    scene.camera = camera
    camera.location = (0.14, -0.17, 0.15)
    camera.rotation_euler = (
        (Vector((0, 0, 0.019)) - camera.location).to_track_quat("-Z", "Y").to_euler()
    )
    data.type, data.ortho_scale = "ORTHO", 0.175
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = str(args.output / "blender_nest_empty.png")
    bpy.ops.render.render(write_still=True)
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(folder / "board.glb"))
    # Export retains Z-up; Blender's glTF importer converts from standard Y-up.
    # Undo that importer conversion at a single presentation parent, while
    # retaining every imported child transform.
    imported = set(bpy.data.objects) - before
    roots = [obj for obj in imported if obj.parent not in imported]
    reference = bpy.data.objects.new("Local board reference, not saved", None)
    scene.collection.objects.link(reference)
    for obj in roots:
        obj.parent = reference
    reference.rotation_euler[0] = -math.pi / 2
    reference.location.z = 0.0208
    scene.render.filepath = str(args.output / "blender_nest_seated.png")
    bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
