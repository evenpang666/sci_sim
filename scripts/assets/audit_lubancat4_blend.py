"""Open the editable project in Blender, verify closure and save a useful review view."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector


def arrange_review(scene):
    if scene.camera:
        scene.camera.location = (0.11, -0.105, 0.14)
        scene.camera.rotation_euler = (
            (Vector((0, 0, 0.003)) - scene.camera.location).to_track_quat("-Z", "Y").to_euler()
        )
        scene.camera.data.ortho_scale = 0.132
    for coll in bpy.data.collections:
        if coll.name.startswith("COL_Accessory_") or coll.name in [
            "COL_Collision",
            "COL_Interaction",
        ]:
            coll.hide_viewport = True
    bpy.ops.object.select_all(action="DESELECT")
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_location = (0, 0, 0.003)
                area.spaces.active.region_3d.view_distance = 0.16
                if scene.camera:
                    area.spaces.active.region_3d.view_rotation = (
                        scene.camera.rotation_euler.to_quaternion()
                    )
                area.spaces.active.clip_start = 0.0001
                area.spaces.active.clip_end = 100


def audit(output):
    scene = bpy.context.scene
    dg = bpy.context.evaluated_depsgraph_get()
    objects = []
    total = 0
    for obj in bpy.data.objects:
        if obj.type != "MESH" or not any(
            coll.name in ["COL_Board", "COL_Components"] for coll in obj.users_collection
        ):
            continue
        evaluated = obj.evaluated_get(dg)
        evaluated.data.calc_loop_triangles()
        count = len(evaluated.data.loop_triangles)
        total += count
        invalid = sum(not all(math.isfinite(x) for x in vertex.co) for vertex in obj.data.vertices)
        objects.append(
            {
                "name": obj.name,
                "editable_vertices": len(obj.data.vertices),
                "source_evaluated_triangles": count,
                "nonfinite_vertices": invalid,
            }
        )
    images = [
        {"name": image.name, "size_px": list(image.size), "packed": bool(image.packed_file)}
        for image in bpy.data.images
        if image.type == "IMAGE" and image.size[0] > 0
    ]
    report = {
        "blender_version": bpy.app.version_string,
        "unit_scale_m": scene.unit_settings.scale_length,
        "board_and_component_mesh_objects": len(objects),
        "source_evaluated_triangles": total,
        "images": images,
        "all_images_packed": all(item["packed"] for item in images),
        "nonfinite_vertex_count": sum(item["nonfinite_vertices"] for item in objects),
        "collection_names": [coll.name for coll in bpy.data.collections],
        "source_step_sha256": scene.get("source_step_sha256"),
        "scope": "Editable geometry, packed textures, collections, modifier detail and preview view; not an assertion of exact hardware revision fidelity",
        "objects": objects,
    }
    assert report["all_images_packed"] and report["nonfinite_vertex_count"] == 0
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k != "objects"}, indent=2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--project", required=True, type=Path)
    p.add_argument("--output", required=True, type=Path)
    a = p.parse_args(sys.argv[sys.argv.index("--") + 1 :])
    bpy.ops.wm.open_mainfile(filepath=str(a.project.resolve()))
    arrange_review(bpy.context.scene)
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(a.project.resolve()))
    audit(a.output)
    print("blend_sha256", hashlib.sha256(a.project.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
