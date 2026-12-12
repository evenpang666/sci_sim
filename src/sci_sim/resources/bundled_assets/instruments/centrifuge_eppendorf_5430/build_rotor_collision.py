"""Build the approximate 5430 rotor collision mesh with two 16-sided bores.

Run through Blender in background mode. The bore frames are read from
``model.json`` so the collision channels stay aligned with the demo targets.
All dimensions are in metres in the rotor link frame.
"""

import json
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector


asset_dir = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
build_data = json.loads(sys.argv[sys.argv.index("--") + 2])
rotor_frame = Matrix(build_data["rotor_frame"])
inverse_rotor_frame = rotor_frame.inverted()

bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete(use_global=False)

# The source visual bounds are approximately 216 mm across and 46 mm tall.
# This simple disk is an engineering approximation of the rotor silhouette.
bpy.ops.mesh.primitive_cylinder_add(
    vertices=128,
    radius=0.105,
    depth=0.0517,
    location=(0.0, 0.0, 0.01985),
)
rotor = bpy.context.object
rotor.name = "rotor_collision_approximation"
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)

for slot_name in ("0", "15"):
    slot_model = Matrix(build_data["slot_frames"][slot_name])
    slot_local = inverse_rotor_frame @ slot_model
    center = slot_local.translation
    axis = slot_local.to_3x3().col[2].normalized()

    channel_start, channel_end = build_data["channel_range_m"]
    midpoint = center + axis * ((channel_start + channel_end) * 0.5)
    depth = channel_end - channel_start

    bpy.ops.mesh.primitive_cylinder_add(
        vertices=build_data["bore_sides"],
        radius=build_data["bore_radius_m"],
        depth=depth,
        end_fill_type="NGON",
        location=midpoint,
    )
    cutter = bpy.context.object
    cutter.name = f"bore_cutter_{slot_name}"
    cutter.rotation_mode = "QUATERNION"
    cutter.rotation_quaternion = Vector((0.0, 0.0, 1.0)).rotation_difference(axis)
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)

    bpy.context.view_layer.objects.active = rotor
    boolean = rotor.modifiers.new(f"16_sided_bore_{slot_name}", "BOOLEAN")
    boolean.operation = "DIFFERENCE"
    boolean.solver = "EXACT"
    boolean.object = cutter
    bpy.ops.object.modifier_apply(modifier=boolean.name)
    bpy.data.objects.remove(cutter, do_unlink=True)

rotor.data.name = "rotor_collision_approximation_mesh"
rotor.modifiers.clear()
rotor.select_set(True)
bpy.context.view_layer.objects.active = rotor
bpy.ops.object.mode_set(mode="EDIT")
bpy.ops.mesh.select_all(action="SELECT")
bpy.ops.mesh.normals_make_consistent(inside=False)
bpy.ops.object.mode_set(mode="OBJECT")

collision_dir = asset_dir / "collision"
collision_dir.mkdir(exist_ok=True)
bpy.ops.wm.stl_export(filepath=str(collision_dir / "rotor_two_bores.stl"), ascii_format=False)
bpy.ops.wm.save_as_mainfile(filepath=str(asset_dir / "rotor_collision.blend"))
