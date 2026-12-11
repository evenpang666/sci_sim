"""Repair tiny topological defects in the manually authored 5430 rotor mesh.

The Blender project remains the editable source. This script welds only vertices
within 1 micrometre, dissolves resulting zero-area geometry, and exports a
watertight STL in the rotor-link coordinate frame.
"""

import sys
from pathlib import Path

import bpy
import bmesh


asset_dir = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
output_path = Path(sys.argv[sys.argv.index("--") + 2]).resolve()
project_path = asset_dir / "ManuallyConstructed" / "RotorCollision.blend"

bpy.ops.wm.open_mainfile(filepath=str(project_path))
collision = bpy.data.objects.get("collision")
if collision is None or collision.type != "MESH":
    raise RuntimeError("RotorCollision.blend must contain a mesh named 'collision'")

mesh = collision.data.copy()
repaired = bpy.data.objects.new("collision_repaired", mesh)
bpy.context.scene.collection.objects.link(repaired)
repaired.matrix_world = collision.matrix_world.copy()

bm = bmesh.new()
bm.from_mesh(mesh)
bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-6)
bm.normal_update()

boundary_edges = [edge for edge in bm.edges if edge.is_boundary]
non_manifold_edges = [edge for edge in bm.edges if not edge.is_manifold]
zero_area_faces = [face for face in bm.faces if face.calc_area() <= 1e-12]
if boundary_edges or non_manifold_edges or zero_area_faces:
    raise RuntimeError(
        "Rotor mesh repair did not produce a closed manifold: "
        f"{len(boundary_edges)} boundary edges, "
        f"{len(non_manifold_edges)} non-manifold edges, "
        f"{len(zero_area_faces)} zero-area faces"
    )

bm.to_mesh(mesh)
bm.free()
mesh.update()

# Apply the Blender object transform to the vertices so the STL is expressed in
# the same rotor-link coordinates as the existing manual export.
bpy.context.view_layer.objects.active = repaired
repaired.select_set(True)
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
output_path.parent.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.stl_export(
    filepath=str(output_path),
    export_selected_objects=True,
    apply_modifiers=True,
    global_scale=1.0,
)
print(
    f"Exported repaired rotor collision mesh to {output_path} "
    f"({len(mesh.vertices)} vertices, {len(mesh.polygons)} polygons)"
)
