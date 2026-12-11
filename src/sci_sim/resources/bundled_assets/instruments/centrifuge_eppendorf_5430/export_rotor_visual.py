"""Extract the manually aligned rotor visual mesh from RotorCollision.blend.

The mesh's world coordinates in the Blender project are already the rotor-link
coordinates shared with the hand-authored collision mesh.
"""

import sys
from pathlib import Path

import bpy


asset_dir = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
output_path = Path(sys.argv[sys.argv.index("--") + 2]).resolve()
project_path = asset_dir / "ManuallyConstructed" / "RotorCollision.blend"
bpy.ops.wm.open_mainfile(filepath=str(project_path))

rotor = bpy.data.objects.get("rotor-visual-0.obj")
if rotor is None or rotor.type != "MESH":
    raise ValueError(f"Expected mesh object rotor-visual-0.obj in {project_path}")

vertices = [rotor.matrix_world @ vertex.co for vertex in rotor.data.vertices]
faces = [tuple(polygon.vertices) for polygon in rotor.data.polygons]
if any(len(face) != 3 for face in faces):
    raise ValueError("The manually aligned rotor visual must contain triangulated faces")

output_path.parent.mkdir(parents=True, exist_ok=True)
with output_path.open("w", encoding="ascii") as output:
    output.write("o rotor_visual\n")
    for vertex in vertices:
        output.write(f"v {vertex.x:.10g} {vertex.y:.10g} {vertex.z:.10g}\n")
    for face in faces:
        output.write(f"f {face[0] + 1} {face[1] + 1} {face[2] + 1}\n")
