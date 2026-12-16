"""Build original passive guide tooling; vendor board assets stay unchanged."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import bpy
from mathutils import Vector


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1 :])
    out = args.output.resolve()
    (out / "test_nest_collision").mkdir(parents=True, exist_ok=True)
    for obsolete in (out / "test_nest_collision").glob("guide_*.obj"):
        obsolete.unlink()
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    bpy.context.preferences.filepaths.save_version = 0
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    parts = []
    coll = bpy.data.collections.new("COL_GuidedTestNest")
    scene.collection.children.link(coll)
    collision_collection = bpy.data.collections.new("COL_Collision_GuidedTestNest")
    scene.collection.children.link(collision_collection)
    frames = bpy.data.collections.new("COL_Interaction_GuidedTestNest")
    scene.collection.children.link(frames)
    mat = bpy.data.materials.new("Tooling polymer estimate")
    mat.use_nodes = True
    mat.diffuse_color = (0.065, 0.19, 0.23, 1)
    node = mat.node_tree.nodes.get("Principled BSDF")
    node.inputs["Base Color"].default_value = mat.diffuse_color
    node.inputs["Roughness"].default_value = 0.44

    def add_mesh(name, vertices, faces, record):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(vertices, [], faces)
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        coll.objects.link(obj)
        obj.data.materials.append(mat)
        obj["basis"] = "Original tooling; dimensions in metres are design assumptions"
        bevel = obj.modifiers.new("Visual edge radius", "BEVEL")
        bevel.width, bevel.segments = 0.00045, 3
        obj.modifiers.new("Weighted normals", "WEIGHTED_NORMAL")
        obj["collision"] = json.dumps(record)
        proxy = bpy.data.objects.new("COL_" + name, mesh.copy())
        collision_collection.objects.link(proxy)
        proxy.hide_render = True
        proxy.hide_set(True)
        proxy.display_type = "WIRE"
        proxy["collision"] = json.dumps(record)
        parts.append(record)

    def box(name, center, size):
        x, y, z = [s / 2 for s in size]
        vertices = [
            [center[0] + a, center[1] + b, center[2] + c]
            for a, b, c in [
                (-x, -y, -z),
                (x, -y, -z),
                (x, y, -z),
                (-x, y, -z),
                (-x, -y, z),
                (x, -y, z),
                (x, y, z),
                (-x, y, z),
            ]
        ]
        faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        add_mesh(
            name,
            vertices,
            faces,
            {"name": name, "shape": "box", "position_m": center, "size_m": size},
        )

    def rail(name, axis, side, bounds, inner, outer, throat=0.020):
        # Vertical lower land, then a 45-degree outward lead-in.
        # Guides touch bare PCB edge segments; rear stops touch the lower
        # connector shells and end below their nominal underside elevation.
        section = [
            (inner, 0.008),
            (outer, 0.008),
            (outer, throat + 0.006),
            (inner + 0.006, throat + 0.006),
            (inner, throat),
        ]
        vertices = []
        for longitudinal in bounds:
            for distance, z in section:
                vertices.append(
                    [longitudinal, side * distance, z]
                    if axis == "y"
                    else [side * distance, longitudinal, z]
                )
        faces = [tuple(range(4, -1, -1)), tuple(range(5, 10))]
        faces += [(i, (i + 1) % 5, (i + 1) % 5 + 5, i + 5) for i in range(5)]
        center = sum((Vector(v) for v in vertices), Vector()) / len(vertices)
        fixed = []
        for face in faces:
            a, b, c = [Vector(vertices[i]) for i in face[:3]]
            middle = sum((Vector(vertices[i]) for i in face), Vector()) / len(face)
            fixed.append(
                tuple(reversed(face)) if (b - a).cross(c - a).dot(middle - center) < 0 else face
            )
        relative = "test_nest_collision/" + name + ".obj"
        lines = ["v " + " ".join(f"{x:.9f}" for x in v) for v in vertices]
        lines += ["f " + " ".join(str(i + 1) for i in face) for face in fixed]
        (out / relative).write_text("\n".join(lines) + "\n")
        add_mesh(
            name,
            vertices,
            fixed,
            {
                "name": name,
                "shape": "convex",
                "path": relative,
                "position_m": [0, 0, 0],
                "bounds_m": [
                    [min(v[i] for v in vertices) for i in range(3)],
                    [max(v[i] for v in vertices) for i in range(3)],
                ],
            },
        )

    contract = json.loads((out / "asset_contract.json").read_text())
    # Original recessed mounting plate; underside components remain above it.
    box("nest_mounting_plate", [0, 0, 0.00875], [0.140, 0.102, 0.0015])
    plate = coll.objects["nest_mounting_plate"]
    dark = mat.copy()
    dark.name = "Graphite fixture base"
    dark.diffuse_color = (0.035, 0.050, 0.060, 1)
    dark.node_tree.nodes.get("Principled BSDF").inputs[
        "Base Color"
    ].default_value = dark.diffuse_color
    plate.data.materials.clear()
    plate.data.materials.append(dark)
    outer, inner = 0.00215, 0.00145
    wall, middle = (outer - inner) / 2, (outer + inner) / 2
    for index, hole in enumerate(contract["geometry"]["holes_m"]):
        for side in (-1, 1):
            box(
                f"support_{index}_x{side}",
                [hole[0] + side * middle, hole[1], 0.014],
                [2 * wall, 2 * outer, 0.012],
            )
            box(
                f"support_{index}_y{side}",
                [hole[0], hole[1] + side * middle, 0.014],
                [2 * inner, 2 * wall, 0.012],
            )
    for side in (-1, 1):
        spans = (
            [(-0.044, -0.031), (-0.008, 0.024), (0.0365, 0.044)]
            if side == 1
            else [(-0.044, -0.031), (-0.008, 0.044)]
        )
        for index, bounds in enumerate(spans):
            rail(f"guide_y{side}_{index}", "y", side, bounds, 0.02855, 0.037)
    for index, bounds in enumerate([(-0.025, -0.012), (0.012, 0.026)]):
        rail(f"guide_rear_{index}", "x", -1, bounds, 0.04665, 0.055, throat=0.0165)
    for index, bounds in enumerate([(-0.028, -0.023), (0.0225, 0.028)]):
        rail(f"guide_front_{index}", "x", 1, bounds, 0.04305, 0.0515)

    # Cosmetic fastener heads are outside the board and both connector routes.
    metal = mat.copy()
    metal.name = "Brushed fastener steel"
    principled = metal.node_tree.nodes.get("Principled BSDF")
    principled.inputs["Base Color"].default_value = (0.23, 0.27, 0.29, 1)
    principled.inputs["Metallic"].default_value = 0.85
    principled.inputs["Roughness"].default_value = 0.32
    for x in (-0.062, 0.062):
        for y in (-0.043, 0.043):
            # Annular screw head leaves a real hexagonal socket open visually.
            vertices, faces = [], []
            import math

            for z, radius in [
                (0.0095, 0.0022),
                (0.0107, 0.0022),
                (0.0107, 0.0010),
                (0.0096, 0.0010),
            ]:
                vertices += [
                    (
                        x + radius * math.cos(i * math.tau / 12),
                        y + radius * math.sin(i * math.tau / 12),
                        z,
                    )
                    for i in range(12)
                ]
            for row in range(3):
                for i in range(12):
                    j = (i + 1) % 12
                    faces.append(
                        (row * 12 + i, row * 12 + j, (row + 1) * 12 + j, (row + 1) * 12 + i)
                    )
            mesh = bpy.data.meshes.new("fastener")
            mesh.from_pydata(vertices, [], faces)
            obj = bpy.data.objects.new(f"Visual_fastener_{x}_{y}", mesh)
            coll.objects.link(obj)
            obj.data.materials.append(metal)
            obj["scope"] = "Cosmetic fastener, outside interaction paths; no small screw collision"

    spec = {
        "schema_version": 1,
        "name": "LubanCat-4 guided test nest",
        "revision": "task-tooling-v5-shallow",
        "unit": "m",
        "up": "+Z",
        "origin": "Test platform centre at tabletop top; instrument anchor",
        "basis": "Original tooling design assumptions; not vendor CAD or measured manufactured tooling",
        "visual": "guided_test_nest.glb",
        "source_blend": "guided_test_nest.blend",
        "collision": "test_nest_collision.json",
        "board_seated_center_m": [0, 0, 0.0208],
        "lead_in": {
            "height_m": 0.006,
            "pcb_y_throat_height_m": 0.020,
            "rear_shell_x_throat_height_m": 0.0165,
            "front_pcb_x_throat_height_m": 0.020,
            "top_height_m": 0.026,
            "purpose": "Shallow placement aid, without a guaranteed passive capture envelope",
            "horizontal_relief_m": 0.006,
            "angle_degrees": 45,
            "nominal_pcb_edge_clearance_m": 0.00055,
        },
        "grip_notches": {
            "x_interval_m": [-0.031, -0.008],
            "sides": ["+Y", "-Y"],
            "width_m": 0.023,
            "clear_down_to_m": 0.0095,
            "grip_x_m": -0.020,
        },
        "connector_opening": {"edge": "+X", "y_interval_m": [-0.023, 0.0225]},
        "guide_friction_estimate": {"static": 0.18, "dynamic": 0.12, "restitution": 0},
        "limitations": [
            "Passive lead-in; no clamp, snap, magnet or pose correction",
            "Placement envelope requires physical validation; no robot reachability claim",
            "Protruding connector shells may hang on guides during large-offset drops; capture is not guaranteed",
        ],
    }
    (out / "test_nest_collision.json").write_text(
        json.dumps({"primitives": parts}, indent=2) + "\n"
    )
    (out / "test_nest.json").write_text(json.dumps(spec, indent=2) + "\n")
    for name, position in (
        ("Board_seated", spec["board_seated_center_m"]),
        ("Grasp_notch_plus_y", [-0.020, 0.028, 0.0208]),
        ("Grasp_notch_minus_y", [-0.020, -0.028, 0.0208]),
    ):
        frame = bpy.data.objects.new(name, None)
        frames.objects.link(frame)
        frame.location = position
        frame.empty_display_type = "ARROWS"
        frame.empty_display_size = 0.010
    for obj in coll.objects:
        obj.select_set(True)
    bpy.ops.export_scene.gltf(
        filepath=str(out / "guided_test_nest.glb"),
        export_format="GLB",
        use_selection=True,
        export_yup=False,
        export_apply=True,
    )
    scene["fixture_spec"] = json.dumps(spec)
    bpy.ops.wm.save_as_mainfile(filepath=str(out / "guided_test_nest.blend"))
    print("Nest built:", len(parts), "independent collision pieces")


if __name__ == "__main__":
    main()
