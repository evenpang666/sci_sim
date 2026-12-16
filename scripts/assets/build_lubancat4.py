"""Blender 5.3 reproducible asset preparation from a local official mesh cache.

Run after tessellate_lubancat4.py and prepare_lubancat4_textures.py. The official
CAD remains a separately obtained reference, with unresolved redistribution
permission. Generated derivatives inherit that provenance warning.
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector


def arguments():
    p = argparse.ArgumentParser()
    p.add_argument("--cache", type=Path, required=True)
    p.add_argument("--features", type=Path, required=True)
    p.add_argument("--textures", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--alignment", type=Path, required=True)
    p.add_argument("--render", action="store_true")
    return p.parse_args(sys.argv[sys.argv.index("--") + 1 :])


def collection(name):
    c = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(c)
    return c


def move(obj, coll):
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    coll.objects.link(obj)


def material(name, color, metallic=0, roughness=0.4):
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*color, 1)
    m.use_nodes = True
    m.node_tree.nodes.clear()
    p = m.node_tree.nodes.new("ShaderNodeBsdfPrincipled")
    p.name = "Principled BSDF"
    output = m.node_tree.nodes.new("ShaderNodeOutputMaterial")
    m.node_tree.links.new(p.outputs["BSDF"], output.inputs["Surface"])
    p.inputs["Base Color"].default_value = (*color, 1)
    p.inputs["Metallic"].default_value = metallic
    p.inputs["Roughness"].default_value = roughness
    return m


_linked_geometry = {}


def cube(name, pos, size, mat, coll, bevel=0):
    key = (tuple(round(float(x), 6) for x in size), mat.name)
    if key in _linked_geometry:
        data = _linked_geometry[key]
        o = bpy.data.objects.new("SM_" + name, data)
        coll.objects.link(o)
    else:
        x, y, z = (float(v) / 2 for v in size)
        vertices = [
            (-x, -y, -z),
            (x, -y, -z),
            (x, y, -z),
            (-x, y, -z),
            (-x, -y, z),
            (x, -y, z),
            (x, y, z),
            (-x, y, z),
        ]
        faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        o = mesh(name, vertices, faces, coll)
        o.data.materials.append(mat)
        _linked_geometry[key] = o.data
    o.location = pos
    if bevel:
        b = o.modifiers.new("Manufactured edge radius", "BEVEL")
        b.width = bevel
        b.segments = 2
        n = o.modifiers.new("Weighted corner normals", "WEIGHTED_NORMAL")
        n.keep_sharp = True
    return o


def mesh(name, vertices, faces, coll):
    m = bpy.data.meshes.new(name)
    m.from_pydata(vertices, [], faces)
    m.update()
    o = bpy.data.objects.new("SM_" + name, m)
    coll.objects.link(o)
    return o


def rounded_usb_shell(name, coll, mat):
    count = 32
    vertices = []
    for x, width, height in [
        (-0.005, 0.00828, 0.00260),
        (0.002, 0.00828, 0.00260),
        (-0.005, 0.00772, 0.00204),
        (0.002, 0.00772, 0.00204),
    ]:
        radius = height / 2
        for i in range(count):
            t = 2 * math.pi * i / count
            y = math.copysign(width / 2 - radius, math.cos(t)) + radius * math.cos(t)
            vertices.append((x, y, radius * math.sin(t)))
    faces = []
    for i in range(count):
        j = (i + 1) % count
        faces.extend(
            [
                (i, j, count + j, count + i),
                (2 * count + i, 3 * count + i, 3 * count + j, 2 * count + j),
                (i, 2 * count + i, 2 * count + j, j),
                (count + i, count + j, 3 * count + j, 3 * count + i),
            ]
        )
    obj = mesh(name, vertices, faces, coll)
    obj.data.materials.append(mat)
    for i, polygon in enumerate(obj.data.polygons):
        polygon.use_smooth = i % 4 < 2
    obj["basis"] = "Original USB-C sized rounded hollow shell; no manufacturer cable CAD supplied"
    return obj


def main():
    a = arguments()
    a.output.mkdir(parents=True, exist_ok=True)
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    bpy.context.preferences.filepaths.save_version = 0
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1
    cols = {
        name: collection("COL_" + name)
        for name in [
            "Reference",
            "Board",
            "Components",
            "Accessories",
            "Collision",
            "Interaction",
            "Presentation",
        ]
    }
    align = json.loads(a.alignment.read_text())
    xf = Matrix(align["step_mm_to_board_m"])
    with gzip.open(a.cache, "rt") as f:
        cache = json.load(f)
    if cache["source_sha256"] != "8f14c9132006c7136013e8ffd373dd4a31ad18f30ddf61867e4e0b7a09e347fc":
        raise ValueError("Cache source differs from the reviewed STEP")
    features = json.loads(a.features.read_text())
    metal = material("Brushed nickel shield", (0.48, 0.52, 0.57), 0.9, 0.26)
    solder = material("Lead free solder", (0.58, 0.61, 0.65), 0.85, 0.23)
    gold = material("Gold plated contacts", (0.64, 0.40, 0.12), 0.8, 0.26)
    plastic = material("Connector polymer", (0.025, 0.030, 0.038), 0, 0.38)
    ceramic = material("MLCC ceramic", (0.29, 0.24, 0.17), 0.05, 0.46)
    pcb = material("FR4 laminated edge", (0.055, 0.067, 0.047), 0.1, 0.55)
    silk = material("Package laser print", (0.52, 0.53, 0.50), 0, 0.68)
    cad_mats = {}
    board_objects = []
    official_bounds = []
    for index, part in enumerate(cache["parts"]):
        if index in align.get("exclude_part_indices", []):
            continue
        vertices = [tuple(xf @ Vector(v)) for v in part["vertices_mm"]]
        o = mesh(
            f"CAD_{index:03d}_{part['name']}",
            vertices,
            part["triangles"],
            cols["Board" if index == align["pcb_part_index"] else "Components"],
        )
        o["source"] = "Official board STEP " + cache["source_sha256"]
        o["assembly_path"] = part["path"]
        o["revision_caution"] = (
            "Official STEP is a 2023 mechanical template reused in the V1R2 folder; see sources.json"
        )
        slots = {}
        for face, rgb in zip(o.data.polygons, part["colors"]):
            rgb = tuple(round(v, 3) for v in rgb)
            if index == 0 and (rgb[0] > 0.9 and rgb[1] < 0.3 or rgb[2] > 0.9 and rgb[0] < 0.1):
                rgb = (0.025, 0.026, 0.030)
            elif index == 0 and rgb == (0.238, 0.238, 0.238):
                rgb = (0.024, 0.026, 0.029)
            elif index == 14 and rgb[2] > 0.9 and rgb[0] < 0.05:
                rgb = (0.16, 0.035, 0.23)
            elif index in [18, 22] and rgb[0] > 0.15 and rgb[1] < 0.1:
                rgb = (0.025, 0.026, 0.030)
            elif index in [21, 22] and rgb[0] > 0.7 and rgb[1] > 0.7 and rgb[2] < 0.6:
                rgb = (0.49, 0.52, 0.55)
            elif index == 23 and rgb[1] > 0.9 and rgb[0] < 0.1:
                rgb = (0.65, 0.025, 0.01)
            elif index == 0 and rgb[0] > 0.7 and rgb[1] > 0.9:
                rgb = (0.52, 0.49, 0.39)
            if rgb not in cad_mats:
                # Original CAD palette retained with physically distinct responses.
                bright = max(rgb)
                spread = max(rgb) - min(rgb)
                mm = 0.85 if bright > 0.45 and spread < 0.10 else 0.0
                rr = 0.28 if mm else 0.44
                cad_mats[rgb] = material("CAD_" + str(rgb), rgb, mm, rr)
            mat = cad_mats[rgb]
            if mat.name not in slots:
                slots[mat.name] = len(o.data.materials)
                o.data.materials.append(mat)
            face.material_index = slots[mat.name]
        # Mesh is editable per assembly component; no joined black-box board.
        board_objects.append(o)
        official_bounds.append(
            (
                [min(v[j] for v in vertices) for j in range(3)],
                [max(v[j] for v in vertices) for j in range(3)],
                index,
            )
        )
    board = board_objects[
        [
            i for i in range(len(cache["parts"])) if i not in align.get("exclude_part_indices", [])
        ].index(align["pcb_part_index"])
    ]
    images = []
    for side in ["top", "bottom"]:
        img = bpy.data.images.load(str((a.textures / f"pcb_{side}.png").resolve()))
        img.pack()
        images.append(img)
        mat = material(
            "PCB " + side + " solder mask and official silk", (0.05, 0.05, 0.05), 0.06, 0.38
        )
        nodes = mat.node_tree.nodes
        tex = nodes.new("ShaderNodeTexImage")
        tex.image = img
        mat.node_tree.links.new(
            tex.outputs["Color"], nodes.get("Principled BSDF").inputs["Base Color"]
        )
        orm = bpy.data.images.load(str((a.textures / f"pcb_{side}_orm.png").resolve()))
        orm.colorspace_settings.name = "Non-Color"
        orm.pack()
        ot = nodes.new("ShaderNodeTexImage")
        ot.image = orm
        sep = nodes.new("ShaderNodeSeparateColor")
        mat.node_tree.links.new(ot.outputs["Color"], sep.inputs["Color"])
        mat.node_tree.links.new(
            sep.outputs["Green"], nodes.get("Principled BSDF").inputs["Roughness"]
        )
        mat.node_tree.links.new(
            sep.outputs["Blue"], nodes.get("Principled BSDF").inputs["Metallic"]
        )
        mat["uv"] = "u=(board_x+.0425)/.085; v=(board_y+.028)/.056"
        board.data.materials.append(mat)
    board.data.materials.append(pcb)
    top_index = len(board.data.materials) - 3
    bottom_index = top_index + 1
    edge_index = top_index + 2
    uv = board.data.uv_layers.new(name="PCB physical XY")
    for poly in board.data.polygons:
        z = sum(
            board.data.vertices[board.data.loops[li].vertex_index].co.z for li in poly.loop_indices
        ) / len(poly.loop_indices)
        if abs(z - 0.0008) < 0.000021 and poly.normal.z > 0.95:
            poly.material_index = top_index
        elif abs(z + 0.0008) < 0.000021 and poly.normal.z < -0.95:
            poly.material_index = bottom_index
        elif all(
            abs(board.data.vertices[board.data.loops[li].vertex_index].co.z) <= 0.000801
            for li in poly.loop_indices
        ):
            poly.material_index = edge_index
        for li in poly.loop_indices:
            v = board.data.vertices[board.data.loops[li].vertex_index].co
            uv.data[li].uv = ((v.x + 0.0425) / 0.085, (v.y + 0.028) / 0.056)
    # Supplement real 2D package footprints missing from the mechanical CAD.
    # Heights and terminal construction are estimates, never invented positions.
    supplemental = []
    for side, sign in [("TOP", 1), ("BOT", -1)]:
        seen = []
        for rec in features["sides"][side]["package_graphics"]:
            b = rec["bounds"]
            lo = b["min_mm"]
            hi = b["max_mm"]
            dx = hi[0] - lo[0]
            dy = hi[1] - lo[1]
            if not (
                0.35 < min(dx, dy) < 2
                and 0.65 < max(dx, dy) < 4.5
                and max(dx, dy) / min(dx, dy) < 4
            ):
                continue
            x = (lo[0] + hi[0]) / 2 - 42.5
            y = (lo[1] + hi[1]) / 2 - 28
            if any((x - u) ** 2 + (y - v) ** 2 < 0.3**2 for u, v in seen):
                continue
            seen.append((x, y))
            h = 0.48 if max(dx, dy) < 2.8 else 0.75
            pos = (x / 1000, y / 1000, sign * (0.8 + h / 2) / 1000)
            # Skip footprints enclosed inside an existing official component.
            if any(
                idx != align["pcb_part_index"]
                and all(lo[j] - 0.00005 < pos[j] < hi[j] + 0.00005 for j in range(3))
                for lo, hi, idx in official_bounds
            ):
                continue
            body = cube(
                f"{side}_footprint_{rec['handle']}",
                pos,
                (dx * 0.00076, dy * 0.00076, h / 1000),
                (
                    plastic
                    if rec.get("nearest_reference", "C").startswith(("R", "U", "Q", "D"))
                    else ceramic
                ),
                cols["Components"],
                0.00004,
            )
            body["source_dxf_handle"] = rec["handle"]
            body["approximation"] = (
                "Package inferred from silk footprint; height and end terminations estimated"
            )
            supplemental.append(body)
            board_objects.append(body)
            axis = 0 if dx > dy else 1
            for end in [-1, 1]:
                p = list(pos)
                p[axis] += end * (dx if axis == 0 else dy) * 0.00031
                size = [dx * 0.0008, dy * 0.0008, h * 0.00104]
                size[axis] = (dx if axis == 0 else dy) * 0.00016
                supplemental.append(
                    cube(
                        f"{side}_termination_{rec['handle']}_{end}",
                        p,
                        size,
                        solder,
                        cols["Components"],
                        0.000025,
                    )
                )
    # Reviewed main footprint absent from mechanical template: opaque IC body.
    for comp in features["sides"]["TOP"]["main_component_boxes"]:
        if comp.get("reference") != "U13":
            continue
        center = comp["center_mm"]
        obj = cube(
            "U13_package_estimate",
            ((center[0] - 42.5) / 1000, (center[1] - 28) / 1000, 0.0012),
            (0.0048, 0.0048, 0.0008),
            plastic,
            cols["Components"],
            0.00008,
        )
        obj["approximation"] = "Official V1R2 XY package footprint; body height .8mm estimate"
        supplemental.append(obj)
    board_objects.extend(o for o in supplemental if o not in board_objects)
    # Controlled, board-specific chip top labels from the official mechanical template.
    for spec in align.get("package_labels", []):
        bpy.ops.object.text_add(location=spec["position_m"])
        o = bpy.context.object
        o.name = "SM_" + spec["name"]
        o.data.body = spec["text"]
        o.data.size = spec["size_m"]
        o.data.extrude = 0
        o.data.materials.append(silk)
        move(o, cols["Components"])
        board_objects.append(o)
    contract = json.loads((a.output / "asset_contract.json").read_text())
    # Original operating props: physically scaled USB-C tips and molded grips.
    plugs = {}
    for key in ["power", "usb"]:
        objects = []
        col = collection("COL_Accessory_" + key)
        objects.append(
            cube(key + "_grip", (0.012, 0, 0), (0.020, 0.0115, 0.0065), plastic, col, 0.0012)
        )
        objects.append(
            cube(
                key + "_strain_relief", (0.025, 0, 0), (0.007, 0.006, 0.0048), plastic, col, 0.0007
            )
        )
        # Hollow metal shell around the front end, local insertion direction -X.
        objects.append(rounded_usb_shell(key + "_rounded_shell", col, metal))
        objects.append(
            cube(
                key + "_tip_insulator",
                (-0.0002, 0, 0),
                (0.0038, 0.0065, 0.0007),
                plastic,
                col,
                0.00012,
            )
        )
        for i in range(12):
            for z in [-1, 1]:
                objects.append(
                    cube(
                        key + f"_contact_{i}_{z}",
                        (-0.001, (i - 5.5) * 0.0005, z * 0.00040),
                        (0.0028, 0.00022, 0.00006),
                        gold,
                        col,
                    )
                )
        plugs[key] = objects
    # Independent collision objects are editable and excluded from visual export.
    for key, record in contract["collision"].items():
        for i, p in enumerate(record["primitives"]):
            if p["shape"] == "box":
                o = cube(f"COL_{key}_{i}", p["position_m"], p["size_m"], plastic, cols["Collision"])
            elif p["shape"] == "cylinder":
                bpy.ops.mesh.primitive_cylinder_add(
                    vertices=24,
                    radius=p["radius_m"],
                    depth=p["length_m"],
                    location=p["position_m"],
                    rotation=(0, math.pi / 2, 0),
                )
                o = bpy.context.object
                o.name = f"COL_{key}_{i}"
                move(o, cols["Collision"])
            else:
                continue
            o.display_type = "WIRE"
            o.hide_render = True
            o["asset_owner"] = key
    for name, record in contract["interfaces"].items():
        if isinstance(record, dict) and "position_m" in record:
            o = bpy.data.objects.new("FRAME_" + name, None)
            cols["Interaction"].objects.link(o)
            o.location = record["position_m"]
            o.empty_display_size = 0.004
            o["definition"] = json.dumps(record)
    for c in [cols["Collision"], cols["Reference"]]:
        c.hide_render = True
    # Save full source before disposable export optimization.
    scene["source_step_sha256"] = cache["source_sha256"]
    scene["asset_license"] = "See sources.json; CAD derivative redistribution permission unresolved"
    scene["revision_status"] = (
        "V1R2 XY reference; retained 2023 STEP template and mismatched underside silk documented"
    )
    scene["approximations"] = (
        "See asset_contract.json and sources.json; no measured mass/friction or electrical simulation"
    )
    bpy.ops.wm.save_as_mainfile(filepath=str((a.output / "lubancat4.blend").resolve()))

    def export(objects, name, budget):
        bpy.ops.object.select_all(action="DESELECT")
        for o in objects:
            if o.type == "FONT":
                o.select_set(True)
                bpy.context.view_layer.objects.active = o
                bpy.ops.object.convert(target="MESH")
                o = bpy.context.object
                o.select_set(False)
        saved = []
        added = []
        for obj in objects:
            for modifier in obj.modifiers:
                if (
                    modifier.type == "BEVEL"
                    and obj.name.startswith("SM_")
                    and not obj.name.startswith("SM_CAD_")
                ):
                    saved.append((modifier, modifier.show_viewport, modifier.show_render))
                    modifier.show_viewport = False
                    modifier.show_render = False
        bpy.context.view_layer.update()
        depsgraph = bpy.context.evaluated_depsgraph_get()
        counts = {}
        for obj in objects:
            if obj.type == "MESH":
                evaluated = obj.evaluated_get(depsgraph)
                evaluated.data.calc_loop_triangles()
                counts[obj] = len(evaluated.data.loop_triangles)
        fixed = sum(count for obj, count in counts.items() if count <= 3000)
        reducible = sum(count for obj, count in counts.items() if count > 3000)
        ratio = min(1, max(0.05, (budget - fixed) / max(1, reducible)))
        for obj, count in counts.items():
            if count > 3000 and ratio < 1:
                modifier = obj.modifiers.new("Runtime triangle budget", "DECIMATE")
                modifier.ratio = ratio * 0.97
                added.append((obj, modifier))
        for obj in objects:
            obj.select_set(True)
        # Z-up numeric coordinates are deliberately retained. This is recorded
        # in the contract; SAPIEN does not add an implicit glTF Y-up conversion.
        bpy.ops.export_scene.gltf(
            filepath=str((a.output / (name + ".glb")).resolve()),
            export_format="GLB",
            use_selection=True,
            export_yup=False,
            export_apply=True,
            export_texcoords=True,
            export_normals=True,
        )
        for obj, modifier in added:
            obj.modifiers.remove(modifier)
        for modifier, viewport, render in saved:
            modifier.show_viewport, modifier.show_render = viewport, render
        bpy.context.view_layer.update()

    export(board_objects, "board", 270000)
    for key, objects in plugs.items():
        export(objects, key + "_plug", 10000)
    if a.render:
        # Render the board from all physical sides using one reproducible studio.
        for c in bpy.data.collections:
            if c.name.startswith("COL_Accessory"):
                c.hide_render = True
        scene.render.engine = "CYCLES"
        scene.cycles.samples = 24
        scene.cycles.use_denoising = True
        scene.world.color = (0.05, 0.05, 0.05)
        scene.view_settings.exposure = -1.0
        background = material("Studio charcoal", (0.022, 0.028, 0.036), 0, 0.6)
        floor = cube(
            "Studio_ground", (0, 0, -0.02), (0.6, 0.6, 0.001), background, cols["Presentation"]
        )
        for name, pos, power, size in [
            ("Key", (0.02, -0.08, 0.17), 1.6, 0.13),
            ("Fill", (-0.12, 0.04, 0.09), 1.0, 0.12),
            ("Rim", (0.10, 0.09, 0.10), 1.5, 0.08),
            ("Underside", (0.02, -0.08, -0.15), 1.6, 0.14),
        ]:
            data = bpy.data.lights.new(name, "AREA")
            data.energy = power
            data.shape = "DISK"
            data.size = size
            o = bpy.data.objects.new(name, data)
            cols["Presentation"].objects.link(o)
            o.location = pos
            o.rotation_euler = (Vector((0, 0, 0)) - o.location).to_track_quat("-Z", "Y").to_euler()
        data = bpy.data.cameras.new("Asset review")
        camera = bpy.data.objects.new("Asset review", data)
        cols["Presentation"].objects.link(camera)
        scene.camera = camera
        data.type = "ORTHO"
        data.clip_start = 0.001
        data.clip_end = 10
        scene.render.resolution_x = 1200
        scene.render.resolution_y = 900
        scene.render.resolution_percentage = 100
        out = a.output / "previews"
        out.mkdir(exist_ok=True)
        for name, pos, scale in [
            ("hero", (0.11, -0.105, 0.14), 0.132),
            ("top", (0, 0, 0.20), 0.115),
            ("bottom", (0, 0, -0.20), 0.115),
            ("ports_right", (0.17, 0, 0.05), 0.113),
            ("ports_left", (-0.17, 0, 0.055), 0.113),
            ("edge_header", (0, -0.17, 0.05), 0.113),
            ("edge_camera", (0, 0.17, 0.05), 0.113),
            ("detail_maskrom", (0.11, -0.025, 0.045), 0.054),
        ]:
            floor.hide_render = name == "bottom"
            target = Vector((0.030, -0.008, 0.002) if name == "detail_maskrom" else (0, 0, 0.003))
            camera.location = pos
            camera.rotation_euler = (target - camera.location).to_track_quat("-Z", "Y").to_euler()
            data.ortho_scale = scale
            scene.render.filepath = str((out / (name + ".png")).resolve())
            bpy.ops.render.render(write_still=True)
        # Review original cable ends from the front and rear in a shared frame.
        cols["Board"].hide_render = True
        cols["Components"].hide_render = True
        original_positions = {
            obj: obj.location.copy() for objects in plugs.values() for obj in objects
        }
        for key, objects in plugs.items():
            bpy.data.collections["COL_Accessory_" + key].hide_render = False
            for obj in objects:
                obj.location.y += -0.010 if key == "power" else 0.010
        floor.hide_render = False
        camera.location = (-0.065, -0.072, 0.066)
        camera.rotation_euler = (
            (Vector((0.008, 0, 0)) - camera.location).to_track_quat("-Z", "Y").to_euler()
        )
        data.ortho_scale = 0.070
        scene.render.filepath = str((out / "plugs.png").resolve())
        bpy.ops.render.render(write_still=True)
        for obj, position in original_positions.items():
            obj.location = position
        cols["Board"].hide_render = False
        cols["Components"].hide_render = False
        for key in plugs:
            bpy.data.collections["COL_Accessory_" + key].hide_render = True
        camera.location = (0.11, -0.105, 0.14)
        camera.rotation_euler = (
            (Vector((0, 0, 0.003)) - camera.location).to_track_quat("-Z", "Y").to_euler()
        )
        data.ortho_scale = 0.132
        # Preserve studio setup for subsequent editable review as well.
        bpy.ops.wm.save_as_mainfile(filepath=str((a.output / "lubancat4.blend").resolve()))


if __name__ == "__main__":
    main()
