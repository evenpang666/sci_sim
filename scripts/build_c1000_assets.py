"""Rebuild the bundled C1000 visual, collision, URDF, and inertial assets."""

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from scipy.spatial.transform import Rotation


PROJECT_ROOT = Path(__file__).resolve().parents[1]
ASSET_DIR = (
    PROJECT_ROOT
    / "src/sci_sim/resources/bundled_assets/instruments/thermal_cycler_biorad_c1000"
)
MODEL_XML = "model/instrument/thermal_cycler_biorad_c1000.xml"
TARGET_MASS_KG = 21.0


def vector(value, default):
    return np.asarray([float(item) for item in (value or default).split()], dtype=float)


def pose_matrix(position, quaternion):
    w, x, y, z = quaternion
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    result[:3, 3] = position
    return result


def parse_geom_pose(geom):
    return pose_matrix(
        vector(geom.get("pos"), "0 0 0"),
        vector(geom.get("quat"), "1 0 0 0"),
    )


def source_body_transform(body, group, source_model):
    collision_geoms = [geom for geom in body.findall("geom") if geom.get("class") == "collision"]
    for geom in collision_geoms:
        size = vector(geom.get("size"), "")
        matching = [
            item
            for item in source_model["collisions"]
            if item["group"] == group
            and len(item["size"]) == len(size)
            and np.allclose(item["size"], size, rtol=0, atol=1e-8)
        ]
        if matching:
            return np.asarray(matching[0]["matrix"], dtype=float) @ np.linalg.inv(
                parse_geom_pose(geom)
            )
    raise ValueError(f"Cannot align source collision geometry for {body.get('name')}")


def source_visual_group(
    source_assets, body, body_transform, link_frame, materials, material_textures
):
    meshes = {}
    source_to_link = np.linalg.inv(link_frame) @ body_transform
    for geom in body.findall("geom"):
        if geom.get("class") != "visual" or geom.get("mesh") is None:
            continue
        name = geom.get("mesh")
        mesh_path = source_assets / name
        if not mesh_path.suffix:
            mesh_path = mesh_path.with_suffix(".obj")
        mesh = trimesh.load(mesh_path, force="mesh", process=False)
        mesh.apply_transform(source_to_link)
        rgba = materials[geom.get("material")]
        material_args = {
            "baseColorFactor": np.clip(np.rint(rgba * 255), 0, 255)
            .astype(np.uint8)
            .tolist()
        }
        texture_path = material_textures.get(geom.get("material"))
        if texture_path is not None:
            material_args["baseColorTexture"] = Image.open(texture_path).copy()
        mesh.visual.material = trimesh.visual.material.PBRMaterial(**material_args)
        meshes[name] = mesh
    return meshes


def box_mesh(half_size, transform):
    mesh = trimesh.creation.box(extents=2 * np.asarray(half_size, dtype=float))
    mesh.apply_transform(transform)
    return mesh


def clipped_body_boxes(record, cavity_center):
    transform = np.asarray(record["matrix"], dtype=float)
    half_size = np.asarray(record["size"], dtype=float)
    extent = np.abs(transform[:3, :3]) @ half_size
    low, high = transform[:3, 3] - extent, transform[:3, 3] + extent
    cut_low = np.asarray(cavity_center) + [-0.061, -0.042, 0.178 - cavity_center[2]]
    cut_high = np.asarray(cavity_center) + [0.061, 0.042, 0.40 - cavity_center[2]]
    overlap_low = np.maximum(low, cut_low)
    overlap_high = np.minimum(high, cut_high)
    if np.any(overlap_low >= overlap_high):
        return [box_mesh(half_size, transform)]
    pieces = []
    work_low, work_high = low.copy(), high.copy()
    for axis in range(3):
        for lower in (True, False):
            piece_low, piece_high = work_low.copy(), work_high.copy()
            if lower:
                piece_high[axis] = overlap_low[axis]
                work_low[axis] = overlap_low[axis]
            else:
                piece_low[axis] = overlap_high[axis]
                work_high[axis] = overlap_high[axis]
            if np.all(piece_high - piece_low > 1e-6):
                pieces.append(
                    trimesh.creation.box(
                        extents=piece_high - piece_low,
                        transform=trimesh.transformations.translation_matrix(
                            (piece_low + piece_high) / 2
                        ),
                    )
                )
    return pieces


def primitive_mesh(geom):
    kind = geom.get("type")
    size = vector(geom.get("size"), "")
    if kind == "box":
        return trimesh.creation.box(extents=2 * size)
    if kind == "sphere":
        return trimesh.creation.icosphere(subdivisions=2, radius=size[0])
    if kind == "cylinder":
        return trimesh.creation.cylinder(radius=size[0], height=2 * size[1], sections=24)
    raise ValueError(f"Unsupported C1000 collision primitive: {kind}")


def write_collision_meshes(
    asset_dir, source_assets, source_model, xml_root, body_transforms, link_frames
):
    collision_dir = asset_dir / "collision"
    collision_dir.mkdir(exist_ok=True)
    links = {name: xml_root.find(f".//body[@name='{name}']") for name in body_transforms}
    references = {
        name: [] for name in ("body", "lid", "lid_lever", "pressure_knob", "reaction_block")
    }
    cavity_center = np.mean(source_model["body_bounds"]["reaction-block"], axis=0)
    for geom in links["body"].findall("geom"):
        if geom.get("class") != "collision" or geom.get("type") != "box":
            continue
        record = next(
            item
            for item in source_model["collisions"]
            if item["group"] == "body"
            and item["kind"] == "box"
            and np.allclose(item["size"], vector(geom.get("size"), ""), rtol=0, atol=1e-8)
            and np.allclose(item["matrix"], body_transforms["body"] @ parse_geom_pose(geom), atol=1e-6)
        )
        meshes = clipped_body_boxes(record, cavity_center)
        for mesh in meshes:
            filename = f"body_{len(references['body']):02d}.stl"
            mesh.export(collision_dir / filename)
            references["body"].append(filename)

    for geom in links["body"].findall("geom"):
        if geom.get("class") != "collision" or geom.get("mesh") is None:
            continue
        mesh = trimesh.load(
            source_assets / f"{geom.get('mesh')}.obj", force="mesh", process=False
        )
        mesh.apply_transform(body_transforms["body"] @ parse_geom_pose(geom))
        filename = f"body_{len(references['body']):02d}.stl"
        mesh.export(collision_dir / filename)
        references["body"].append(filename)

    for source_name, link_name in (("lid", "lid"), ("lid-lever", "lid_lever"), ("lid-force-knob", "pressure_knob")):
        body = links[source_name]
        source_to_link = np.linalg.inv(link_frames[link_name]) @ body_transforms[source_name]
        for geom in body.findall("geom"):
            if geom.get("class") != "collision" or geom.get("type") == "mesh":
                continue
            mesh = primitive_mesh(geom)
            mesh.apply_transform(source_to_link @ parse_geom_pose(geom))
            filename = f"{link_name}_{len(references[link_name]):02d}.stl"
            mesh.export(collision_dir / filename)
            references[link_name].append(filename)
    reaction_mesh = trimesh.load(
        source_assets / "reaction-block-inertia.obj", force="mesh", process=False
    )
    filename = "reaction_block_00.stl"
    reaction_mesh.export(collision_dir / filename)
    references["reaction_block"].append(filename)
    return references


def mesh_mass_properties(path, transform, mass):
    mesh = trimesh.load(path, force="mesh", process=False)
    mesh.apply_transform(transform)
    if not mesh.is_watertight or mesh.volume <= 0:
        raise ValueError(f"Inertia source must be a watertight positive-volume mesh: {path}")
    volume = float(mesh.volume)
    center = np.asarray(mesh.center_mass, dtype=float)
    inertia = np.asarray(mesh.moment_inertia, dtype=float) * (mass / volume)
    eigenvalues = np.linalg.eigvalsh(inertia)
    if not np.all(np.isfinite(inertia)) or np.min(eigenvalues) <= 0:
        raise ValueError(f"Invalid inertia tensor for {path}")
    return {
        "volume_m3": volume,
        "mass_kg": float(mass),
        "center_of_mass_m": center.tolist(),
        "inertia_kg_m2": inertia.tolist(),
    }


def origin_text(transform):
    rotation = transform[:3, :3]
    pitch = math.asin(float(np.clip(-rotation[2, 0], -1, 1)))
    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = math.atan2(-rotation[1, 2], rotation[1, 1])
        yaw = 0.0
    xyz = " ".join(f"{value:.10g}" for value in transform[:3, 3])
    rpy = " ".join(f"{value:.10g}" for value in (roll, pitch, yaw))
    return f'<origin xyz="{xyz}" rpy="{rpy}"/>'


def inertial_xml(properties):
    x, y, z = properties["center_of_mass_m"]
    ixx, ixy, ixz = properties["inertia_kg_m2"][0]
    _, iyy, iyz = properties["inertia_kg_m2"][1]
    _, _, izz = properties["inertia_kg_m2"][2]
    return (
        "<inertial>"
        f'<origin xyz="{x:.10g} {y:.10g} {z:.10g}" rpy="0 0 0"/>'
        f'<mass value="{properties["mass_kg"]:.10g}"/>'
        f'<inertia ixx="{ixx:.10g}" ixy="{ixy:.10g}" ixz="{ixz:.10g}" '
        f'iyy="{iyy:.10g}" iyz="{iyz:.10g}" izz="{izz:.10g}"/>'
        "</inertial>"
    )


def mesh_visual(filename, name):
    return (
        f'<visual name="{name}"><geometry><mesh filename="{filename}"/></geometry>'
        "<material name=\"source_visual\"/></visual>"
    )


def collision_xml(files):
    return "".join(
        f'<collision name="collision_{index}"><geometry><mesh filename="collision/{filename}"/>'
        "</geometry></collision>"
        for index, filename in enumerate(files)
    )


def write_urdf(asset_dir, source_model, inertials, collision_refs, frames, lever_axis, knob_axis):
    links = {
        "body": ("body.glb", collision_refs["body"]),
        "lid": ("lid.glb", collision_refs["lid"]),
        "lid_lever": ("lid-lever.glb", collision_refs["lid_lever"]),
        "pressure_knob": ("knob.glb", collision_refs["pressure_knob"]),
        "reaction_block": ("reaction-block.glb", collision_refs["reaction_block"]),
    }
    sections = ['<?xml version="1.0"?>', '<robot name="thermal_cycler_biorad_c1000">']
    for name, (visual, collisions) in links.items():
        sections.append(f'<link name="{name}">')
        sections.append(inertial_xml(inertials[name]))
        sections.append(mesh_visual(visual, name))
        sections.append(collision_xml(collisions))
        sections.append("</link>")
    sections.extend(
        [
            '<joint name="lid_hinge" type="revolute"><parent link="body"/><child link="lid"/>',
            f'{origin_text(frames["lid"])}<axis xyz="1 0 0"/>'
            '<limit lower="-1.9" upper="0" effort="1000" velocity="3"/>'
            '<dynamics damping="0.6" friction="1"/></joint>',
            '<joint name="lid_lever" type="revolute"><parent link="lid"/><child link="lid_lever"/>',
            f'{origin_text(np.linalg.inv(frames["lid"]) @ frames["lid_lever"])}'
            f'<axis xyz="{lever_axis[0]:.10g} {lever_axis[1]:.10g} {lever_axis[2]:.10g}"/>'
            '<limit lower="-0.94" upper="0" effort="10" velocity="3"/>'
            '<dynamics damping="0.03" friction="0.0005"/></joint>',
            '<joint name="pressure_knob" type="revolute"><parent link="lid"/><child link="pressure_knob"/>',
            f'{origin_text(np.linalg.inv(frames["lid"]) @ frames["pressure_knob"])}'
            f'<axis xyz="{knob_axis[0]:.10g} {knob_axis[1]:.10g} {knob_axis[2]:.10g}"/>'
            '<limit lower="0" upper="60" effort="10" velocity="3"/>'
            '<dynamics damping="0.001" friction="0.01"/></joint>',
            '<joint name="reaction_block_fixed" type="fixed"><parent link="body"/>'
            f'<child link="reaction_block"/>{origin_text(frames["reaction_block"])}</joint>',
            "</robot>",
        ]
    )
    path = asset_dir / "c1000.urdf"
    path.write_text("\n".join(sections) + "\n")
    return path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--source-root",
        type=Path,
        default=Path("/mnt/Project/EIWorkspace/AutoBio/autobio"),
        help="AutoBio checkout containing model/ and assets/",
    )
    args = parser.parse_args()
    source_root = args.source_root.resolve()
    source_xml_path = source_root / MODEL_XML
    source_assets = source_root / "assets/instrument/thermal_cycler_biorad_c1000"
    if not source_xml_path.is_file() or not source_assets.is_dir():
        raise FileNotFoundError(f"AutoBio C1000 sources not found under {source_root}")

    source_model_path = ASSET_DIR / "model.json"
    source_model = json.loads(source_model_path.read_text())
    xml_tree = ET.parse(source_xml_path)
    xml_root = xml_tree.getroot()
    source_bodies = {
        name: xml_root.find(f".//body[@name='{name}']")
        for name in ("body", "lid", "lid-lever", "lid-force-knob", "reaction-block")
    }
    body_transforms = {
        "body": source_body_transform(source_bodies["body"], "body", source_model),
        "lid": source_body_transform(source_bodies["lid"], "lid", source_model),
        "lid-lever": source_body_transform(source_bodies["lid-lever"], "lid", source_model),
        "lid-force-knob": source_body_transform(
            source_bodies["lid-force-knob"], "knob", source_model
        ),
    }

    hinge = np.eye(4)
    hinge[:3, 3] = source_model["hinge"]["pivot"]
    lever_joint_geom = source_bodies["lid-lever"].find("joint")
    knob_joint_geom = source_bodies["lid-force-knob"].find("joint")
    lever_joint = body_transforms["lid-lever"].copy()
    lever_joint[:3, 3] += body_transforms["lid-lever"][:3, :3] @ vector(
        lever_joint_geom.get("pos"), "0 0 0"
    )
    knob_joint = body_transforms["lid-force-knob"].copy()
    knob_joint[:3, 3] += body_transforms["lid-force-knob"][:3, :3] @ vector(
        knob_joint_geom.get("pos"), "0 0 0"
    )

    source_materials = {
        material.get("name"): vector(material.get("rgba"), "1 1 1 1")
        for material in xml_root.findall("./asset/material")
    }
    source_textures = {
        texture.get("name"): source_assets / Path(texture.get("file")).name
        for texture in xml_root.findall("./asset/texture")
    }
    material_textures = {
        material.get("name"): source_textures[material.get("texture")]
        for material in xml_root.findall("./asset/material")
        if material.get("texture") in source_textures
    }
    reaction_source = trimesh.load(
        source_assets / "reaction-block-visual-0.obj", force="mesh", process=False
    )
    reaction_body = source_bodies["reaction-block"]
    reaction_frame = body_transforms["body"] @ pose_matrix(
        vector(reaction_body.get("pos"), "0 0 0"),
        vector(reaction_body.get("quat"), "1 0 0 0"),
    )
    frames = {
        "lid": hinge,
        "lid_lever": lever_joint,
        "pressure_knob": knob_joint,
        "reaction_block": reaction_frame,
    }

    body_visuals = source_visual_group(
        source_assets,
        source_bodies["body"],
        body_transforms["body"],
        np.eye(4),
        source_materials,
        material_textures,
    )
    trimesh.Scene(body_visuals).export(ASSET_DIR / "body.glb")
    for body_name, body_frame, filename in (
        ("lid", body_transforms["lid"], "lid.glb"),
        ("lid-lever", body_transforms["lid-lever"], "lid-lever.glb"),
        ("lid-force-knob", body_transforms["lid-force-knob"], "knob.glb"),
    ):
        link_name = "lid" if body_name == "lid" else "lid_lever" if body_name == "lid-lever" else "pressure_knob"
        meshes = source_visual_group(
            source_assets,
            source_bodies[body_name],
            body_frame,
            frames[link_name],
            source_materials,
            material_textures,
        )
        trimesh.Scene(meshes).export(ASSET_DIR / filename)
    reaction_visual = reaction_source.copy()
    reaction_visual.apply_transform(np.linalg.inv(reaction_frame) @ frames["reaction_block"])
    reaction_visual.visual.material = trimesh.visual.material.PBRMaterial(
        baseColorFactor=[127, 127, 127, 255]
    )
    trimesh.Scene({"reaction-block-visual-0": reaction_visual}).export(
        ASSET_DIR / "reaction-block.glb"
    )

    collision_refs = write_collision_meshes(
        ASSET_DIR, source_assets, source_model, xml_root, body_transforms, frames
    )

    inertia_transforms = {
        "body": body_transforms["body"],
        "lid": np.linalg.inv(hinge) @ body_transforms["lid"],
        "lid_lever": np.linalg.inv(lever_joint) @ body_transforms["lid-lever"],
        "pressure_knob": np.linalg.inv(knob_joint) @ body_transforms["lid-force-knob"],
        "reaction_block": np.eye(4),
    }
    inertia_sources = {
        "body": "body-inertia.obj",
        "lid": "lid-inertia.obj",
        "lid_lever": "lid-lever-inertia.obj",
        "pressure_knob": "lid-force-knob-inertia.obj",
        "reaction_block": "reaction-block-inertia.obj",
    }
    raw_volumes = {}
    for link, filename in inertia_sources.items():
        mesh = trimesh.load(source_assets / filename, force="mesh", process=False)
        raw_volumes[link] = float(mesh.volume)
    effective_density = TARGET_MASS_KG / sum(raw_volumes.values())
    inertials = {
        link: mesh_mass_properties(
            source_assets / filename,
            inertia_transforms[link],
            effective_density * raw_volumes[link],
        )
        for link, filename in inertia_sources.items()
    }
    physics = {
        "source_model": f"AutoBio/{MODEL_XML}",
        "source_model_sha256": source_model["source_hashes"][MODEL_XML],
        "mass_basis": "21 kg nominal instrument mass, allocated by source inertia mesh volume",
        "source_mesh_density_kg_m3": 1000,
        "effective_uniform_density_kg_m3": effective_density,
        "total_mass_kg": sum(item["mass_kg"] for item in inertials.values()),
        "links": inertials,
        "joint_origins_model_frame": {
            name: frames[name].tolist() for name in ("lid", "lid_lever", "pressure_knob", "reaction_block")
        },
        "collision_meshes": collision_refs,
        "known_approximations": [
            "Mass is allocated by inertia mesh volume from the 21 kg nominal total.",
            "The lid lock and detent logic are implemented in the Sci-Sim runtime adapter.",
            "Collision boxes are exported as independent convex STL pieces.",
        ],
    }
    (ASSET_DIR / "c1000_physics.json").write_text(json.dumps(physics, indent=2) + "\n")

    lever_joint_source = source_bodies["lid-lever"].find("joint")
    knob_joint_source = source_bodies["lid-force-knob"].find("joint")
    lever_axis = vector(lever_joint_source.get("axis"), "-1 0 0")
    knob_axis = vector(knob_joint_source.get("axis"), "0 -1 0")
    write_urdf(ASSET_DIR, source_model, inertials, collision_refs, frames, lever_axis, knob_axis)

    source_model["articulation"] = {
        "urdf": "c1000.urdf",
        "physics": "c1000_physics.json",
        "visual_links": {
            "body": "body.glb",
            "lid": "lid.glb",
            "lid-lever": "lid-lever.glb",
            "lid-force-knob": "knob.glb",
            "reaction-block": "reaction-block.glb",
        },
        "collision_directory": "collision/",
    }
    source_model_path.write_text(json.dumps(source_model, indent=2) + "\n")
    print(
        f"Built C1000 assets at {ASSET_DIR} with {physics['total_mass_kg']:.6f} kg "
        f"and effective density {effective_density:.3f} kg/m^3"
    )


if __name__ == "__main__":
    main()
