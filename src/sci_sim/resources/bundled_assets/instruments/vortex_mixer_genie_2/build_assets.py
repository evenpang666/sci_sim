"""Rebuild Vortex-Genie 2 assets from AutoBio's split MJCF/OBJ/PNG sources."""

import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from scipy.spatial.transform import Rotation

ASSET_DIR = Path(__file__).resolve().parent
SOURCE_XML = Path("model/instrument/vortex_mixer_genie_2.xml")
SOURCE_ASSETS = Path("assets/instrument/vortex_mixer_genie_2")


def numbers(text, default="0 0 0"):
    return np.fromstring(text or default, sep=" ")


def pose(element):
    matrix = np.eye(4)
    matrix[:3, 3] = numbers(element.get("pos"))
    quaternion = numbers(element.get("quat"), "1 0 0 0")
    matrix[:3, :3] = Rotation.from_quat(quaternion[[1, 2, 3, 0]]).as_matrix()
    return matrix


def origin(parent, matrix):
    ET.SubElement(
        parent,
        "origin",
        xyz=" ".join(f"{x:.12g}" for x in matrix[:3, 3]),
        rpy=" ".join(f"{x:.12g}" for x in Rotation.from_matrix(matrix[:3, :3]).as_euler("xyz")),
    )


def build(source_root):
    source = ET.parse(source_root / SOURCE_XML).getroot()
    files = {
        x.get("name"): source_root / "assets" / x.get("file") for x in source.findall("asset/mesh")
    }
    materials = {x.get("name"): x for x in source.findall("asset/material")}
    textures = {
        x.get("name"): source_root / "assets" / x.get("file")
        for x in source.findall("asset/texture")
    }
    bodies = {x.get("name"): x for x in source.findall(".//body")}
    source_frames = {"body": pose(bodies["body"])}
    for name in ("platform", "switch", "knob"):
        source_frames[name] = source_frames["body"] @ pose(bodies[name])
    platform_frame = bodies["platform"].find("frame")
    source_frames["platform"] = source_frames["platform"] @ pose(platform_frame)
    geometry_nodes = dict(bodies, platform=platform_frame)

    # Match the original import's centered XY footprint and floor at Z=0.
    all_bounds = []
    for name, node in geometry_nodes.items():
        for geom in node.findall("geom[@class='visual']"):
            mesh = trimesh.load(files[geom.get("mesh")], force="mesh", process=False)
            mesh.apply_transform(source_frames[name] @ pose(geom))
            all_bounds.append(mesh.bounds)
    bounds = np.array(all_bounds)
    low, high = bounds[:, 0].min(axis=0), bounds[:, 1].max(axis=0)
    normalization = np.eye(4)
    normalization[:3, 3] = np.r_[-(low[:2] + high[:2]) / 2, -low[2]]
    model_frames = {name: normalization @ frame for name, frame in source_frames.items()}
    joints = {name: bodies[name].find("joint") for name in ("switch", "knob")}
    joints["platform"] = platform_frame.find("joint")
    frames = {"body": np.eye(4)}
    for name, joint in joints.items():
        frame = model_frames[name].copy()
        frame[:3, 3] += frame[:3, :3] @ numbers(joint.get("pos"))
        frames[name] = frame
    pivot = bodies["platform"].find("joint")
    frames["eccentric"] = normalization @ pose(bodies["body"]) @ pose(bodies["platform"])
    frames["eccentric"][:3, 3] += numbers(pivot.get("pos"))

    robot = ET.Element("robot", name="vortex_mixer_genie_2")
    physics = {
        "source_density_kg_m3": 1000,
        "links": {},
        "collision_meshes": {},
        "source_to_model": normalization.tolist(),
        "assumptions": [
            "Masses use AutoBio inertia meshes at its specified density of 1000 kg/m^3; no measured total mass is available.",
            "A 0.1 percent share of platform mass/inertia is assigned to the otherwise massless eccentric carrier required by URDF.",
            "SAPIEN approximates source detents with position drives and the source motor with a velocity drive. Source joint armatures are not transferred. Contact friction is an engineering setting: static 0.8, dynamic 0.6, restitution 0.",
            "Each source primitive has an individual STL inspection export. URDF retains exact primitive shapes to avoid sealing gaps with a convex hull.",
        ],
    }
    collision_dir = ASSET_DIR / "collision"
    collision_dir.mkdir(exist_ok=True)
    hashes = {str(SOURCE_XML): hashlib.sha256((source_root / SOURCE_XML).read_bytes()).hexdigest()}
    for path in sorted((source_root / SOURCE_ASSETS).iterdir()):
        if path.is_file():
            hashes[str(path.relative_to(source_root))] = hashlib.sha256(
                path.read_bytes()
            ).hexdigest()
    visual_bounds = {}
    for name, node in geometry_nodes.items():
        link = ET.SubElement(robot, "link", name=name)
        local = np.linalg.inv(frames[name]) @ model_frames[name]
        visuals = {}
        for geom in node.findall("geom[@class='visual']"):
            mesh_name = geom.get("mesh")
            mesh = trimesh.load(files[mesh_name], force="mesh", process=False)
            mesh.apply_transform(local @ pose(geom))
            material = materials[geom.get("material")]
            kwargs = {
                "baseColorFactor": numbers(material.get("rgba"), "1 1 1 1"),
                "metallicFactor": float(material.get("metallic", 0)),
                "roughnessFactor": float(material.get("roughness", 1)),
            }
            if material.get("texture"):
                kwargs["baseColorTexture"] = Image.open(textures[material.get("texture")]).copy()
            mesh.visual = trimesh.visual.TextureVisuals(
                uv=getattr(mesh.visual, "uv", None),
                material=trimesh.visual.material.PBRMaterial(**kwargs),
            )
            visuals[mesh_name] = mesh
        scene = trimesh.Scene(visuals)
        scene.export(ASSET_DIR / f"{name}.glb")
        model_scene = scene.copy()
        model_scene.apply_transform(frames[name])
        visual_bounds[name] = model_scene.bounds.tolist()
        visual = ET.SubElement(link, "visual")
        ET.SubElement(ET.SubElement(visual, "geometry"), "mesh", filename=f"{name}.glb")

        inertia_geom = node.find("geom[@class='inertia']")
        mesh = trimesh.load(files[inertia_geom.get("mesh")], force="mesh", process=False)
        mesh.apply_transform(local @ pose(inertia_geom))
        if not mesh.is_watertight or mesh.volume <= 0:
            raise ValueError(f"Invalid source inertia mesh for {name}")
        density = float(inertia_geom.get("density", 1000))
        physics["links"][name] = {
            "volume_m3": float(mesh.volume),
            "mass_kg": float(mesh.volume * density),
            "center_of_mass_m": mesh.center_mass.tolist(),
            "inertia_kg_m2": (mesh.moment_inertia * density).tolist(),
        }
        collision_meshes = []
        for index, geom in enumerate(node.findall("geom[@class='collision']")):
            collision = ET.SubElement(link, "collision")
            transform = local @ pose(geom)
            geometry = ET.SubElement(collision, "geometry")
            size = numbers(geom.get("size"), "")
            kind = geom.get("type", "mesh")
            if kind == "mesh":
                mesh = trimesh.load(files[geom.get("mesh")], force="mesh", process=False)
                mesh.apply_transform(transform)
                filename = f"collision/{name}_{index:02d}.stl"
                ET.SubElement(geometry, "mesh", filename=filename)
            else:
                origin(collision, transform)
                if kind == "sphere":
                    ET.SubElement(geometry, "sphere", radius=str(size[0]))
                    mesh = trimesh.creation.icosphere(subdivisions=1, radius=size[0])
                elif kind == "cylinder":
                    ET.SubElement(
                        geometry, "cylinder", radius=str(size[0]), length=str(2 * size[1])
                    )
                    mesh = trimesh.creation.cylinder(
                        radius=size[0], height=2 * size[1], sections=32
                    )
                else:
                    raise ValueError(f"Unsupported source collision {kind}")
                mesh.apply_transform(transform)
                filename = f"collision/{name}_{index:02d}.stl"
            mesh.export(ASSET_DIR / filename)
            collision_meshes.append(filename)
        physics["collision_meshes"][name] = collision_meshes

    # The eccentric carrier and platform share the source platform mass.
    props = physics["links"]["platform"]
    carrier_transform = np.linalg.inv(frames["eccentric"]) @ frames["platform"]
    physics["links"]["eccentric"] = {
        "mass_kg": props["mass_kg"] * 0.001,
        "center_of_mass_m": trimesh.transform_points(
            [props["center_of_mass_m"]], carrier_transform
        )[0].tolist(),
        "inertia_kg_m2": (np.array(props["inertia_kg_m2"]) * 0.001).tolist(),
    }
    props["mass_kg"] *= 0.999
    props["inertia_kg_m2"] = (np.array(props["inertia_kg_m2"]) * 0.999).tolist()
    ET.SubElement(robot, "link", name="eccentric")
    for link in robot.findall("link"):
        props = physics["links"][link.get("name")]
        tensor = np.array(props["inertia_kg_m2"])
        eigenvalues = np.linalg.eigvalsh(tensor)
        if eigenvalues.min() <= 0 or 2 * eigenvalues.max() > eigenvalues.sum() + 1e-12:
            raise ValueError(f"Invalid inertia tensor for {link.get('name')}")
        inertial = ET.SubElement(link, "inertial")
        transform = np.eye(4)
        transform[:3, 3] = props["center_of_mass_m"]
        origin(inertial, transform)
        ET.SubElement(inertial, "mass", value=str(props["mass_kg"]))
        ET.SubElement(
            inertial,
            "inertia",
            **{
                f"i{a}{b}": str(tensor[i, j])
                for i, a in enumerate("xyz")
                for j, b in enumerate("xyz")
                if j >= i
            },
        )
    for name, parent, child, definition in (
        ("platform_pivot", "body", "eccentric", pivot),
        ("platform_orbit", "eccentric", "platform", joints["platform"]),
        ("switch", "body", "switch", joints["switch"]),
        ("knob", "body", "knob", joints["knob"]),
    ):
        limits = numbers(definition.get("range"), "")
        joint = ET.SubElement(
            robot, "joint", name=name, type="revolute" if len(limits) else "continuous"
        )
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        origin(joint, np.linalg.inv(frames[parent]) @ frames[child])
        ET.SubElement(joint, "axis", xyz=definition.get("axis"))
        ET.SubElement(
            joint,
            "limit",
            effort="10",
            velocity="400",
            **({"lower": str(limits[0]), "upper": str(limits[1])} if len(limits) else {}),
        )
        ET.SubElement(joint, "dynamics", damping=definition.get("damping", "0.01"), friction="0")
        if name == "platform_orbit":
            ET.SubElement(joint, "mimic", joint="platform_pivot", multiplier="-1", offset="0")
    ET.indent(robot)
    ET.ElementTree(robot).write(ASSET_DIR / "vortex.urdf", encoding="utf-8", xml_declaration=True)
    physics["total_mass_kg"] = sum(x["mass_kg"] for x in physics["links"].values())
    (ASSET_DIR / "physics.json").write_text(json.dumps(physics, indent=2) + "\n")
    old = json.loads((ASSET_DIR / "model.json").read_text())
    old.update(
        source_hashes=hashes,
        physics="physics.json",
        urdf="vortex.urdf",
        body_bounds=visual_bounds,
        size_xyz_m=(high - low).tolist(),
        articulation_frames={k: v.tolist() for k, v in frames.items()},
        source="AutoBio local source reconstruction",
        license="No instrument redistribution license found in the local AutoBio checkout.",
        runtime={
            "mode": "touch",
            "switch_angle": -0.4,
            "knob_angle": 0.46,
            "speed_rpm": 600,
            "eccentricity_m": 0.002,
            "note": "Touch mode and first nonzero speed preset keep the existing demo contact workflow.",
        },
    )
    site = platform_frame.find("site")
    old["sites"]["platform-function"] = (
        model_frames["platform"] @ np.r_[numbers(site.get("pos")), 1]
    )[:3].tolist()
    (ASSET_DIR / "model.json").write_text(json.dumps(old, indent=2) + "\n")
    manifest_path = ASSET_DIR.parent / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["models"]["mix_transfer"] = old
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"Built {ASSET_DIR}, source-density total mass {physics['total_mass_kg']:.6f} kg")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, required=True, help="AutoBio/autobio directory")
    build(parser.parse_args().source_root)
