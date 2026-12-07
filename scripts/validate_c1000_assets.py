"""Validate the rebuilt C1000 visual, collision, and inertial assets."""

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh


ASSET_DIR = (
    Path(__file__).resolve().parents[1]
    / "src/sci_sim/resources/bundled_assets/instruments/thermal_cycler_biorad_c1000"
)


def validate_runtime_alignment():
    """Check imported visual/collision frames in the actual instrument builder."""
    import gymnasium as gym
    import sapien

    from sci_sim import env as _registered  # noqa: F401
    from sci_sim.config import LabConfig, TASK_IDS, instrument_asset_root

    folder = instrument_asset_root() / ASSET_DIR.name
    physics = json.loads((folder / "c1000_physics.json").read_text())
    parts = {
        "body": ("instrument_body", "body.glb"),
        "lid": ("lid", "lid.glb"),
        "lid_lever": ("lid_lever", "lid-lever.glb"),
        "pressure_knob": ("knob", "knob.glb"),
        "reaction_block": ("reaction_block", "reaction-block.glb"),
    }
    env = gym.make(
        TASK_IDS["thermal_cycler"],
        lab_config=LabConfig(width=80, height=60, randomize=False).to_dict(),
        obs_mode="state",
    )
    try:
        station = env.unwrapped.station
        links = station.machine.links_map
        for name, (suffix, filename) in parts.items():
            body = links[station.prefix + suffix]._bodies[0]
            render = body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
            visuals = [
                shape for shape in render.render_shapes
                if getattr(shape, "filename", "") == str(folder / filename)
            ]
            if len(visuals) != 1:
                raise ValueError(f"Expected one runtime visual for {name}")
            visual = visuals[0]
            if not np.allclose(visual.local_pose.to_transformation_matrix(), np.eye(4), atol=1e-6):
                raise ValueError(f"Runtime {name} visual applies an extra link-frame transform")
            vertices = np.vstack([part.vertices for part in visual.parts]) * visual.scale
            expected = trimesh.load(folder / filename, force="scene").bounds
            if not np.allclose([vertices.min(0), vertices.max(0)], expected, atol=1e-5):
                raise ValueError(f"Runtime {name} visual changed mesh coordinates or scale")

            # The reaction block intentionally uses the body's insertion proxies.
            if name == "reaction_block":
                continue
            filenames = physics["collision_meshes"][name]
            if len(body.collision_shapes) < len(filenames):
                raise ValueError(f"Runtime {name} is missing collision meshes")
            for index, filename in enumerate(filenames):
                shape = body.collision_shapes[index]
                if not np.allclose(shape.local_pose.to_transformation_matrix(), np.eye(4), atol=1e-6):
                    raise ValueError(f"Runtime collision {filename} applies an extra link-frame transform")
                mesh = trimesh.load(folder / "collision" / filename, force="mesh")
                vertices = np.asarray(shape.vertices) * shape.scale
                if not np.allclose([vertices.min(0), vertices.max(0)], mesh.bounds, atol=1e-5):
                    raise ValueError(f"Runtime collision {filename} changed link-frame coordinates")
        print(f"C1000 runtime alignment valid: {len(parts)} visual link frames, imported STL coordinates")
    finally:
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", action="store_true", help="Also check SAPIEN/ManiSkill imports")
    args = parser.parse_args()
    urdf = ET.parse(ASSET_DIR / "c1000.urdf").getroot()
    link_names = {link.get("name") for link in urdf.findall("link")}
    for link in urdf.findall("link"):
        if link.find("visual") is None or link.find("collision") is None:
            raise ValueError(f"URDF link {link.get('name')} lacks a visual or collision")
    for joint in urdf.findall("joint"):
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        if parent not in link_names or child not in link_names:
            raise ValueError(f"URDF joint {joint.get('name')} references a missing link")
    for mesh in urdf.findall(".//mesh"):
        path = (ASSET_DIR / mesh.get("filename")).resolve()
        if not path.is_relative_to(ASSET_DIR.resolve()) or not path.is_file():
            raise ValueError(f"Missing or out-of-directory URDF mesh: {mesh.get('filename')}")

    visual_files = (
        "body.glb",
        "lid.glb",
        "lid-lever.glb",
        "knob.glb",
        "reaction-block.glb",
    )
    for filename in visual_files:
        visual = trimesh.load(ASSET_DIR / filename, force="scene")
        bounds = np.asarray(visual.bounds)
        if not visual.geometry or not np.all(np.isfinite(bounds)) or np.any(bounds[1] <= bounds[0]):
            raise ValueError(f"Invalid visual geometry or dimensions in {filename}")

    body_scene = trimesh.load(ASSET_DIR / "body.glb", force="scene")
    textured = any(
        getattr(geometry.visual, "uv", None) is not None
        and getattr(getattr(geometry.visual, "material", None), "baseColorTexture", None)
        is not None
        for geometry in body_scene.geometry.values()
    )
    if not textured:
        raise ValueError("C1000 body GLB has no textured UV-mapped geometry")

    collision_meshes = list((ASSET_DIR / "collision").glob("*.stl"))
    if not collision_meshes:
        raise ValueError("No collision STL files were generated")
    open_meshes = [
        mesh_path.name
        for mesh_path in collision_meshes
        if not trimesh.load(mesh_path, force="mesh", process=True).is_watertight
    ]
    if open_meshes:
        raise ValueError(f"Non-watertight collision STL files: {open_meshes}")

    physics = json.loads((ASSET_DIR / "c1000_physics.json").read_text())
    total_mass = sum(link["mass_kg"] for link in physics["links"].values())
    if not math.isclose(total_mass, 21.0, rel_tol=0, abs_tol=1e-8):
        raise ValueError(f"C1000 link masses sum to {total_mass} kg, expected 21 kg")
    for name, link in physics["links"].items():
        inertia = np.asarray(link["inertia_kg_m2"], dtype=float)
        if not np.all(np.isfinite(inertia)) or np.min(np.linalg.eigvalsh(inertia)) <= 0:
            raise ValueError(f"Invalid inertia tensor for link {name}")

    print(
        f"C1000 assets valid: {len(link_names)} links, {len(collision_meshes)} collision "
        f"STLs, {total_mass:.3f} kg total, textured body GLB"
    )
    if args.runtime:
        validate_runtime_alignment()


if __name__ == "__main__":
    main()
