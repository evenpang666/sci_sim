"""Validate the PSD-UV4 asset and, optionally, its actual task-station integration.

Example: PYTHONPATH=src uv run --no-project --python .venv/bin/python python \
    scripts/validate_novascan_asset.py --physics --render \
    --output .agents/validation/novascan_psd_uv4
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

DEFAULT_ASSET = (
    Path(__file__).resolve().parents[1]
    / "src/sci_sim/resources/bundled_assets/instruments/novascan_psd_uv4"
)


def glb_document(path):
    raw = path.read_bytes()
    magic, version, length = struct.unpack_from("<4sII", raw)
    assert magic == b"glTF" and version == 2 and length == len(raw), path
    json_length, chunk = struct.unpack_from("<I4s", raw, 12)
    assert chunk == b"JSON", path
    document = json.loads(raw[20 : 20 + json_length])
    assert all("uri" not in b for b in document.get("buffers", [])), path
    assert all("bufferView" in i and "uri" not in i for i in document.get("images", [])), path

    def check_texcoords(value):
        if isinstance(value, dict):
            for key, item in value.items():
                if key == "texCoord":
                    assert isinstance(item, int) and item >= 0, (path, value)
                check_texcoords(item)
        elif isinstance(value, list):
            for item in value:
                check_texcoords(item)

    check_texcoords(document.get("materials", []))
    return document


def static_checks(asset):
    hashes = json.loads((asset / "asset_hashes.json").read_text())["files"]
    for filename, digest in hashes.items():
        path = (asset / filename).resolve()
        assert path.is_relative_to(asset.resolve()) and path.is_file(), filename
        assert hashlib.sha256(path.read_bytes()).hexdigest() == digest, filename
    document = glb_document(asset / "model.glb")
    assert document.get("animations"), "Missing authored hood animation"
    main = trimesh.load(asset / "model.glb", force="scene")
    assert np.all(np.isfinite(main.bounds)) and np.all(main.extents > 0)
    manifest = json.loads((asset / "geometry_manifest.json").read_text())
    np.testing.assert_allclose(
        main.bounds, manifest["dimensions"]["closed_visual_bounds_m"], atol=1e-7
    )
    root = ET.parse(asset / "model.urdf").getroot()
    names = {link.get("name") for link in root.findall("link")}
    assert len(names) == 6 and names == {
        "base_link",
        "hood",
        "stage",
        "start_stop",
        "timer",
        "power_rocker",
    }
    for link in root.findall("link"):
        assert link.find("visual") is not None and link.find("collision") is not None
        inertial = link.find("inertial")
        assert float(inertial.find("mass").get("value")) > 0
        inertia = inertial.find("inertia")
        diagonal = np.array([float(inertia.get(n)) for n in ("ixx", "iyy", "izz")])
        assert np.all(diagonal > 0) and 2 * diagonal.max() <= diagonal.sum() + 1e-12
    for joint in root.findall("joint"):
        assert joint.find("parent").get("link") in names
        assert joint.find("child").get("link") in names
        if joint.get("type") != "fixed":
            limit = joint.find("limit")
            assert float(limit.get("upper")) > float(limit.get("lower"))
            assert np.isclose(
                np.linalg.norm(np.fromstring(joint.find("axis").get("xyz"), sep=" ")), 1
            )
    for mesh in root.findall(".//mesh"):
        path = (asset / mesh.get("filename")).resolve()
        assert path.is_relative_to(asset.resolve()) and path.is_file()
    assembled = []
    for part, origin in manifest["coordinates"]["part_frame_origins_m"].items():
        path = asset / "meshes" / f"{part}.glb"
        glb_document(path)
        component = trimesh.load(path, force="scene")
        assembled.extend(component.bounds + np.array(origin))
        for geometry in component.geometry.values():
            assert np.all(np.isfinite(geometry.vertices))
            assert len(geometry.faces) > 0 and np.all(geometry.area_faces > 1e-14), path
    assembled = np.array(assembled)
    np.testing.assert_allclose(
        [assembled.min(axis=0), assembled.max(axis=0)], main.bounds, atol=1e-6
    )
    collision = json.loads((asset / "collision_proxies.json").read_text())
    convex_count = 0
    for part in collision["parts"].values():
        for shape in part["primitives"]:
            if shape["shape"] == "convex_mesh":
                geometry = trimesh.load(asset / shape["mesh"], force="mesh")
                assert geometry.is_watertight and geometry.is_convex
                convex_count += 1
            elif shape["shape"] == "box":
                assert min(shape["size_m"]) > 0
            else:
                assert shape["radius_m"] > 0 and shape["length_m"] > 0
    assert convex_count == 3
    return {
        "status": "PASS",
        "hashed_files": len(hashes),
        "triangles": sum(len(g.faces) for g in main.geometry.values()),
        "glb_nodes": len(document["nodes"]),
        "embedded_images": len(document.get("images", [])),
        "animation_names": [a.get("name") for a in document["animations"]],
        "closed_size_m": main.extents.tolist(),
        "convex_profiles": convex_count,
        "split_part_reassembly": "Bounds match whole GLB within 1 micrometre",
    }


def physics_checks(asset, output, render=False):
    import sapien

    scene = sapien.Scene()
    scene.set_timestep(1 / 240)
    loader = scene.create_urdf_loader()
    loader.fix_root_link = True
    unit = loader.load(str(asset / "model.urdf"))
    assert unit is not None
    joints = unit.get_active_joints()
    assert [j.name for j in joints] == [
        "hood_hinge",
        "start_stop_press",
        "timer_press",
        "power_rocker_joint",
    ]
    for joint in joints:
        joint.set_drive_property(5000, 120)
    # The drive is a test fixture holding each pose, not an instrument motor model.
    links = {link.name: link for link in unit.get_links()}
    builder = scene.create_actor_builder()
    builder.add_box_collision(half_size=[0.0125, 0.0375, 0.0005], density=2500)
    builder.add_box_visual(half_size=[0.0125, 0.0375, 0.0005], material=[0.28, 0.70, 0.78, 1])
    builder.initial_pose = sapien.Pose([0, 0.020, 0.1695])
    slide = builder.build(name="validation_slide")
    slide_body = slide.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
    camera = None
    if render:
        scene.set_ambient_light([0.35, 0.35, 0.35])
        scene.add_directional_light([0.3, -0.5, -1], [2, 2, 2], shadow=True)
        scene.add_directional_light([-0.6, 0.5, -1], [0.8, 0.8, 0.8])
        camera = scene.add_camera("asset_review", 1100, 950, 0.65, 0.01, 10)
        position = np.array([0.62, -0.87, 0.62])
        forward = np.array([0, 0.06, 0.20]) - position
        forward /= np.linalg.norm(forward)
        left = np.cross([0, 0, 1], forward)
        left /= np.linalg.norm(left)
        up = np.cross(forward, left)
        matrix = np.eye(4)
        matrix[:3, :3] = np.column_stack([forward, left, up])
        matrix[:3, 3] = position
        camera.set_entity_pose(sapien.Pose(matrix))
    cases = []
    for label, angle in [("closed", 0), ("open", math.radians(100))]:
        target = np.array([angle, 0, 0, 0])
        unit.set_qpos(target)
        unit.set_qvel(np.zeros(4))
        for joint, value in zip(joints, target):
            joint.set_drive_target(float(value))
        slide.set_pose(sapien.Pose([0, 0.020, 0.1695]))
        slide_body.linear_velocity = [0, 0, 0]
        slide_body.angular_velocity = [0, 0, 0]
        for _ in range(240):
            scene.step()
        qpos = unit.get_qpos()
        assert np.all(np.isfinite(qpos))
        np.testing.assert_allclose(qpos, target, atol=0.005)
        expected_hood = sapien.Pose(
            [0, 0.140, 0.118], [math.cos(angle / 2), -math.sin(angle / 2), 0, 0]
        )
        actual = links["hood"].entity.pose
        np.testing.assert_allclose(actual.p, expected_hood.p, atol=1e-5)
        assert abs(np.dot(actual.q, expected_hood.q)) > 0.99999
        position = slide.pose.p
        assert np.linalg.norm(position[:2] - [0, 0.020]) < 0.001
        assert abs(position[2] - 0.1620) < 0.001, position
        contacts = []
        for contact in scene.get_contacts():
            pair = sorted(body.entity.name for body in contact.bodies)
            if "validation_slide" in pair:
                contacts.append(pair)
        assert any("stage" in pair for pair in contacts), contacts
        if camera:
            from PIL import Image

            scene.update_render()
            camera.take_picture()
            rgb = np.clip(camera.get_picture("Color")[..., :3] * 255, 0, 255).astype("uint8")
            assert rgb.std() > 5
            Image.fromarray(rgb).save(output / f"sapien_{label}.png")
        cases.append(
            {
                "pose": label,
                "qpos": qpos.tolist(),
                "slide_center_m": position.tolist(),
                "contacts": contacts,
            }
        )
    return {
        "status": "PASS",
        "sapien_version": sapien.__version__,
        "steps_per_pose": 240,
        "timestep_s": 1 / 240,
        "scope": "Fixed-root URDF import, drive-held hinge poses, link-frame alignment and gravity landing of one 25x75x1 mm slide. Not a robot trajectory or calibrated contact test.",
        "cases": cases,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset", type=Path, default=DEFAULT_ASSET)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--physics", action="store_true")
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--runtime", action="store_true", help="Check live station contacts")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    report = {"static": static_checks(args.asset)}
    if args.physics or args.render:
        report["physics"] = physics_checks(args.asset, args.output, args.render)
    if args.runtime:
        report["runtime"] = runtime_checks(args.asset)
    (args.output / "validation.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


def runtime_checks(asset):
    """Press real joints with a local kinematic probe; settle the actual task glass.

    Fixture setups may pose the hood/glass. No task flags, tolerances, or
    articulation states are set to pretend that a robot executed these actions.
    """
    from dataclasses import asdict

    import gymnasium as gym
    import sapien

    import sci_sim.env  # noqa: F401 -- environment registration
    from sci_sim.config import LabConfig
    from sci_sim.uv_ozone import (
        HANDLE,
        INTERACTION,
        OPEN_ANGLE,
        handle_pose,
        key_surface,
        uv_stage,
    )

    env = gym.make(
        "SciSim-SpinCoating-v0",
        lab_config=asdict(LabConfig(width=320, height=240)),
        obs_mode="state_dict",
        render_backend="none",
    )
    results = {}
    try:
        env.reset(seed=42)
        base = env.unwrapped
        station = base.station
        uv = station.chem["uv"]
        assert uv["folder"].resolve() == asset.resolve()
        assert station.asset_metadata["auxiliary_instrument"]["reconstruction"]["runtime_selected"]
        unit, links, index = uv["instrument"], uv["links"], uv["indices"]
        assert list(index) == INTERACTION["runtime_joint_order"]
        raw = base.scene.sub_scenes[0]
        builder = raw.create_actor_builder()
        builder.add_sphere_collision(radius=0.003)
        builder.initial_pose = sapien.Pose([0, 0, 3])
        probe = builder.build_kinematic(name="local_uv_probe")
        body = probe.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)

        def put(position):
            body.set_kinematic_target(sapien.Pose(position))

        def steps(count):
            for _ in range(count):
                base.scene.step()

        def position(key):
            return float(unit.get_qpos().reshape(-1)[index["uv_" + key]])

        def contact(link):
            return any(
                probe in [b.entity for b in c.bodies]
                and link._bodies[0].entity in [b.entity for b in c.bodies]
                for c in raw.get_contacts()
            )

        for key in ("time", "start"):
            point, normal = key_surface(station, key)
            samples, seen = [], False
            for distance in np.linspace(0.009, 0.0016, 100):
                put(point + normal * distance)
                steps(2)
                samples.append(-position(key))
                seen |= contact(links[key])
            put(point + normal * 0.02)
            steps(160)
            results[key] = {"stroke_m": max(samples), "released_m": -position(key), "contact": seen}
            assert max(samples) > 0.0007 and abs(position(key)) < 0.0001 and seen, results[key]
        pivot = (unit.pose.sp * sapien.Pose(INTERACTION["rocker_root_m"])).p
        for enabled in (True, False):
            height = INTERACTION["rocker_press_lever_z_m"] * (1 if enabled else -1)
            samples, seen = [], False
            for distance in np.linspace(0.014, -0.001, 140):
                put(pivot + [0, distance, height])
                steps(2)
                samples.append(position("master"))
                seen |= contact(links["master"])
                if position("master") > 0.14 if enabled else position("master") < -0.14:
                    break
            put(pivot + [0, 0.03, height])
            steps(150)
            angle = position("master")
            results[f"power_{enabled}"] = {"angle_rad": angle, "contact": seen}
            assert seen and (angle > 0.09 if enabled else angle < -0.09), results
            assert max(abs(x) for x in samples) < 0.21, samples
        put([0, 0, 3])
        positions = np.asarray(unit.get_qpos()).copy()
        positions[0, index["uv_hinge"]] = -OPEN_ANGLE
        unit.set_qpos(positions)
        unit.set_qvel(np.zeros_like(positions))
        glass, surface = station.objects["substrate"], uv_stage(station)
        glass.set_pose(surface * sapien.Pose([0, 0, 0.008]))
        glass.set_linear_velocity(np.zeros((1, 3)))
        glass.set_angular_velocity(np.zeros((1, 3)))
        for _ in range(30):
            env.step(base.hold_action())
        assert base.last_facts.uv_seated
        np.testing.assert_allclose(
            handle_pose(station, base.last_facts.uv_angle).p,
            (links["hood"].pose.sp * sapien.Pose(HANDLE)).p,
            atol=1e-5,
        )
        results["stage"] = {"uv_seated": True, "glass_bottom_m": glass.pose.sp.p.tolist()}
        results["status"] = "PASS"
        results["scope"] = (
            "Actual task model, contact probes and glass landing; no robot trajectory"
        )
    finally:
        env.close()
    return results


if __name__ == "__main__":
    main()
