"""Real-asset loading, reset, visual-only invariants and 10-second rest evidence.

This script does not execute grasping, insertion or button presses. Analytic
mating-frame checks exercise the predicate, not a robot or physical insertion.
"""

import argparse
import ast
import hashlib
import io
import json
import math
import struct
from dataclasses import asdict
from pathlib import Path

import gymnasium as gym
import numpy as np
import sapien

from sci_sim import env as registered_envs
from sci_sim.config import LabConfig
from sci_sim.rockchip_flash import RockchipFlashState
from sci_sim.rockchip_flash.runtime import (
    ASSET_DIRECTORY,
    FLOOR_TOP,
    STANDOFF_HEIGHT,
    load_contract,
    update_feedback,
)


def glb_metrics(path):
    """Read actual embedded glTF buffers/images and count runtime triangles."""
    import trimesh
    from PIL import Image

    data = path.read_bytes()
    magic, version, declared_size = struct.unpack_from("<4sII", data)
    assert magic == b"glTF" and version == 2 and declared_size == len(data), path
    offset, document, binary = 12, None, b""
    while offset < len(data):
        size, kind = struct.unpack_from("<I4s", data, offset)
        chunk = data[offset + 8:offset + 8 + size]
        if kind == b"JSON":
            document = json.loads(chunk)
        elif kind == b"BIN\x00":
            binary = chunk
        offset += 8 + size
    assert document is not None and binary, f"Missing GLB content: {path}"
    external = [record["uri"] for record in document.get("buffers", []) + document.get("images", [])
                if "uri" in record and not record["uri"].startswith("data:")]
    assert not external, (path, external)
    images = []
    for record in document.get("images", []):
        info = {"name": record.get("name"), "mime_type": record.get("mimeType")}
        if "bufferView" in record:
            view = document["bufferViews"][record["bufferView"]]
            start = view.get("byteOffset", 0)
            with Image.open(io.BytesIO(binary[start:start + view["byteLength"]])) as image:
                info["size_px"] = list(image.size)
        images.append(info)
    mesh_triangles = []
    for mesh in document.get("meshes", []):
        triangles = 0
        for primitive in mesh["primitives"]:
            count = document["accessors"][primitive.get("indices", primitive["attributes"]["POSITION"])]["count"]
            mode = primitive.get("mode", 4)
            triangles += count // 3 if mode == 4 else max(0, count - 2) if mode in (5, 6) else 0
        mesh_triangles.append(triangles)
    active_nodes = list(document.get("scenes", [{}])[document.get("scene", 0)].get("nodes", []))
    triangles = 0
    while active_nodes:
        node = document["nodes"][active_nodes.pop()]
        if "mesh" in node:
            triangles += mesh_triangles[node["mesh"]]
        active_nodes.extend(node.get("children", []))
    scene = trimesh.load(path, force="scene", process=False)
    bounds = scene.bounds
    assert bounds is not None and np.isfinite(bounds).all(), path
    return {"path": str(path), "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(), "triangle_count": triangles,
            "self_contained": not external, "bounds_m": bounds.tolist(),
            "size_m": np.diff(bounds, axis=0)[0].tolist(), "embedded_images": images}


def render_previews(base, output):
    """Render actual SAPIEN materials and independent collision proxies."""
    import imageio.v3 as iio
    from mani_skill.utils import sapien_utils

    from sci_sim.asset_runtime.primitives import actor, material
    from sci_sim.rockchip_flash.runtime import _record_pose

    s = base.station
    board_pose = s.objects["board"].pose.sp
    board_center = board_pose.p + [0, 0, 0.003]
    host_center = s.world(np.asarray(s.layout["controller"]) + [0, 0, 0.023])
    view_specs = {
        "board_close": (board_center + [0.095, -0.13, 0.11], board_center, 45),
        "host_close": (host_center + [0, -0.12, 0.24], host_center, 55),
        "station_top": (s.world([0, -0.25, 1.48]), s.world([0, -0.03, 0.78]), 55),
    }
    cameras = {}
    def capture(camera, filename):
        base.scene.update_render()
        camera.take_picture()
        color = registered_envs.array(camera.get_picture("Color")[0])[0, ..., :3]
        iio.imwrite(output / filename, np.clip(color * 255, 0, 255).astype(np.uint8))
    for name, (eye, target, fov) in view_specs.items():
        camera = base.scene.add_camera("validation_" + name, sapien_utils.look_at(eye, target),
                                       1200, 900, 0.001, 5.0, math.radians(fov))
        cameras[name] = camera
        capture(camera, name + ".png")
    def draw(builder):
        mat = material((0.95, 0.34, 0.18, 0.65))
        for part in s.rockchip.contract["collision"]["board"]["primitives"]:
            pose = _record_pose(part)
            if part["shape"] == "box":
                builder.add_box_visual(pose=pose, half_size=np.asarray(part["size_m"]) / 2, material=mat)
            elif part["shape"] == "cylinder":
                builder.add_cylinder_visual(pose=pose, radius=part["radius_m"], half_length=part["length_m"] / 2, material=mat)
    overlay = actor(base.scene, "validation_board_collision_proxy", draw, board_pose)
    capture(cameras["board_close"], "board_collision_overlay.png")
    # CPU render visibility changes no physical actor pose. The generic actor
    # helper forbids colliding actors because its GPU implementation teleports.
    render_bodies = [body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
                     for body in s.objects["board"]._bodies]
    for body in render_bodies:
        body.visibility = 0
    try:
        capture(cameras["board_close"], "board_collision_proxy.png")
    finally:
        for body in render_bodies:
            body.visibility = 1
    overlay.hide_visual()
    return list(view_specs) + ["board_collision_overlay", "board_collision_proxy"]


def task_render_triangles(station):
    """Count loaded board, plugs, fixtures and feedback, excluding robot/table."""
    hw = station.rockchip
    actors = [station.machine, *station.fixtures.values(), *station.objects.values(),
              hw.screen, hw.host_start, *hw.labels.values(),
              *(actor for segments in hw.cables.values() for actor in segments),
              *(record[1] for record in hw.leds.values())]
    result = {}
    for actor in actors:
        count = 0
        for body in actor._bodies:
            render = body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
            if render:
                for shape in render.render_shapes:
                    count += len(shape.triangles) if hasattr(shape, "triangles") else sum(len(part.triangles) for part in shape.parts)
        result[actor.name] = count
    return result


def workbench_rest(env, settling_seconds, measured_seconds):
    """Separate diagnostic setup on the workbench, not an executed transfer."""
    base = env.unwrapped
    station = base.station
    board = station.objects["board"]
    height = FLOOR_TOP + STANDOFF_HEIGHT + station.rockchip.contract["geometry"]["pcb_size_m"][2] / 2
    board.set_pose(sapien.Pose(station.world(np.asarray(station.layout["instrument"]) + [0, 0, height + 0.0004])))
    board.set_linear_velocity(np.zeros((1, 3)))
    board.set_angular_velocity(np.zeros((1, 3)))
    action = base.hold_action()
    for _ in range(math.ceil(settling_seconds / base.control_timestep)):
        env.step(action)
    before = pose_matrix(board)
    translation, angle = 0.0, 0.0
    for _ in range(math.ceil(measured_seconds / base.control_timestep)):
        env.step(action)
        current = pose_matrix(board)
        translation = max(translation, float(np.linalg.norm(current[:3, 3] - before[:3, 3])))
        angle = max(angle, angle_error(current, before))
    facts = base.measure_facts().to_dict()
    return {"scope": "Initial diagnostic placement on actual workbench, followed by physics; not a robot transfer",
            "settling_seconds": settling_seconds, "measured_seconds": measured_seconds,
            "max_translation_m": translation, "max_rotation_degrees": math.degrees(angle),
            "supporting_contact_and_region": facts["board_on_bench"], "facts": facts,
            "passed": translation <= 0.001 and angle <= math.radians(1) and facts["board_on_bench"]}


def sorting_diagnostics(env):
    """Check real tray support facts and each board/task-result routing pair."""
    base = env.unwrapped
    station = base.station
    rows = []
    height = FLOOR_TOP + STANDOFF_HEIGHT + station.rockchip.contract["geometry"]["pcb_size_m"][2] / 2
    for board_result in ("pass", "fail"):
        for region in ("pass_area", "fail_area"):
            env.reset(seed=42)
            base = env.unwrapped
            station = base.station
            board = station.objects["board"]
            board.set_pose(sapien.Pose(station.world(np.asarray(station.layout[region]) + [0, 0, height + 0.0004])))
            board.set_linear_velocity(np.zeros((1, 3)))
            board.set_angular_velocity(np.zeros((1, 3)))
            settle_steps = math.ceil(1.0 / base.control_timestep)
            for _ in range(settle_steps):
                env.step(base.hold_action())
            facts = base.measure_facts()
            intended_area = "board_in_" + ("pass" if region == "pass_area" else "fail")
            other_area = "board_in_" + ("fail" if region == "pass_area" else "pass")
            state = RockchipFlashState(board_result=board_result, phase="disconnect")
            state.result_reason = "diagnostic_seeded_board_result"
            state.board_result = board_result
            success_target = region == ("pass_area" if board_result == "pass" else "fail_area")
            for _ in range(math.ceil(0.5 / base.control_timestep)):
                state.update(facts, base.control_timestep)
            rows.append({
                "board_result": board_result, "diagnostic_region": region,
                "settling_seconds": settle_steps * base.control_timestep,
                "initial_board_pose": pose_matrix(board).tolist(),
                "measured_facts": facts.to_dict(),
                "supporting_contact_and_region": bool(getattr(facts, intended_area)),
                "opposite_region_false": not bool(getattr(facts, other_area)),
                "expected_task_success": success_target,
                "task_success": state.success, "task_failed": state.failed,
                "failure_reason": state.failure_reason, "phase": state.phase,
                "scope": "Initial diagnostic placement on real tray before state updates; no robot transfer was executed",
                "passed": bool(getattr(facts, intended_area)
                               and not getattr(facts, other_area)
                               and state.success == success_target
                               and state.failed == (not success_target)),
            })
    return {"cases": rows, "passed": all(row["passed"] for row in rows)}


def pose_matrix(obj):
    return obj.pose.sp.to_transformation_matrix().copy()


def angle_error(a, b):
    cosine = np.clip((np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2, -1, 1)
    return float(math.acos(cosine))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--duration-seconds", type=float, default=10)
    parser.add_argument("--settle-seconds", type=float, default=1)
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.duration_seconds < 10:
        parser.error("The resting stability evidence requires at least 10 seconds")
    contract = load_contract()
    report = {
        "asset_directory": str(ASSET_DIRECTORY), "seed": args.seed,
        "scope": "Real-asset loading/reset/10-second rest and visual update invariants",
        "not_validated": ["robot grasp/release", "physical plug insertion/removal", "MR fingertip press", "expert episode"],
        "asset_revision": contract.get("hardware_revision"),
        "proxy_scope": "Firmware, timing, first-boot/reboot, host messages and indicators are simulation proxies",
        "dependency_check": {},
    }
    module_folder = Path(registered_envs.__file__).parent / "rockchip_flash"
    forbidden = []
    for path in module_folder.glob("*.py"):
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imports = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                imports = [node.module or ""]
            else:
                continue
            forbidden.extend(f"{path.name}: {name}" for name in imports if "fpga_test" in name)
    report["glb_assets"] = {name: glb_metrics(ASSET_DIRECTORY / contract["artifacts"][name + "_visual"])
                            for name in ("board", "power_plug", "usb_plug")}
    report["total_runtime_triangles"] = sum(item["triangle_count"] for item in report["glb_assets"].values())
    report["triangle_budget_pass"] = report["total_runtime_triangles"] <= 300_000
    report["dependency_check"] = {"legacy_task_imports": forbidden}
    assert not forbidden, forbidden
    options = {} if args.render else {"obs_mode": "state_dict", "render_backend": "none"}
    env = gym.make("SciSim-RockchipFlash-v0", lab_config=asdict(LabConfig(width=640, height=480)), render_mode="rgb_array", **options)
    try:
        env.reset(seed=args.seed)
        base = env.unwrapped
        report["task_actor_triangles"] = task_render_triangles(base.station)
        report["total_scene_task_triangles"] = sum(report["task_actor_triangles"].values())
        report["task_triangle_budget_pass"] = report["total_scene_task_triangles"] <= 300_000
        report["triangle_scope"] = "Loaded board, plugs, task fixtures, host, labels, visual cables and indicators; robot/table excluded"
        report["collision_file_consistent"] = True  # load_contract rejects mismatches.
        report["asset_contract_sha256"] = hashlib.sha256((ASSET_DIRECTORY / "asset_contract.json").read_bytes()).hexdigest()
        report["collision_file_sha256"] = hashlib.sha256((ASSET_DIRECTORY / contract["artifacts"]["collision_file"]).read_bytes()).hexdigest()
        report["environment"] = {"physics_backend": base.scene.backend.sim_backend, "render_backend": base.scene.backend.render_backend,
                                 "simulation_frequency_hz": base.lab_config.sim_freq, "control_frequency_hz": base.lab_config.fps}
        action = base.hold_action()
        steps_settle = math.ceil(args.settle_seconds / base.control_timestep)
        for _ in range(steps_settle):
            env.step(action)
        before = {name: pose_matrix(obj) for name, obj in base.station.objects.items()}
        maximum_translation = {name: 0.0 for name in before}
        maximum_rotation = {name: 0.0 for name in before}
        n_steps = math.ceil(args.duration_seconds / base.control_timestep)
        for _ in range(n_steps):
            env.step(action)
            for name, obj in base.station.objects.items():
                current = pose_matrix(obj)
                maximum_translation[name] = max(maximum_translation[name], float(np.linalg.norm(current[:3, 3] - before[name][:3, 3])))
                maximum_rotation[name] = max(maximum_rotation[name], angle_error(current, before[name]))
        after = {name: pose_matrix(obj) for name, obj in base.station.objects.items()}
        update_feedback(base.station, RockchipFlashState(phase="booting", powered=True, progress=1.0), dt=0.02)
        visual_invariant = all(np.array_equal(pose_matrix(obj), after[name]) for name, obj in base.station.objects.items())
        facts = base.measure_facts()
        handling_failed = base.task_state.failed
        report.update({
            "settling_seconds": steps_settle * base.control_timestep,
            "measured_seconds": n_steps * base.control_timestep,
            "max_translation_m": maximum_translation,
            "max_rotation_degrees": {name: math.degrees(value) for name, value in maximum_rotation.items()},
            "feedback_preserves_rigid_poses": visual_invariant,
            "facts_after_rest": facts.to_dict(), "measured": base.station.rockchip.measured,
            "state_after_rest": base.task_state.to_dict(),
            "contact_validation": "Not executed; resting contacts only",
        })
        report["rest_stability_pass"] = all(value <= 0.001 for value in maximum_translation.values()) and all(value <= math.radians(1) for value in maximum_rotation.values())
        report["workbench_rest"] = workbench_rest(env, args.settle_seconds, args.duration_seconds)
        report["sorting_diagnostics"] = sorting_diagnostics(env)
        reset_checks = []
        for seed in (args.seed, args.seed + 1):
            env.reset(seed=seed)
            reset_checks.append({"seed": seed, "phase": base.task_state.phase, "scenario": base.task_state.scenario,
                                 "layout": base.station.layout, "facts": base.measure_facts().to_dict()})
        report["resets"] = reset_checks
        assert visual_invariant, "Feedback changed a rigid actor pose"
        assert not handling_failed, report
        if args.render:
            import imageio.v3 as iio
            frame = registered_envs.array(env.render())
            iio.imwrite(args.output / "rockchip_station.png", frame[0] if frame.ndim == 4 else frame)
            report["preview_seed"] = args.seed + 1
            report["preview_views"] = render_previews(base, args.output)
        report["passed"] = bool(report["rest_stability_pass"] and report["workbench_rest"]["passed"] and report["sorting_diagnostics"]["passed"] and visual_invariant and report["triangle_budget_pass"] and report["task_triangle_budget_pass"])
    finally:
        env.close()
        (args.output / "runtime_report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
