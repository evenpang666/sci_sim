"""Free rigid-board drops into the actual guide nest and local extraction.

Only each experiment's initial pose is assigned. Guide contact and gravity
produce subsequent alignment; no pose correction, capture joint or changed
production success predicate is used. Laboratory pads are not a robot policy.
"""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
from dataclasses import asdict
from pathlib import Path

import gymnasium as gym
import numpy as np
import sapien
from scipy.spatial.transform import Rotation
from validate_rockchip_contacts import FingerPads, Trace, _board_setup, pose_json
from validate_rockchip_runtime import glb_metrics, task_render_triangles

import sci_sim.env  # noqa: F401
from sci_sim.config import LabConfig
from sci_sim.rockchip_flash.runtime import ASSET_DIRECTORY, _pose


def capture(base, output, name, offset, target):
    import imageio.v3 as iio
    from mani_skill.utils import sapien_utils

    from sci_sim.env import array

    camera = base.scene.add_camera(
        "nest_" + name,
        sapien_utils.look_at(target + offset, target),
        1200,
        900,
        0.001,
        5.0,
        math.radians(44),
    )
    base.scene.update_render()
    camera.take_picture()
    rgb = array(camera.get_picture("Color")[0])[0, ..., :3]
    iio.imwrite(output / (name + ".png"), np.clip(rgb * 255, 0, 255).astype(np.uint8))


def free_drop(env, output, seed, offset_mm, euler_deg):
    env.reset(seed=seed)
    base, s = env.unwrapped, env.unwrapped.station
    board = s.objects["board"]
    target = s.world(np.asarray(s.layout["instrument"]) + [0, 0, 0.0208])
    position = target + np.asarray([*offset_mm, 0.0]) / 1000 + [0, 0, 0.014]
    q = Rotation.from_euler("xyz", euler_deg, degrees=True).as_quat()
    board.set_pose(sapien.Pose(position, q[[3, 0, 1, 2]]))
    board.set_linear_velocity(np.zeros((1, 3)))
    board.set_angular_velocity(np.zeros((1, 3)))
    name = "drop_" + "_".join(f"{v:g}" for v in [*offset_mm, *euler_deg])
    trace = Trace(base, output)
    trace.phase = "free_drop_settle"
    initial = pose_json(_pose(board))
    trace.hold(3.0, [board])
    before = _pose(board)
    trace.phase = "rest"
    max_drift, max_angle = 0.0, 0.0
    for _ in range(math.ceil(1.0 / base.scene.px.timestep)):
        trace.step([board])
        now = _pose(board)
        max_drift = max(max_drift, float(np.linalg.norm(now.p - before.p)))
        max_angle = max(
            max_angle, math.degrees(2 * math.acos(np.clip(abs(np.dot(now.q, before.q)), 0, 1)))
        )
    final = _pose(board)
    angles = Rotation.from_quat(np.asarray(final.q)[[1, 2, 3, 0]]).as_euler("xyz", degrees=True)
    facts = base.measure_facts().to_dict()
    error = final.p - target
    passed = bool(
        facts["board_on_bench"]
        and np.max(np.abs(error[:2])) <= 0.0012
        and abs(error[2]) < 0.0005
        and np.max(np.abs(angles[:2])) <= 1.0
        and abs(angles[2]) <= 1.5
        and max_drift <= 0.001
        and max_angle <= 1.0
    )
    result = {
        "passed": passed,
        "initial_offset_mm": list(offset_mm),
        "initial_euler_xyz_deg": list(euler_deg),
        "initial_pose": initial,
        "final_pose": pose_json(final),
        "final_error_m": error.tolist(),
        "final_euler_xyz_deg": angles.tolist(),
        "board_on_bench": facts["board_on_bench"],
        "settle_seconds": 3.0,
        "measured_rest_seconds": 1.0,
        "rest_max_translation_m": max_drift,
        "rest_max_rotation_deg": max_angle,
    }
    result = trace.dump(name, result)
    print(json.dumps({k: v for k, v in result.items() if k != "phases"}), flush=True)
    return result


def extraction(env, output, seed, render):
    env.reset(seed=seed)
    base = env.unwrapped
    board = _board_setup(base)
    trace = Trace(base, output)
    trace.hold(0.5, [board])
    initial = _pose(board)
    grip = initial * sapien.Pose([-0.020, 0, 0])
    pad_size = (0.014, 0.006, 0.010)
    pads = FingerPads(base, "nest_extract", pad_size)
    start = sapien.Pose(grip.p + [0, 0, 0.014], grip.q)
    pads.target(start, 0.070, immediate=True)
    trace.phase = "enter_open_notches"
    pads.move(trace, frame=grip, seconds=1.0, objects=[board])
    if render:
        capture(base, output, "nest_grasp_access", np.array([-0.095, -0.13, 0.115]), initial.p)
    trace.phase = "grasp_close"
    pads.move(trace, gap=0.05585, seconds=0.7, objects=[board])
    bilateral = all(pads.contacts(board))
    trace.phase = "extract"
    pads.move(
        trace, frame=sapien.Pose(grip.p + [0, 0, 0.045], grip.q), seconds=1.3, objects=[board]
    )
    trace.hold(0.25, [board])
    lift = float(_pose(board).p[2] - initial.p[2])
    trace.phase = "guided_replace"
    pads.move(trace, frame=grip, seconds=1.3, objects=[board])
    trace.phase = "release"
    pads.move(trace, gap=0.070, seconds=0.6, objects=[board])
    pads.move(trace, frame=start, seconds=1.0, objects=[board])
    trace.hold(1.0, [board])
    released = not any(pads.contacts(board))
    forbidden = []
    for name, phase in trace.phases.items():
        for pair in phase["contact_pairs"]:
            if any("local_probe_nest_extract" in item for item in pair) and any(
                "rockchip_workbench" in item for item in pair
            ):
                forbidden.append({"phase": name, "pair": pair})
    facts = base.measure_facts().to_dict()
    result = {
        "passed": bilateral
        and lift > 0.035
        and released
        and facts["board_on_bench"]
        and not forbidden,
        "pad_size_m": list(pad_size),
        "grip_x_m": -0.020,
        "bilateral_contact": bilateral,
        "actual_lift_m": lift,
        "released": released,
        "pad_fixture_contacts": forbidden,
        "board_on_bench_after_release": facts["board_on_bench"],
        "initial_pose": pose_json(initial),
        "final_pose": pose_json(_pose(board)),
        "scope": "Actual local pad descent, close, 45 mm lift, replace and release through opposing notches; no UR7e reachability claim",
    }
    pads.park()
    return trace.dump("nest_extraction", result)


def previews(env, output, seed):
    env.reset(seed=seed)
    base, s = env.unwrapped, env.unwrapped.station
    target = s.world(np.asarray(s.layout["instrument"]) + [0, 0, 0.0208])
    capture(base, output, "nest_empty", np.array([0.13, -0.17, 0.17]), target)
    board = _board_setup(base)
    trace = Trace(base, output)
    trace.hold(0.5, [board])
    capture(base, output, "nest_seated", np.array([0.13, -0.17, 0.17]), target)
    capture(base, output, "nest_connector_access", np.array([0.19, -0.015, 0.105]), target)
    capture(base, output, "nest_top", np.array([0, -0.001, 0.27]), target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--offset-mm", type=float, default=2.0)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    options = {} if args.render else {"obs_mode": "state_dict", "render_backend": "none"}
    env = gym.make(
        "SciSim-RockchipFlash-v0",
        lab_config=asdict(LabConfig(randomize=False, interactive=True)),
        render_mode="rgb_array",
        **options,
    )
    report = {
        "scope": "Passive free drop and local extraction; not actual robot placement",
        "seed": args.seed,
        "no_pose_correction_after_setup": True,
    }
    try:
        env.reset(seed=args.seed)
        report["asset_metadata"] = env.unwrapped.station.asset_metadata
        report["guide_glb"] = glb_metrics(ASSET_DIRECTORY / "guided_test_nest.glb")
        triangles = task_render_triangles(env.unwrapped.station)
        report["loaded_task_triangle_count"] = sum(triangles.values())
        report["builder_sha256"] = hashlib.sha256(
            Path("scripts/assets/build_lubancat4_test_nest.py").read_bytes()
        ).hexdigest()
        cases = [
            ([x, y], [0.0, 0.0, yaw])
            for x, y, yaw in itertools.product(
                [-args.offset_mm, 0.0, args.offset_mm],
                [-args.offset_mm, 0.0, args.offset_mm],
                [-3.0, 0.0, 3.0],
            )
        ]
        cases += [
            ([x, y], [roll, pitch, yaw])
            for x, y, roll, pitch, yaw in [
                (-3, -3, 2, -2, -3),
                (-3, 3, -2, 2, 3),
                (3, -3, -2, -2, 3),
                (3, 3, 2, 2, -3),
            ]
        ]
        report["drops"] = [
            free_drop(env, args.output, args.seed, offset, angles) for offset, angles in cases
        ]
        report["extraction"] = extraction(env, args.output, args.seed, args.render)
        if args.render:
            previews(env, args.output, args.seed)
        report["passed"] = (
            all(row["passed"] for row in report["drops"]) and report["extraction"]["passed"]
        )
        print(
            json.dumps(
                {
                    "passed": report["passed"],
                    "drop_passed": sum(row["passed"] for row in report["drops"]),
                    "drop_count": len(report["drops"]),
                    "extraction": report["extraction"]["passed"],
                }
            ),
            flush=True,
        )
    finally:
        env.close()
        (args.output / "nest_report.json").write_text(json.dumps(report, indent=2))
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
