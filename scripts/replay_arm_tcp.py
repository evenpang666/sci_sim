"""Recover Sci-Sim TCP ground truth for older captures that stored only tool0.

One static robot scene per layout is enough: all joint states are imposed
directly. Require every original camera/base and camera/tool0 pose to agree
with the replay before exporting a sidecar. No calibration estimates are used.
"""

import argparse
from pathlib import Path

import numpy as np
from capture_arm_calibration import CaptureEnv, joint_indices, world_tcp

from sci_sim.env import array


def replay(agents, path):
    with np.load(path / "observations.npz", allow_pickle=False) as observations:
        arms = observations["arms"]
        names = observations["urdf_names"].tolist()
        q, fingers = observations["q"], observations["gripper_q"]
    if names != [Path(a.urdf_path).name for a in agents]:
        raise ValueError(f"{path}: simulator models or arm order differ")
    with np.load(path / "truth.npz", allow_pickle=False) as truth:
        camera_T_world = np.linalg.inv(truth["world_T_camera"])
        camera_T_base = truth["camera_T_base"]
        original = truth["camera_T_tool0"]
        previous = truth.get("world_T_tcp")

    def link_poses(link):
        world = np.stack(
            [a.robot.links_map[link].pose.sp.to_transformation_matrix() for a in agents]
        )
        return camera_T_world[:, None] @ world[None]

    if not np.allclose(camera_T_base, link_poses("base"), rtol=0, atol=5e-6):
        raise ValueError(f"{path}: simulator mounts differ")
    states = [array(agent.robot.get_qpos())[0].copy() for agent in agents]
    order = [joint_indices(a) for a in agents]
    poses = []
    largest = 0.0
    for i, values in enumerate(np.concatenate((q, fingers), axis=2)):
        for a, row in enumerate(values):
            states[a][order[a]] = row
            agents[a].robot.set_qpos(states[a])
        error = np.abs(link_poses("tool0") - original[i]).max()
        if not np.isfinite(error) or error > 5e-6:
            raise ValueError(f"{path}: tool0 differs at frame {i}: {error:g}")
        largest = max(largest, float(error))
        poses.append(world_tcp(agents))
    poses = np.array(poses)
    if previous is not None:
        np.testing.assert_allclose(poses, previous, atol=5e-6, rtol=0)
    else:
        sidecar = path / "tcp_truth.npz"
        if sidecar.exists():
            with np.load(sidecar) as saved:
                np.testing.assert_allclose(poses, saved["world_T_tcp"], atol=5e-6, rtol=0)
                np.testing.assert_array_equal(saved["q"], q)
        else:
            with sidecar.open("xb") as stream:
                np.savez_compressed(
                    stream,
                    arms=arms,
                    q=q,
                    gripper_q=fingers,
                    world_T_tcp=poses,
                    tcp_links=[a.tcp.name for a in agents],
                    tool0_max_abs_error=largest,
                )
    print(
        f"{path}: {len(poses)} frames, {len(agents)} arms, max tool0 discrepancy {largest:g}",
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=("single", "film_line", "lab"), default="single")
    parser.add_argument("--task")
    parser.add_argument("capture", type=Path, nargs="+")
    args = parser.parse_args()
    task = args.task or ("slide_cleaning" if args.layout == "film_line" else "mix_transfer")
    env = CaptureEnv(args.layout, task, 42)
    try:
        env.reset(seed=42)
        for path in args.capture:
            replay(env.agent.agents, path)
    finally:
        env.close()


if __name__ == "__main__":
    main()
