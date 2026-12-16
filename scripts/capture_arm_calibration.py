"""Render stationary UR7e calibration snapshots in Sci-Sim. No physical robot commands.

Use the Sci-Sim simulation environment. With Mesa software Vulkan, set
VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json before launching Python.
Only observations.npz goes to the solver. truth.npz is for independent evaluation.
These are kinematic snapshots, not a planned trajectory or a hardware motion program.
"""

import argparse
from pathlib import Path

import numpy as np
import sapien
from mani_skill.sensors.camera import CameraConfig
from mani_skill.utils import sapien_utils

from sci_sim.asset_runtime.primitives import actor, box
from sci_sim.config import TASK_IDS, UR_JOINTS, LabConfig
from sci_sim.env import LabEnv, array

GRIPPER_JOINTS = tuple(
    f"{side}_{link}_joint"
    for side in ("left", "right")
    for link in ("outer_knuckle", "inner_knuckle", "inner_finger")
)
CAMERAS = ("front", "side")
BODY_LINKS = {
    "base_link_inertia",
    "shoulder_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_1_link",
    "wrist_2_link",
    "wrist_3_link",
}


class CaptureEnv(LabEnv):
    """Two stationary external views include the bases, unlike the workspace cameras."""

    def __init__(self, layout, task, seed, workspace_views=False, screen=None):
        self.view_seed = seed
        self.workspace_views = workspace_views
        self.screen = screen
        self.task_name = task
        super().__init__(
            lab_config=LabConfig(layout=layout),
            obs_mode="depth+segmentation",
            render_backend="cpu",
        )

    def _load_scene(self, options):
        super()._load_scene(options)
        if self.screen is not None:
            x, z, width, height = self.screen
            self.screen_pose = sapien.Pose([x, 0.36, z])
            self.panel = actor(
                self.scene,
                "calibration_screen",
                lambda b: box(b, (width / 2, 0.009, height / 2), color=(0.9, 0.47, 0.12, 1)),
                self.screen_pose,
            )

    @property
    def _default_sensor_configs(self):
        if self.workspace_views:
            # Use the installed single-table cameras with their original optics.
            views = super()._default_sensor_configs[:2]
            for cfg, name in zip(views, CAMERAS, strict=True):
                cfg.uid = name
            return views
        rng = np.random.default_rng(self.view_seed)
        target = np.mean(self.origins, axis=0) + [0, -0.51, 1.30]
        distance = 1.73 + (len(self.origins) - 1) * 1.08
        directions = ([-0.12, 0.98, 0.26], [0.64, 0.80, 0.32])
        width, height, fovy = 640, 480, 56.0
        if self.lab_config.layout == "lab":
            # Six tables span 12.7 m. Use panoramic images so the end arms
            # stay in both views while retaining arm-scale depth detail.
            width, height, fovy = 2048, 448, 23.5
            distance = 9.5
            directions = ([-0.12, 0.98, 0.26], [0.22, 0.92, 0.48])
        views = []
        for name, direction in zip(CAMERAS, directions, strict=True):
            eye = target + distance * np.array(direction) + rng.uniform(-0.12, 0.12, 3)
            pose = sapien_utils.look_at(eye, target + rng.uniform(-0.045, 0.045, 3))
            views.append(CameraConfig(name, pose, width, height, np.deg2rad(fovy), 0.02, 15.0))
        return views


def joint_indices(agent):
    names = [joint.name for joint in agent.robot.get_active_joints()]
    return [names.index(name) for name in (*UR_JOINTS, *GRIPPER_JOINTS)]


def world_tcp(agents):
    """Read actual ManiSkill tool poses in the simulator world, for scoring only."""
    return np.stack([a.tcp.pose.sp.to_transformation_matrix() for a in agents])


def sample_states(agent, index, origin, rng, count):
    """Generate varied static poses in the simulated station's work envelope."""
    robot = agent.robot
    home = array(robot.get_qpos())[0].copy()
    arm = joint_indices(agent)[:6]
    candidates, positions = [], []
    reference = robot.links_map["flange"].pose.sp.p
    for _ in range(1500):
        q = home.copy()
        q[arm] += rng.uniform(-1.0, 1.0, 6) * [0.86, 0.65, 0.69, 0.82, 0.82, 1.45]
        if abs(q[arm[2]]) >= np.pi:
            continue
        robot.set_qpos(q)
        links = robot.links_map
        points = (
            np.array(
                [
                    links[name].pose.sp.p
                    for name in ("forearm_link", "wrist_1_link", "flange", "eef")
                ]
            )
            - origin
        )
        lateral = points[:, 0] * (1 if index % 2 else -1)
        if np.any(lateral < 0.13) or np.any(lateral > 0.78):
            continue
        if np.any(points[:, 2] < 0.96) or np.any(points[:, 2] > 1.90):
            continue
        if np.any(points[:, 1] < -0.90) or np.any(points[:, 1] > 0.12):
            continue
        candidates.append(q)
        positions.append(links["flange"].pose.sp.p)
        if len(candidates) >= 130:
            break
    robot.set_qpos(home)
    if len(candidates) < count:
        raise RuntimeError(f"Insufficient pose variation for arm {index}")
    # Farthest-point sampling separates the calibration poses in 3D.
    positions = np.array(positions)
    nearest = np.linalg.norm(positions - reference, axis=1)
    poses = []
    for _ in range(count):
        chosen = int(np.argmax(nearest))
        poses.append(candidates[chosen])
        nearest = np.minimum(nearest, np.linalg.norm(positions - positions[chosen], axis=1))
    return poses


def take_snapshots(env, seed, n_fit, n_test, output, adaptive=False, guided_pool=0, extra_checks=0):
    obs, _ = env.reset(seed=seed)
    agents = env.agent.agents
    arms = [
        ("" if len(agents) == 2 else f"station{i // 2}_") + ("left", "right")[i % 2]
        for i in range(len(agents))
    ]
    rng = np.random.default_rng(seed)
    home = np.stack([array(agent.robot.get_qpos())[0].copy() for agent in agents])
    pool_size = guided_pool or n_fit
    poses = np.array(
        [
            sample_states(a, i, env.origins[i // 2], rng, pool_size + n_test + extra_checks)
            for i, a in enumerate(agents)
        ]
    )
    # The first n_fit and the next n_test positions are the ordinary capture
    # bank. Additional candidates, if requested, follow the fixed validation set.
    plans = [list(range(n_fit)) + list(range(n_fit + n_test, pool_size + n_test)) for _ in agents]
    test_ids = [
        *range(n_fit, n_fit + n_test),
        *range(pool_size + n_test, pool_size + n_test + extra_checks),
    ]
    order = [joint_indices(agent) for agent in agents]
    params = [obs["sensor_param"][name] for name in CAMERAS]
    K = np.stack([array(p["intrinsic_cv"])[0] for p in params])
    # SAPIEN rasterization samples (col + .5, row + .5). Convert the principal
    # point to the integer pixel-centre convention used by OpenCV.
    K[:, :2, 2] -= 0.5
    camera_T_world = np.stack(
        [np.vstack([array(p["extrinsic_cv"])[0], [0, 0, 0, 1]]) for p in params]
    )

    def camera_poses(name):
        world_T_link = np.stack(
            [a.robot.links_map[name].pose.sp.to_transformation_matrix() for a in agents]
        )
        return camera_T_world[:, None] @ world_T_link[None]

    base = camera_poses("base")
    base_link = camera_poses("base_link")
    lookup = np.zeros((2, 65536), dtype=np.uint8)
    for i, agent in enumerate(agents):
        for link in agent.robot.get_links():
            sid = int(link.per_scene_id.item())
            lookup[0, sid] = i + 1
            if link.name in BODY_LINKS:
                lookup[1, sid] = i + 1
    urdfs = [Path(agent.urdf_path).name for agent in agents]
    active, states, depth, labels, flange, tool0 = [], [], [], [], [], []
    clear_labels, panel_masks, tcp = [], [], []
    if adaptive:
        from safety_module.arm_calibration import geometries
        from safety_module.arm_visibility import acquisition_order, choose_sim_poses

        def read(indices, a):
            joints = np.stack([states[i][a] for i in indices])
            return np.stack([depth[i] for i in indices]), joints[:, :6], joints[:, 6:]

        models = geometries(urdfs, Path(agents[0].urdf_path).parent)

        def select(a, decision, q, n, count):
            remaining = plans[a][n:]
            candidates = poses[a, remaining][:, order[a]]
            picks = choose_sim_poses(models[a], K, decision, q, candidates, count)
            chosen = [remaining[j] for j in picks]
            plans[a][n:] = chosen + [idx for idx in remaining if idx not in chosen]
            print(f"{arms[a]} · next candidate IDs {chosen}", flush=True)

        sequence = acquisition_order(
            arms,
            CAMERAS,
            K,
            models,
            n_fit,
            n_test,
            read,
            select=select if guided_pool else None,
            extra_checks=extra_checks,
        )
    else:
        sequence = [-1, *np.repeat(np.arange(len(agents)), n_fit), *([-2] * n_test)]
    for frame, moving in enumerate(sequence):
        q = home.copy()
        if moving >= 0:
            q[moving] = poses[moving, plans[moving][active.count(moving)]]
        elif moving == -2:
            # Keep the same independent test set regardless of early stopping.
            q = poses[:, test_ids[active.count(-2)]]
        active.append(moving)
        for agent, values in zip(agents, q, strict=True):
            agent.robot.set_qpos(values)
        states.append(
            np.stack([array(a.robot.get_qpos())[0, order[i]] for i, a in enumerate(agents)])
        )
        if env.screen is not None:
            # Paired render at identical joint states, solely for independent
            # visibility scoring. The solver only sees the obstructed depth.
            env.panel.set_pose(sapien.Pose([0, 0, -20]))
            clear = env.get_obs()["sensor_data"]
            clear_labels.append(
                np.stack(
                    [lookup[0, array(clear[name]["segmentation"])[0, :, :, 0]] for name in CAMERAS]
                )
            )
            env.panel.set_pose(env.screen_pose)
        captures = env.get_obs()["sensor_data"]
        depth.append(
            np.stack([array(captures[name]["depth"])[0, :, :, 0] for name in CAMERAS]).astype(
                np.float32
            )
            / 1000
        )
        seg = np.stack([array(captures[name]["segmentation"])[0, :, :, 0] for name in CAMERAS])
        labels.append(lookup[:, seg])
        if env.screen is not None:
            panel_masks.append(seg == int(env.panel.per_scene_id.item()))
        flange.append(camera_poses("flange"))
        tool0.append(camera_poses("tool0"))
        tcp.append(world_tcp(agents))
        if not np.allclose(camera_poses("base"), base, atol=1e-6):
            raise RuntimeError("Robot base moved")
        print(f"Frame {frame + 1}, active={moving}", flush=True)
    states = np.array(states)
    labels = np.stack(labels)
    output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        output / "observations.npz",
        K=K,
        depth_m=depth,
        q=states[:, :, :6],
        gripper_q=states[:, :, 6:],
        arms=arms,
        urdf_names=urdfs,
        adaptive=adaptive,
        guided_pool=guided_pool,
        cameras=CAMERAS,
        active=active,
    )
    np.savez_compressed(
        output / "truth.npz",
        camera_T_base=base,
        camera_T_base_link=base_link,
        camera_T_flange=flange,
        camera_T_tool0=tool0,
        world_T_tcp=tcp,
        tcp_links=[a.tcp.name for a in agents],
        world_T_camera=np.linalg.inv(camera_T_world),
        labels=labels[:, 0],
        body_labels=labels[:, 1],
        **(
            {"clear_labels": clear_labels, "panel_masks": panel_masks, "screen": env.screen}
            if env.screen is not None
            else {}
        ),
    )
    print(f"Saved {len(active)} snapshots of {len(agents)} arms in {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--layout", choices=("single", "film_line", "lab"), default="single")
    parser.add_argument("--task", choices=tuple(TASK_IDS))
    parser.add_argument(
        "--workspace-views",
        action="store_true",
        help="Use Sci-Sim single-table frontcam/sidecam instead of wide views",
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument(
        "--screen",
        type=float,
        nargs=4,
        metavar=("X", "Z", "WIDTH", "HEIGHT"),
        help="Stationary opaque screen at y=0.36 m. All dimensions in metres.",
    )
    parser.add_argument(
        "--adaptive",
        action="store_true",
        help="Use safety_module feedback after five poses, then every two poses",
    )
    parser.add_argument(
        "--guided-pool",
        type=int,
        default=0,
        help="Enable adaptive capture and rank N candidate poses by predicted visibility",
    )
    parser.add_argument(
        "--fit-poses", type=int, help="Per arm, or maximum per arm in adaptive mode"
    )
    parser.add_argument("--test-poses", type=int)
    parser.add_argument(
        "--extra-checks",
        type=int,
        default=0,
        help="Additional validation budget if a view is still occluded",
    )
    args = parser.parse_args()
    args.adaptive = args.adaptive or bool(args.guided_pool or args.extra_checks)
    if args.fit_poses is None:
        args.fit_poses = 17 if args.adaptive else 7
    if args.test_poses is None:
        args.test_poses = 6 if args.adaptive else 3
    if args.extra_checks < 0 or args.fit_poses + args.test_poses + args.extra_checks > 130:
        parser.error("Invalid validation budget or more than 130 total poses")
    if (
        args.guided_pool
        and not args.fit_poses <= args.guided_pool <= 130 - args.test_poses - args.extra_checks
    ):
        parser.error("--guided-pool must cover the fitting budget and leave space for validation")
    if args.fit_poses < 5 or args.test_poses < 2:
        parser.error("The solver requires at least 5 fitting and 2 held-out poses")
    if args.workspace_views and args.layout != "single":
        parser.error("--workspace-views is only defined for single-table scenes")
    if args.screen is not None and (
        args.workspace_views or not np.isfinite(args.screen).all() or min(args.screen[2:]) <= 0
    ):
        parser.error("Use --screen with wide views and positive dimensions")
    if any((args.output / name).exists() for name in ("observations.npz", "truth.npz")):
        parser.error("Use a fresh output location")
    task = args.task or ("slide_cleaning" if args.layout == "film_line" else "mix_transfer")
    env = CaptureEnv(args.layout, task, args.seed, args.workspace_views, args.screen)
    try:
        take_snapshots(
            env,
            args.seed,
            args.fit_poses,
            args.test_poses,
            args.output,
            args.adaptive,
            args.guided_pool,
            args.extra_checks,
        )
    finally:
        env.close()


if __name__ == "__main__":
    main()
