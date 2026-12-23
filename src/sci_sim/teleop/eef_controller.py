"""EEF-to-joint teleoperation adapter for the existing Sci-Sim agents."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mplib
import numpy as np
import sapien
from scipy.spatial.transform import Rotation

from ..env import array
from ..planning import mp, nearest_equivalent_joint_value, sp
from .mapping import ControlState, MappedInput


def _quat_multiply_wxyz(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=np.float64)


def _pose(value) -> sapien.Pose:
    return sp(value)


def _pose_dict(pose: sapien.Pose) -> dict:
    return {
        "p": [float(x) for x in np.asarray(pose.p).reshape(3)],
        "q": [float(x) for x in np.asarray(pose.q).reshape(4)],
    }


@dataclass
class ControllerStatus:
    state: ControlState = ControlState.PAUSED
    active_arm: int = 0
    frame: str = "station"
    ik_status: str = "paused"
    target_pose: sapien.Pose | None = None
    actual_pose: sapien.Pose | None = None
    target_position_error_m: float = 0.0
    collision_warning: bool = False


class EEFController:
    """Maintain a filtered EEF target and emit the existing joint action shape."""

    GRIPPER_MIN = 0.0
    GRIPPER_MAX = 0.80

    def __init__(
        self,
        env,
        frame: str = "station",
        active_arm: int = 0,
        normal_translation_speed: float = 0.05,
        normal_rotation_speed: float = 0.5,
        normal_gripper_speed: float = 0.8,
        precision_scale: float = 0.1,
    ):
        if frame not in ("station", "world", "base"):
            raise ValueError("frame must be station, world, or base")
        self.env = env.unwrapped if hasattr(env, "unwrapped") else env
        self.arm_count = len(self.env.agent.agents)
        if not 0 <= active_arm < self.arm_count:
            raise ValueError("active_arm must index an arm in the scene")
        self.frame = frame
        self.active_arm = active_arm
        self.normal_translation_speed = float(normal_translation_speed)
        self.normal_rotation_speed = float(normal_rotation_speed)
        self.normal_gripper_speed = float(normal_gripper_speed)
        self.precision_scale = float(precision_scale)
        self.state = ControlState.PAUSED
        self.gripper_values = [0.0] * self.arm_count
        self.target_joints: dict[int, np.ndarray] = {}
        self._planners: dict[int, mplib.Planner] = {}
        self._arm_indices: dict[int, list[int]] = {}
        self._target_frame_pose = self._actual_frame_pose()
        self._target_dirty = False
        self.last_ik_status = "paused"
        self.last_input_time = 0.0
        self._initialize_arm_targets()

    def _update_gripper(self, command: MappedInput, dt: float) -> None:
        """Move the active gripper while a shoulder button is held.

        The action uses the existing normalized target convention: zero is
        open and ``GRIPPER_MAX`` is the configured closed target.  Releasing
        both buttons holds the current value, so the amount of opening is
        controlled by how long LB/RB is held rather than by a binary jump.
        """
        if command.state == ControlState.PAUSED:
            return
        direction = int(command.close_gripper) - int(command.open_gripper)
        if direction == 0:
            return
        scale = self.precision_scale if command.state == ControlState.PRECISION else 1.0
        delta = direction * self.normal_gripper_speed * scale * max(float(dt), 0.0)
        current = self.gripper_values[self.active_arm]
        self.gripper_values[self.active_arm] = float(np.clip(
            current + delta, self.GRIPPER_MIN, self.GRIPPER_MAX
        ))

    @property
    def global_arm_index(self) -> int:
        return self.active_arm

    @property
    def station_index(self) -> int:
        return self.active_arm // 2

    @property
    def arm_label(self) -> str:
        task = self.env.station_tasks[self.station_index]
        side = "left" if self.active_arm % 2 == 0 else "right"
        return f"{self.active_arm + 1}/{self.arm_count} {task}/{side}"

    @property
    def agent(self):
        return self.env.agent.agents[self.active_arm]

    @property
    def active_robot(self):
        return self.agent.robot

    def _initialize_arm_targets(self) -> None:
        for index, agent in enumerate(self.env.agent.agents):
            names = [joint.name for joint in agent.robot.get_active_joints()]
            arm_names = list(agent.arm_joint_names)
            indices = [names.index(name) for name in arm_names]
            self._arm_indices[index] = indices
            self.target_joints[index] = array(agent.robot.get_qpos())[0, indices].astype(np.float64)

    def _frame_world_pose(self) -> sapien.Pose:
        if self.frame == "world":
            return sapien.Pose()
        if self.frame == "station":
            return sapien.Pose(self.env.origins[self.station_index], [1, 0, 0, 0])
        return _pose(self.active_robot.pose)

    def _actual_world_pose(self) -> sapien.Pose:
        return _pose(self.agent.tcp.pose)

    def _actual_frame_pose(self) -> sapien.Pose:
        return self._frame_world_pose().inv() * self._actual_world_pose()

    def _make_planner(self, arm_index: int) -> mplib.Planner:
        if arm_index in self._planners:
            return self._planners[arm_index]
        agent = self.env.agent.agents[arm_index]
        names = [joint.name for joint in agent.robot.get_active_joints()]
        planner = mplib.Planner(
            urdf=agent.urdf_path,
            srdf=str(Path(agent.urdf_path).with_suffix(".srdf")),
            move_group=agent.ee_link_name,
            user_link_names=[link.name for link in agent.robot.get_links()],
            user_joint_names=names,
            joint_vel_limits=np.full(len(agent.arm_joint_names), 0.45),
            joint_acc_limits=np.full(len(agent.arm_joint_names), 0.8),
        )
        self._planners[arm_index] = planner
        return planner

    def set_active_arm(self, arm_index: int) -> None:
        if not 0 <= arm_index < self.arm_count or arm_index == self.active_arm:
            return
        self.active_arm = arm_index
        indices = self._arm_indices[arm_index]
        self.target_joints[arm_index] = array(self.active_robot.get_qpos())[0, indices].copy()
        self._target_frame_pose = self._actual_frame_pose()
        self._target_dirty = False
        self.last_ik_status = "arm_switched"

    def rebase(self) -> None:
        self._target_frame_pose = self._actual_frame_pose()
        self._target_dirty = False
        self.last_ik_status = "rebased"

    def set_target_frame_pose(self, pose: sapien.Pose) -> None:
        self._target_frame_pose = sapien.Pose(
            np.asarray(pose.p, dtype=np.float64).copy(),
            np.asarray(pose.q, dtype=np.float64).copy(),
        )
        self._target_dirty = True

    def target_world_pose(self) -> sapien.Pose:
        return self._frame_world_pose() * self._target_frame_pose

    def target_frame_pose(self) -> sapien.Pose:
        return sapien.Pose(
            np.asarray(self._target_frame_pose.p, dtype=np.float64).copy(),
            np.asarray(self._target_frame_pose.q, dtype=np.float64).copy(),
        )

    def _apply_pose_delta(self, command: MappedInput, dt: float) -> None:
        if command.state == ControlState.PAUSED:
            return
        scale = self.precision_scale if command.state == ControlState.PRECISION else 1.0
        translation = np.array([
            command.left_x,
            -command.left_y,
            command.z,
        ]) * self.normal_translation_speed * scale * dt
        rotation_vector = np.array([
            command.roll,
            command.pitch,
            command.yaw,
        ]) * self.normal_rotation_speed * scale * dt
        delta_q = Rotation.from_rotvec(rotation_vector).as_quat()[[3, 0, 1, 2]]
        old_q = np.asarray(self._target_frame_pose.q, dtype=np.float64)
        new_q = _quat_multiply_wxyz(delta_q, old_q)
        new_q /= max(np.linalg.norm(new_q), 1e-12)
        self._target_frame_pose = sapien.Pose(
            np.asarray(self._target_frame_pose.p, dtype=np.float64) + translation,
            new_q,
        )
        if np.linalg.norm(translation) > 0 or np.linalg.norm(rotation_vector) > 0:
            self._target_dirty = True

    def _solve_ik(self) -> None:
        if not self._target_dirty:
            self.last_ik_status = "held"
            return
        arm_index = self.active_arm
        agent = self.agent
        planner = self._make_planner(arm_index)
        qpos = array(agent.robot.get_qpos())[0].astype(np.float64)
        qpos = np.clip(qpos, planner.joint_limits[:, 0], planner.joint_limits[:, 1])
        mask = np.ones(len(qpos), dtype=bool)
        mask[self._arm_indices[self.global_arm_index]] = False
        planning_pose = _pose(agent.robot.pose).inv() * self.target_world_pose()
        try:
            status, goals = planner.IK(
                mp(planning_pose),
                qpos,
                mask=mask,
                return_closest=False,
                n_init_qpos=2,
            )
        except (RuntimeError, ValueError, IndexError) as error:
            # MPlib errors should not kill a live interactive session.
            self.last_ik_status = f"IK error: {type(error).__name__}"
            return
        if status != "Success" or goals is None:
            self.last_ik_status = str(status)
            return
        candidates = np.asarray(goals, dtype=np.float64)
        if candidates.ndim == 1:
            candidates = candidates[None, :]
        indices = self._arm_indices[self.global_arm_index]
        wrap_mask = planner.equiv_joint_mask | (
            np.diff(planner.joint_limits, axis=1)[:, 0] >= 2 * np.pi - 1e-5
        )
        for candidate_row in candidates:
            for joint_index in np.flatnonzero(wrap_mask):
                candidate_row[joint_index] = nearest_equivalent_joint_value(
                    candidate_row[joint_index], qpos[joint_index], planner.joint_limits[joint_index]
                )
        candidate = min(candidates, key=lambda row: np.linalg.norm(row[indices] - qpos[indices]))
        self.target_joints[self.global_arm_index] = candidate[indices].copy()
        self.last_ik_status = "Success"
        self._target_dirty = False

    def update(self, command: MappedInput, dt: float) -> None:
        self.state = command.state
        self.set_active_arm(command.active_arm)
        if command.rebase:
            self.rebase()
        self._update_gripper(command, dt)
        self._apply_pose_delta(command, dt)
        if command.state != ControlState.PAUSED:
            self._solve_ik()

    def action(self) -> dict[str, np.ndarray]:
        result = {}
        for index, key in enumerate(self.env.agent.agents_dict):
            # Every arm retains its own PD target and gripper opening while
            # another station is inspected. Selecting an arm rebases its EEF.
            result[key] = np.r_[
                self.target_joints[index], self.gripper_values[index]
            ].astype(np.float32)
        return result

    def status(self, collision_warning: bool = False) -> ControllerStatus:
        actual = self._actual_frame_pose()
        target = self._target_frame_pose
        return ControllerStatus(
            state=self.state,
            active_arm=self.active_arm,
            frame=self.frame,
            ik_status=self.last_ik_status,
            target_pose=target,
            actual_pose=actual,
            target_position_error_m=float(np.linalg.norm(np.asarray(target.p) - np.asarray(actual.p))),
            collision_warning=collision_warning,
        )

    def status_dict(self, collision_warning: bool = False) -> dict:
        status = self.status(collision_warning)
        return {
            "state": status.state.value,
            "active_arm": status.active_arm,
            "arm_count": self.arm_count,
            "arm_label": self.arm_label,
            "station_index": self.station_index,
            "station_task": self.env.station_tasks[self.station_index],
            "frame": status.frame,
            "ik_status": status.ik_status,
            "target_pose": _pose_dict(status.target_pose),
            "actual_pose": _pose_dict(status.actual_pose),
            "target_position_error_m": status.target_position_error_m,
            "collision_warning": status.collision_warning,
            "gripper": self.gripper_values[self.active_arm],
        }
