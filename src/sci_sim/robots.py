"""Four robot embodiments sharing ManiSkill's Robotiq linkage and grasp detector."""
import json
from importlib.resources import files

import numpy as np
import sapien
from mani_skill.agents.registration import register_agent
from mani_skill.agents.robots.xarm6.xarm6_robotiq import XArm6Robotiq

from .config import ARM_JOINTS, ROBOTS, asset_root

MOUNT_HOMES = json.loads(files('sci_sim').joinpath('resources/mount_homes.json').read_text())


class LabRobotiqArm(XArm6Robotiq):
    keyframes = {}
    gripper_force_limit = 1.0
    gripper_stiffness = 1000.0
    gripper_damping = 80.0
    arm_stiffness = 2000.0
    arm_damping = 200.0
    ee_link_name = "eef"

    @property
    def _sensor_configs(self):
        # Environment registers wrist cameras with stable names and configured resolution.
        return []

    def _after_loading_articulation(self):
        # Same four-bar closure as ManiSkill's XArm6Robotiq, without its xarm-only link5.
        points = {
            "right": ([-1.6048949e-08, .037600022, .043000020],
                      [1.3578170e-09, -.017901104, .0065159947]),
            "left": ([-1.8080145e-08, .037600014, .042999994],
                     [-1.4041154e-08, -.017901093, .0065159872]),
        }
        for side, (a, b) in points.items():
            finger = self.robot.active_joints_map[f"{side}_inner_finger_joint"].get_child_link()
            knuckle = self.robot.active_joints_map[f"{side}_inner_knuckle_joint"].get_child_link()
            drive = self.scene.create_drive(knuckle, sapien.Pose(a), finger, sapien.Pose(b))
            drive.set_limit_x(0, 0)
            drive.set_limit_y(0, 0)
            drive.set_limit_z(0, 0)
        # Disable only within this robot's gripper. Pairwise collision between robots remains on.
        # Preserve bits 20/21 for the first pair's plate/socket filters. Other arms use
        # bits 6-19, avoiding release filters 22/23 and the 32-bit PhysX mask limit.
        index = int(self._agent_idx or 0)
        bit_idx = 20 + index if index < 2 else 4 + index
        if index >= 16:
            raise ValueError(f"No reserved self-collision bit for robot index {index}")
        for name, link in self.robot.links_map.items():
            if name.startswith(("left_", "right_", "robotiq_")):
                link.set_collision_group_bit(group=2, bit_idx=bit_idx, bit=1)
                # Shared release-filter bit: the precision plate can be
                # separated from either arm after opening without sharing the
                # socket-vs-gripper bits above.
                if not getattr(self, "edge_tool", False):
                    link.set_collision_group_bit(group=2, bit_idx=22, bit=1)

    def reset_home(self, station_task=None):
        qpos = np.zeros(len(self.robot.get_active_joints()), dtype=np.float32)
        indices = {j.name: i for i, j in enumerate(self.robot.get_active_joints())}
        home = MOUNT_HOMES[self.model][int(self._agent_idx or 0) % 2]
        # The FD 56 occupies the usual left TCP home. Park on the stand
        # side of the oven at (-.58, -.535, 1.14), solved by collision-aware IK.
        if (station_task == "spin_coating" and self.model in ("ur7e", "ur5e")
                and int(self._agent_idx or 0) % 2 == 0):
            home = (-1.89061, -3.89816, 2.70352, -3.21313, 3.97649, .43803)
        if (
            station_task == "uv_station"
            and self.model in ("ur7e", "ur5e")
            and int(self._agent_idx or 0) % 2 == 0
        ):
            home = (1.362028, -0.306895, 1.863297, -3.331563, 0.806883, 0.291108)
        for name, angle in zip(self.arm_joint_names, home):
            qpos[indices[name]] = angle
        self.reset(qpos)


def register_robots():
    for model in ROBOTS:
        uid = f"scisim_{model}_2f85"
        cls = type(f"Lab_{model}", (LabRobotiqArm,), {
            "uid": uid, "model": model,
            "urdf_path": str(asset_root() / "robots" / model / "robot.urdf"),
            "arm_joint_names": list(ARM_JOINTS[model]),
        })
        register_agent()(cls)
        edge = type(f"Lab_{model}_edge", (cls,), {
            "uid": uid + "_edge", "edge_tool": True,
            "urdf_path": str(asset_root() / "robots" / model / "robot_pascal.urdf"),
        })
        register_agent()(edge)


register_robots()
