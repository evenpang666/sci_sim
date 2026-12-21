"""Dual-arm manual pipetting. All motion is via arm and finger joint targets.

The left gripper pinches the handle and the right gripper pushes the cap.
The pipette itself has no commanded joint or scripted rigid-body motion.
"""

from __future__ import annotations

import numpy as np
import sapien
from scipy.spatial.transform import Rotation

from .beaker_asset import PRECURSOR_LEVEL
from .env import array
from .pipette_asset import PIPETTE_GRASP_OFFSET, PIPETTE_TIP_LOCAL
from .pipette_mechanics import HOLDER_Q
from .planning import PlanningFailure, cartesian_path, downward, mp, sp


def _tip_pose(expert, target, rotation=None):
    """Track the tip using the measured grasp, including any pad deflection."""
    if rotation is None:
        rotation = Rotation.from_quat(np.roll(HOLDER_Q, -1))
    root = expert.base.station.objects["pipette"].pose.sp
    world_tool = sapien.Pose(
        np.asarray(target) - rotation.apply(PIPETTE_TIP_LOCAL), np.roll(rotation.as_quat(), 1)
    )
    return world_tool * root.inv() * expert.agents[0].tcp.pose.sp


# Pass in front of the closed PSD-UV4 and reach the fork on the
# negative wrist-2 branch. Check all interpolated configurations live.
_TO_FORK = [
    [1.944627, -0.985468, 2.429762, -5.320532, -0.945718, 3.023645],
    [2.226426, -0.778290, 1.903837, -3.243837, -0.975817, 0.827391],
]


def _take(expert):
    s = expert.base.station
    body, cap = s.objects["pipette"], s.chem["pipette_button"]
    expert.operation = "grasp_pipette"
    expert.grippers[0] = 0.42
    expert.hold(0.35)
    # Keep the stepped pad shoulder on the broad face of the barrel.
    center = body.pose.sp.p + [0, 0, PIPETTE_GRASP_OFFSET - 0.003]
    # Approach from the open side of the fork, pinching across the handle.
    q = np.roll(Rotation.from_matrix([[0, 0, 1], [0, -1, 0], [1, 0, 0]]).as_quat(), 1)
    if s.rack_uv:
        from .oven_expert import checked_transit

        checked_transit(expert, _TO_FORK)
        if s.batch:
            # The fork is passive. Its last return can displace the tool
            # by a millimetre. Re-approach its measured centre in free space.
            pre = center - [0.073, 0, 0]
            if np.linalg.norm(expert.agents[0].tcp.pose.sp.p - pre) > 0.0006:
                expert.move(0, sapien.Pose(pre, q), linear=True, speed_scale=0.4)
        if np.linalg.norm(expert.agents[0].tcp.pose.sp.p - (center - [0.073, 0, 0])) > 0.001:
            raise PlanningFailure("pipette_fork_approach")
    else:
        expert.move(0, sapien.Pose(center - [0.073, 0, 0], q))
    expert.move(0, sapien.Pose(center, q), linear=True, touch=[body])
    expert.gripper(0, True)
    if not expert.base.is_held(body):
        raise PlanningFailure("pipette_grasp_not_established")
    expert.payloads[0] = body
    expert.carried_contents[0] = [cap]
    expert.payload_contacts[0] = [s.fixtures["pipette"]]
    expert.operation = "withdraw_pipette"
    try:
        for offset in ([0, 0, 0.020], [-0.058, 0, 0.020]):
            expert.move(0, sapien.Pose(center + offset, q), linear=True)
    finally:
        expert.payload_contacts[0] = []


def _descend_together(expert, dz):
    """Keep pressure on the cap while immersing the tip by a short stroke."""
    cap = expert.base.station.chem["pipette_button"]
    right = expert.agents[1]
    paths = []
    expert.payload_contacts[0] = [right.finger1_link, right.finger2_link]
    try:
        for arm, agent in enumerate(expert.agents):
            planner = expert.planner(arm, touch=[cap] if arm else [])
            qpos = array(agent.robot.get_qpos())[0]
            qpos = np.clip(qpos, planner.joint_limits[:, 0], planner.joint_limits[:, 1])
            goal = sapien.Pose([0, 0, -dz]) * agent.tcp.pose.sp
            trial = cartesian_path(
                planner, mp(sp(agent.robot.pose).inv() * goal), qpos, expert.base.control_timestep
            )
            if trial["status"] != "Success":
                raise PlanningFailure(f"paired descent, arm {arm}: {trial['status']}")
            names = [planner.user_joint_names[i] for i in planner.move_group_joint_indices]
            order = [names.index(n) for n in agent.arm_joint_names]
            paths.append(trial["position"][:, order])
    finally:
        expert.payload_contacts[0] = []
    ticks = expert.base.control_freq
    for i in range(1, ticks + 1):
        fraction = 0.5 - 0.5 * np.cos(i * np.pi / ticks)
        for arm, path in enumerate(paths):
            u = fraction * (len(path) - 1)
            j = min(int(u), len(path) - 2)
            expert.targets[arm] = path[j] + (u - j) * (path[j + 1] - path[j])
        expert.step()
        f = expert.base.last_facts
        if not (f.pipette_held and f.plunger_contact and 0.004 <= f.plunger_m < 0.0075):
            raise PlanningFailure(f"first_stop_lost_at_{f.plunger_m:.5f}m")
    expert.hold(0.15)


def _source(expert):
    s = expert.base.station
    return s.world(s.layout["precursor"]) + [0, 0, PRECURSOR_LEVEL - 0.003]


def _aspirate(expert):
    s = expert.base.station
    cap = s.chem["pipette_button"]
    well = _source(expert)
    edge = s.world(s.layout["pipette"]) + [-0.119, 0, 0.089]
    expert.operation = "approach_precursor"
    for target in (
        edge,
        [edge[0], well[1], edge[2] + 0.007],
        well + [0, 0, 0.071],
        well + [0, 0, 0.009],
    ):
        expert.move(0, _tip_pose(expert, target), linear=True)
    expert.operation = "press_first_stop_in_air"
    # Place both blades on the flat cap, symmetrically about its axis.
    # With the 1 mm ends a fully closed grip concentrates the push at the centre.
    expert.grippers[1] = 0.765
    expert.hold(0.65)
    top = cap.pose.sp.p.copy()
    high = downward(top + [0, 0, 0.045])
    expert.move(1, high)
    expert.move(1, downward(top + [0, 0, 0.006]), linear=True, touch=[cap], speed_scale=0.35)
    f = expert.base.last_facts
    if f.pipette_at_source or not f.plunger_contact or not 0.004 <= f.plunger_m < 0.0075:
        raise PlanningFailure(f"pipette_first_stop_failed_{f.plunger_m:.5f}m")
    expert.operation = "immerse_pressed_tip"
    _descend_together(expert, 0.0085)
    f = expert.base.last_facts
    if not (f.pipette_at_source and f.plunger_contact and 0.004 <= f.plunger_m < 0.0075):
        raise PlanningFailure("pipette_immersion_failed")
    expert.operation = "release_plunger_in_liquid"
    expert.move(1, high, linear=True, touch=[cap])
    f = expert.base.last_facts
    if not f.pipette_at_source or f.plunger_m >= 0.001:
        raise PlanningFailure("pipette_spring_return_failed")
    expert.move(1, downward(top + [0.135, 0, 0.160]), linear=True)


def _cap_press(cap, distance):
    """Align the two flat blade ends with the measured plane of the thumb cap."""
    pose = cap.pose.sp
    normal = pose.to_transformation_matrix()[:3, 2]
    forward = np.array([1.0, 0.0, 0.0])
    forward -= normal * np.dot(forward, normal)
    forward /= np.linalg.norm(forward)
    rotation = Rotation.from_matrix(np.column_stack((forward, np.cross(-normal, forward), -normal)))
    return sapien.Pose(pose.p + normal * distance, rotation.as_quat(scalar_first=True))


def _dispense(expert):
    s = expert.base.station
    cap = s.chem["pipette_button"]
    expert.operation = "position_over_glass"
    expert.move(0, _tip_pose(expert, _source(expert) + [0, 0, 0.116]), linear=True)
    # A small tilt toward the robot keeps the left forearm clear of the stand.
    rotation = Rotation.from_rotvec(np.array([0.635, -0.772, 0]) * 0.16) * Rotation.from_euler(
        "z", -1.34
    )
    target = s.chuck.pose.sp.p + [0, 0, 0.039]
    expert.move(0, _tip_pose(expert, target, rotation), linear=True)
    high = _cap_press(cap, 0.045)
    first = _cap_press(cap, 0.0060)
    second = _cap_press(cap, 0.0015)
    expert.move(1, high, linear=True)
    if not expert.base.last_facts.tip_over_sample:
        raise PlanningFailure("pipette_not_over_glass")
    for phase, press in (("dispense_first_stop", first), ("dispense_blowout", second)):
        expert.operation = phase
        expert.move(1, press, linear=True, touch=[cap], speed_scale=0.30)
        f = expert.base.last_facts
        in_range = (
            0.004 <= f.plunger_m < 0.0075
            if phase == "dispense_first_stop"
            else f.plunger_m >= 0.0075
        )
        if not (in_range and f.plunger_contact and f.tip_over_sample and f.pipette_held):
            raise PlanningFailure(f"{phase}_not_verified_{f.plunger_m:.5f}m")
    expert.move(1, high, linear=True, touch=[cap])


def _return_to_fork(expert):
    s = expert.base.station
    body = s.objects["pipette"]
    well = _source(expert)
    edge = s.world(s.layout["pipette"]) + [-0.119, 0, 0.089]
    target = expert.base.target_position("pipette") + PIPETTE_TIP_LOCAL
    expert.operation = "clear_dispense_area"
    expert.move(1, downward(well + [0.135, 0, 0.465]), linear=True)
    for point in (
        well + [0, 0, 0.116],
        [edge[0], well[1], edge[2] + 0.007],
        edge,
        target + [-0.058, 0, 0.020],
    ):
        expert.move(0, _tip_pose(expert, point), linear=True)
    expert.operation = "return_pipette"
    expert.payload_contacts[0] = [s.fixtures["pipette"]]
    try:
        for height in (0.020, 0.001):
            expert.move(0, _tip_pose(expert, target + [0, 0, height]), linear=True)
    finally:
        expert.payload_contacts[0] = []
    expert.ease_open(0, 0.42)
    expert.payloads[0] = None
    expert.carried_contents[0] = []
    tcp = expert.agents[0].tcp.pose.sp
    expert.move(0, sapien.Pose(tcp.p - [0.073, 0, 0], tcp.q), linear=True, touch=[body])
    expert.gripper(0, False)
    if not expert.base.last_facts.pipette_returned:
        raise PlanningFailure("pipette_not_supported_by_fork")
    if s.rack_uv:
        from .oven_expert import checked_transit

        checked_transit(
            expert, [_TO_FORK[0], [1.361519, -0.894178, 2.476316, -5.752066, -0.792859, 2.900024]]
        )
    else:
        expert.move(0, downward(s.world([-0.37, -0.31, 1.12])))


def transfer_liquid(expert):
    """Move one dose, requiring the task's own physical evidence at each stage."""
    if not expert.base.task_state.has_substrate_loaded:
        raise PlanningFailure("substrate_must_be_loaded_before_pipetting")
    _take(expert)
    _aspirate(expert)
    if not expert.base.task_state.has_aspirated:
        raise PlanningFailure("pipette_aspiration_not_verified")
    _dispense(expert)
    if not expert.base.task_state.has_dispensed:
        raise PlanningFailure("pipette_dispense_not_verified")
    _return_to_fork(expert)
    if not (
        expert.base.task_state.has_pipette_returned and expert.base.last_facts.pipette_returned
    ):
        raise PlanningFailure("pipette_return_not_verified")
