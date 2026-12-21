"""Open and close the passive FD 56 hinge using an actual left-arm handle grasp."""

import math

import numpy as np
import sapien
from scipy.spatial.transform import Rotation

from .config import OVEN_SCALE
from .planning import PlanningFailure, array, mp, nearest_equivalent_joint_value, sp

# UR7e approach postures for this fixed layout. They select the elbow branch
# which clears the controller. Every transition is collision-checked at runtime.
_CLOSED_APPROACH = [1.21704, -1.71247, 2.05578, -1.02412, 0.80688, 1.16442]
_OPEN_APPROACH = [2.31650, -0.60055, 2.24578, -2.97874, 1.82634, -0.40254]
# MPlib transit waypoints passing the door edge, then the overhead stand.
# End at the empty-arm approach to the glass tray, clear of the door sweep.
_RETURN = [
    [2.316502, -0.60055, 2.245782, -3.428735, 1.526342, -0.402535],
    [2.409709, -0.252896, 1.783513, -2.456346, 0.297132, 0.165511],
    [2.356378, -0.120847, 1.659952, -2.360174, 0.066378, 0.209992],
    [2.014124, 0.224528, 1.463776, -1.955004, -0.309574, 0.321976],
    [1.908229, 0.285745, 1.433429, -1.841827, -0.373231, 0.353502],
    [1.691109, 0.356284, 1.403368, -1.615453, -0.451979, 0.420982],
    [1.224229, 0.355258, 1.411017, -1.130854, -0.507374, 0.584697],
    [1.15355, -0.043564, 1.518154, -1.002793, -0.333408, 0.734406],
    [1.214936, -2.177536, 2.18006, -0.891134, 0.803482, 1.32567],
]


def _grasp(station, angle, opening):
    # Local +Z of the tool faces the door at a downward inclination.
    hinge = station.drying_oven.pose.sp * sapien.Pose(np.array([0.28, -0.2195, 0]) * OVEN_SCALE)
    swing = sapien.Pose(q=[math.cos(angle / 2), 0, 0, math.sin(angle / 2)])
    direction = Rotation.from_matrix([[0, -1, 0], [0, 0, 1], [-1, 0, 0]]) * Rotation.from_euler(
        "y", 40, degrees=True
    )
    # On the closing stroke the finger pads engage the outer lip, so
    # the inner knuckle stays clear of the handle under compression.
    center = np.array([-0.52, (0.2195 - (0.327 if opening else 0.347)), 0.31])
    return hinge * swing * sapien.Pose(center * OVEN_SCALE, direction.as_quat(scalar_first=True))


def _plan(expert, touch=(), arm=0):
    planner = expert.planner(arm, touch=touch)
    q = np.clip(array(expert.agents[arm].robot.get_qpos())[0], *planner.joint_limits.T)
    planner.robot.set_qpos(q, True)
    return planner, q


def _check(planner, start, end):
    count = max(1, math.ceil(np.max(np.abs(end - start)) / 0.012))
    for fraction in np.linspace(0, 1, count + 1)[1:]:
        planner.planning_world.set_qpos_all(start + fraction * (end - start))
        if planner.planning_world.is_state_colliding():
            pairs = [(c.link_name1, c.link_name2) for c in planner.planning_world.check_collision()]
            raise PlanningFailure(f"joint_transit_collision {pairs}")


def checked_transit(expert, goals, *, connect=False, arm=0):
    dt = expert.base.control_timestep
    for target in goals:
        planner, q = _plan(expert, arm=arm)
        group = planner.move_group_joint_indices
        start = q[group]
        target = np.asarray(target)
        if start.shape != target.shape:
            raise PlanningFailure("oven_approach_requires_ur_arm")
        if np.max(np.abs(target - start)) < 0.003:
            continue
        if connect:
            full = q.copy()
            full[group] = target
            result = planner.plan_qpos([full], q, time_step=dt, planning_time=5.0)
            if result["status"] != "Success":
                raise PlanningFailure("oven_approach " + result["status"])
            times, positions = result["time"], result["position"]
            connect = False
        else:
            n = max(2, math.ceil(np.max(np.abs(target - start)) / 0.018))
            times, positions, *_ = planner.TOPP(np.linspace(start, target, n + 1), dt)
        ticks = np.arange(0, times[-1] + dt, dt)
        path = np.stack([np.interp(ticks, times, row) for row in positions.T], axis=1)
        prev = start
        for row in path:
            _check(planner, prev, row)
            prev = row
        for row in path:
            expert.targets[arm] = row
            expert.step()
        expert.hold(0.15)


def _swing(expert, opening):
    station = expert.base.station
    handle = station.chem["drying_oven"]["links"]["door_handle"]
    arm = expert.agents[0]
    origin = expert.base.last_facts.oven_door_angle
    expert.move(0, _grasp(station, origin, opening), linear=True, touch=[handle])
    expert.gripper(0, True)
    if not arm.is_grasping(handle, min_force=0.02).item():
        raise PlanningFailure("oven_handle_missed")
    goal = 1.12 if opening else 0.004
    # Guide only the robot, never the door. Rebuild the planning world at each
    # control interval to keep door, panel and handle contacts up to date.
    # At least seven seconds per stroke and enough samples to bound the
    # incremental wrist rotation at lower controller frequencies.
    ticks = max(140, math.ceil(7 * expert.base.control_freq))
    for i in range(1, ticks + 1):
        angle = origin + (goal - origin) * (0.5 - 0.5 * math.cos(math.pi * i / ticks))
        pose = _grasp(station, angle, opening)
        planner, q = _plan(expert, [handle])
        group = planner.move_group_joint_indices
        mask = np.ones(len(q), bool)
        mask[group] = False
        raw = q.copy()
        raw[group] = expert.targets[0]
        sol, ok, _ = planner.pinocchio_model.compute_IK_CLIK(
            planner.link_name_2_idx[planner.move_group],
            mp(sp(arm.robot.pose).inv() * pose),
            raw,
            mask,
        )
        if not ok or not planner.wrap_joint_limit(sol):
            raise PlanningFailure("oven_arc_ik")
        for j in group:
            sol[j] = nearest_equivalent_joint_value(sol[j], raw[j], planner.joint_limits[j])
        if np.max(np.abs(sol[group] - raw[group])) > 0.08:
            raise PlanningFailure("oven_arc_joint_jump")
        _check(planner, q[group], sol[group])
        expert.targets[0] = sol[group]
        expert.step()
        if abs(expert.base.last_facts.oven_door_angle - angle) > 0.07:
            raise PlanningFailure("oven_door_not_following")
        if not arm.is_grasping(handle, min_force=0.02).item():
            raise PlanningFailure("oven_handle_slipped")
    expert.hold(0.25)
    expert.ease_open(0, 0.44)
    angle = expert.base.last_facts.oven_door_angle
    if abs(angle - goal) > 0.03:
        raise PlanningFailure("oven_door_off_target")
    pose = _grasp(station, angle, opening)
    pose.p = pose.p + 0.072 * np.array([math.sin(angle), -math.cos(angle), 0.0])
    expert.move(0, pose, linear=True, touch=[handle])


def open_oven(expert):
    f = expert.base.last_facts
    if f.oven_running or not f.oven_door_closed:
        raise PlanningFailure("oven_not_ready_for_opening")
    expert.operation = "reopen_dryer" if f.oven_process_complete else "open_dryer"
    expert.grippers[0] = 0.48
    expert.hold(0.35)
    checked_transit(
        expert,
        [_CLOSED_APPROACH],
        connect=not (expert.base.film_line or expert.base.station.rack_uv),
    )
    _swing(expert, True)
    checked_transit(expert, _RETURN)
    if not expert.base.last_facts.oven_door_open:
        raise PlanningFailure("oven_door_drifted_after_opening")


def close_oven(expert):
    f = expert.base.last_facts
    if f.oven_running or not f.oven_door_open:
        raise PlanningFailure("oven_not_ready_for_closing")
    expert.operation = "close_dryer" if f.oven_sample_loaded else "park_dryer"
    expert.grippers[0] = 0.44
    expert.hold(0.35)
    checked_transit(
        expert, [_RETURN[-1]], connect=not (expert.base.film_line or expert.base.station.rack_uv)
    )
    checked_transit(expert, [*reversed(_RETURN[:-1]), _OPEN_APPROACH])
    _swing(expert, False)
    if not expert.base.last_facts.oven_door_closed:
        raise PlanningFailure("oven_door_drifted_after_closing")
