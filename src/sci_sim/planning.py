"""Sequential dual-arm MPlib expert with contact-based execution.

Each arm plans while the other holds its measured joint targets. The other arm,
all fixtures, the floor and instrument links are exact FCL collision objects.
Only named task contacts are allowed. Object poses are never teleported during
execution: attachment is a planning collision model, not a physics constraint.
"""
import math
import signal
from contextlib import contextmanager
from copy import deepcopy
from pathlib import Path

import mplib
import numpy as np
import sapien
from scipy.spatial.transform import Rotation, Slerp

from .collision import collision_object
from .env import array, xyz
from .scene import CENTRIFUGE_OPEN_ANGLE


class PlanningFailure(RuntimeError):
    pass


class EpisodeComplete(Exception):
    """Stop at the first successful terminal transition (no post-done frames)."""


@contextmanager
def planning_deadline(seconds=30):
    """Bound iterative IK and path planning in the Linux collector process."""
    def expired(signum, frame):
        raise PlanningFailure(f"planning_timeout_{seconds}s")
    previous = signal.signal(signal.SIGALRM, expired)
    signal.setitimer(signal.ITIMER_REAL, seconds)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)


def sp(pose):
    return sapien.Pose(array(pose.p)[0], array(pose.q)[0])


def mp(pose):
    return mplib.Pose(p=pose.p, q=pose.q)


def downward(point):
    # TCP +Z is the approach direction; fingers close along local Y.
    return sapien.Pose(point, [0, 1, 0, 0])


def nearest_equivalent_joint_value(value, reference, limits):
    """Choose the closest 2π-equivalent joint value inside its limits."""
    period = 2 * math.pi
    lower, upper = limits
    first = math.ceil((lower - value) / period)
    last = math.floor((upper - value) / period)
    if first > last:
        return value
    turns = int(np.clip(round((reference - value) / period), first, last))
    return value + turns * period


def straight_transit(planner, qpos, goals, dt):
    """Test short joint-space connections before falling back to sampled planning.

    Each segment includes the other three arms and both benches. Densify to
    the same 0.012 rad bound used for the oven trajectory.
    """
    group = planner.move_group_joint_indices
    start = qpos[group]
    for candidate in goals:
        goal = np.asarray(candidate)[group]
        distance = np.max(np.abs(goal - start))
        if distance < 1e-4:
            continue
        count = max(4, math.ceil(distance / .012))
        path = np.linspace(start, goal, count + 1)
        for q in path:
            planner.planning_world.set_qpos_all(q)
            if planner.planning_world.is_state_colliding():
                break
        else:
            times, position, *_ = planner.TOPP(path, dt)
            if len(times) > 1:
                return {"status": "Success", "time": times, "position": position}
    planner.robot.set_qpos(qpos, True)
    return None


def cartesian_path(planner, goal, qpos, dt):
    """Masked Cartesian IK with dense collision checks and TOPP time scaling."""
    model = planner.pinocchio_model
    link = planner.link_name_2_idx[planner.move_group]
    group = planner.move_group_joint_indices
    mask = np.ones(len(qpos), dtype=bool)
    mask[group] = False
    model.compute_forward_kinematics(qpos)
    start = model.get_link_pose(link).to_transformation_matrix()
    end = goal.to_transformation_matrix()
    rotation = Rotation.from_matrix(np.stack([start[:3, :3], end[:3, :3]]))
    angle = (rotation[1]*rotation[0].inv()).magnitude()
    distance = np.linalg.norm(end[:3, 3]-start[:3, 3])
    count = max(2, math.ceil(distance/.004), math.ceil(angle/.03))
    slerp = Slerp([0, 1], rotation)
    path = [qpos[group].copy()]
    previous = qpos.copy()
    for alpha in np.linspace(0, 1, count+1)[1:]:
        target = np.eye(4)
        target[:3, :3] = slerp(alpha).as_matrix()
        target[:3, 3] = (1-alpha)*start[:3, 3]+alpha*end[:3, 3]
        solution, success, _ = model.compute_IK_CLIK(link, mplib.Pose(target), previous, mask)
        if not success or not planner.wrap_joint_limit(solution):
            return {'status': 'Cartesian IK failed'}
        wrap_mask = planner.equiv_joint_mask | (
            np.diff(planner.joint_limits, axis=1)[:, 0] >= 2 * np.pi - 1e-5
        )
        for j in np.flatnonzero(wrap_mask):
            solution[j] = nearest_equivalent_joint_value(
                solution[j], previous[j], planner.joint_limits[j]
            )
        if np.max(np.abs(solution[group]-previous[group])) > .5:
            delta = np.round(solution[group]-previous[group], 3).tolist()
            limits = planner.joint_limits[group].round(3).tolist()
            wrapped = wrap_mask[group].tolist()
            names = [planner.user_joint_names[j] for j in group]
            states = np.round(np.column_stack((previous[group], solution[group])), 3).tolist()
            return {'status': f'Cartesian IK discontinuity {delta} rad; joints={names}; states={states}; wrap={wrapped}; limits={limits}'}
        checks = max(1, math.ceil(np.max(np.abs(solution[group]-previous[group]))/.015))
        for beta in np.linspace(0, 1, checks+1)[1:]:
            point = (1-beta)*previous+beta*solution
            planner.planning_world.set_qpos_all(point[group])
            if planner.planning_world.is_state_colliding():
                collisions = planner.planning_world.check_collision()
                details = [(item.link_name1, item.link_name2) for item in collisions]
                return {'status': f'Cartesian collision: {details}'}
            path.append(point[group].copy())
        previous = solution
    times, positions, velocity, acceleration, duration = planner.TOPP(np.array(path), dt)
    return {'status': 'Success', 'time': times, 'position': positions}


class DualArmExpert:
    OPEN = 0.0
    CLOSED = 0.80

    def __init__(self, env, observation, recorder=None, render=False, seed=0):
        self.env = env
        self.base = env.unwrapped
        self.obs = observation
        self.record = recorder
        self.render = render
        self.agents = self.base.active_agents
        self.keys = list(self.base.agent.agents_dict)
        self.indices = []
        self.targets = []
        self.grippers = [self.OPEN, self.OPEN]
        self.payloads = [None, None]
        self.carrying_glass = None
        self.carried_contents = [[], []]
        self.payload_contacts = [[], []]
        self.steps = 0
        self.stop_on_success = True
        # Idle arms on a connected bench must hold a fixed reference, not
        # integrate their own tracking error over thousands of control ticks.
        self.stationary = self.base.hold_action() if self.base.film_line else {}
        mplib.set_global_seed(seed)
        for agent in self.agents:
            names = [j.name for j in agent.robot.get_active_joints()]
            ids = [names.index(n) for n in agent.arm_joint_names]
            self.indices.append(ids)
            self.targets.append(array(agent.robot.get_qpos())[0, ids].copy())

    def action(self):
        result = {}
        for i, (key, agent) in enumerate(self.base.agent.agents_dict.items()):
            active = i - self.base.active_index * 2
            if active in (0, 1):
                result[key] = np.r_[self.targets[active], self.grippers[active]].astype(np.float32)
            elif key in self.stationary:
                result[key] = self.stationary[key]
            else:
                names = [j.name for j in agent.robot.get_active_joints()]
                ids = [names.index(n) for n in agent.arm_joint_names]
                result[key] = np.r_[array(agent.robot.get_qpos())[0, ids], 0].astype(np.float32)
        return result

    def step(self):
        if self.steps >= self.base.lab_config.max_steps:
            raise PlanningFailure("episode_horizon")
        action = self.action()
        before = deepcopy(self.obs) if self.record else self.obs
        self.obs, reward, terminated, truncated, info = self.env.step(action)
        self.steps += 1
        if self.record:
            self.record(before, action, reward, terminated, truncated, info)
        if self.render:
            self.base.render_human()
        if self.base.task_state.success and self.stop_on_success:
            raise EpisodeComplete()
        if self.base.task_state.failed:
            raise PlanningFailure(self.base.task_state.failure_reason)
        if self.carrying_glass is not None:
            facts = self.base.last_facts
            if not facts.edge_grasp or facts.edge_arm != self.carrying_glass:
                raise PlanningFailure(f"{self.operation}: glass_edge_contact_lost_at_{self.steps}")
        if bool(array(truncated).any()) and not self.base.task_state.success:
            raise PlanningFailure("time_limit")
        if bool(array(terminated).any()) and not self.base.task_state.success:
            raise PlanningFailure("terminated_without_success")

    def hold(self, seconds):
        for _ in range(math.ceil(seconds * self.base.control_freq)):
            if self.base.task_state.success:
                return
            self.step()

    def gripper(self, arm, closed):
        self.grippers[arm] = self.CLOSED if closed else self.OPEN
        self.hold(.65)

    def ease_open(self, arm, opening, ticks=18):
        """Unload the finger pads before retracting beside a close-fitting guide."""
        robot = self.agents[arm].robot
        names = [joint.name for joint in robot.get_active_joints()]
        start = float(robot.get_qpos()[0, names.index("left_outer_knuckle_joint")])
        for value in np.linspace(start, opening, ticks + 1)[1:]:
            self.grippers[arm] = float(value)
            self.step()
        self.hold(.4)

    def planner(self, arm, touch=(), clearance=(), speed_scale=1.0):
        agent = self.agents[arm]
        batch = getattr(self.base.station, "batch", None)
        if batch and (self.payloads[arm] is batch.rack or self.payloads[arm] is batch.beaker):
            speed_scale *= batch.carry_scale
        planner = mplib.Planner(
            urdf=agent.urdf_path, srdf=str(Path(agent.urdf_path).with_suffix(".srdf")),
            move_group=agent.ee_link_name,
            user_link_names=[link.name for link in agent.robot.get_links()],
            user_joint_names=[joint.name for joint in agent.robot.get_active_joints()],
            joint_vel_limits=np.full(len(agent.arm_joint_names), .45 * speed_scale),
            joint_acc_limits=np.full(len(agent.arm_joint_names), .8 * speed_scale))
        # MPlib 0.2.1 attached-body poses omit the articulation's world base offset.
        # Express the entire planning world in this arm's base frame consistently.
        world_to_base = sp(agent.robot.pose).inv()
        payload = self.payloads[arm]
        wrappers = list(self.base.scene.actors.values())
        for articulation in self.base.scene.articulations.values():
            if articulation is not agent.robot:
                wrappers.extend(articulation.get_links())
        ossila_lid_links = set()
        if payload is self.base.station.lid and self.base.task_name == "spin_coating":
            # The instrument loader disables self collisions. Do not re-enable
            # lid-versus-body collisions in MPlib while carrying its lid.
            ossila_lid_links = {id(link) for link in self.base.station.chem["links"].values()}
        object_names = {}
        planner_excluded = tuple(self.base.station.socket_actors)
        for obstacle_index, wrapper in enumerate(wrappers):
            if wrapper is payload or any(wrapper is obj for obj in self.carried_contents[arm]):
                continue
            # Precision plate sockets are intentional insertion geometry.  They
            # remain real PhysX colliders for settling and per-well contact
            # diagnostics, but treating every thin socket wall as a hard FCL
            # obstacle makes the carried plate itself impossible to place: the
            # expected plate/socket overlap is then reported as an IK collision.
            if any(wrapper is socket for socket in planner_excluded):
                continue
            if id(wrapper) in ossila_lid_links:
                continue
            if payload is self.base.station.lid and wrapper is self.base.station.lever:
                continue
            if payload is self.base.station.lid and wrapper is self.base.station.knob:
                continue  # Child knob travels with the lid; included in its payload bound below.
            # Single CPU scene: _bodies[0] is the underlying SAPIEN Physx component.
            fcl = collision_object(wrapper._bodies[0], f"obstacle_{obstacle_index}_{wrapper.name}",
                                   box_margin=.005 if any(wrapper is obj for obj in clearance) else 0.)
            if fcl is None:
                continue
            fcl = mplib.collision_detection.fcl.FCLObject(
                fcl.name, mp(world_to_base) * fcl.pose, fcl.shapes, fcl.shape_poses)
            planner.planning_world.add_object(fcl)
            object_names[id(wrapper)] = fcl.name
            if any(wrapper is obj for obj in touch):
                finger_links = [
                    "left_inner_finger_pad",
                    "right_inner_finger_pad",
                    "left_inner_finger",
                    "right_inner_finger",
                ]
                if (
                    self.base.task_name == "centrifuge"
                    and any(wrapper is button for button in self.base.station.buttons.values())
                ):
                    finger_links.extend(("left_inner_knuckle", "right_inner_knuckle"))
                for finger in finger_links:
                    planner.acm.set_entry(finger, fcl.name, True)
            if wrapper is self.base.station.furniture[1]:
                for link in ("base_link", "base_link_inertia", "base", "link_base", "panda_link0"):
                    if link in planner.user_link_names:
                        planner.acm.set_entry(link, fcl.name, True)
        if payload is not None:
            parts = [payload, *self.carried_contents[arm]]
            if payload is self.base.station.lid and self.base.station.lever is not None:
                parts.append(self.base.station.lever)
            if payload is self.base.station.lid and self.base.station.knob is not None:
                parts.append(self.base.station.knob)
            if payload is self.base.station.lid and self.base.task_name == "spin_coating":
                parts.extend(self.base.station.chem["links"][name] for name in
                             ("lid_handle", "lid_hinge_screws", "lid_glass", "lid_marker", "lid_magnet"))
            names = []
            tcp_inverse = mp(sp(agent.tcp.pose).inv())
            for part in parts:
                geometry = collision_object(part._bodies[0], 'payload')
                if geometry is None:
                    raise PlanningFailure('payload_has_no_collision_geometry')
                for shape, local in zip(geometry.shapes, geometry.shape_poses):
                    name = f'attached_{len(names)}'
                    relative = tcp_inverse * geometry.pose * local
                    planner.update_attached_object(shape.get_collision_geometry(), relative, name=name)
                    for other in names:
                        planner.acm.set_entry(name, other, True)  # Same compound rigid payload.
                    names.append(name)
                    for link in planner.user_link_names:
                        if link.startswith(('left_', 'right_', 'robotiq_')):
                            planner.acm.set_entry(name, link, True)
                    for obj in self.payload_contacts[arm]:
                        if id(obj) in object_names:
                            planner.acm.set_entry(name, object_names[id(obj)], True)
        return planner

    def move(self, arm, pose, linear=False, touch=(), center_wrist=False, cartesian_after=(), clearance=(), preview_carried=(), speed_scale=1.0):
        print(f'move step={self.steps} arm={arm} linear={linear} xyz={pose.p.tolist()}', flush=True)
        planner = self.planner(arm, touch, clearance, speed_scale)
        planning_pose = sp(self.agents[arm].robot.pose).inv() * pose
        qpos = array(self.agents[arm].robot.get_qpos())[0]
        # PhysX linkage constraints can leave passive fingers microradians beyond
        # URDF limits; plan from the closest legal state, keeping arm joints intact.
        qpos = np.clip(qpos, planner.joint_limits[:, 0], planner.joint_limits[:, 1])
        planner.robot.set_qpos(qpos, True)
        initial_collisions = planner.planning_world.check_collision()
        if initial_collisions:
            print('initial collisions', [(c.link_name1, c.link_name2) for c in initial_collisions], flush=True)
        # Finger joints are not part of the arm move group. Keep them fixed in IK.
        with planning_deadline(60 if cartesian_after else 30):
            if linear:
                result = cartesian_path(planner, mp(planning_pose), qpos, self.base.control_timestep)
            else:
                mask = np.ones(len(qpos), dtype=bool)
                mask[self.indices[arm]] = False
                status, goals = planner.IK(mp(planning_pose), qpos, mask=mask,
                                           return_closest=False, n_init_qpos=40)
                if status == 'Success':
                    goals = np.asarray(goals)
                    wrap_mask = planner.equiv_joint_mask | (
                        np.diff(planner.joint_limits, axis=1)[:, 0] >= 2 * np.pi - 1e-5
                    )
                    for j in np.flatnonzero(wrap_mask):
                        goals[:, j] = [
                            nearest_equivalent_joint_value(value, qpos[j], planner.joint_limits[j])
                            for value in goals[:, j]
                        ]
                    if center_wrist and 'wrist_3_joint' in planner.user_joint_names:
                        j = planner.user_joint_names.index('wrist_3_joint')
                        goals[:, j] = (goals[:, j]+np.pi) % (2*np.pi)-np.pi
                    # Keep the outward-facing UR shoulder/elbow branch through
                    # lid arcs. The coating bench needs alternate elbow branches
                    # for the fixed oven shelf. Keep full collision checks for each.
                    if (
                        "elbow_joint" in planner.user_joint_names
                        and self.base.task_name != "spin_coating"
                        and not (self.base.station.rack_uv and arm == 0)
                    ):
                        elbow = planner.user_joint_names.index('elbow_joint')
                        pan = planner.user_joint_names.index('shoulder_pan_joint')
                        lift = planner.user_joint_names.index('shoulder_lift_joint')
                        positive = goals[(goals[:, elbow] > .02) &
                                         (goals[:, pan] > -.5) & (goals[:, pan] < 3.) &
                                         (goals[:, lift] > -2.8) & (goals[:, lift] < 1.5)]
                        if len(positive):
                            goals = positive
                        elif not self.base.station.rack_uv:
                            status = 'IK has no stand-clear UR branch'
                    goals = sorted(goals, key=lambda q: np.linalg.norm(q-qpos))
                    if cartesian_after:
                        # Preview robot reach after pickup without leaving the
                        # picked objects frozen at their initial table poses.
                        # Actual loaded moves still attach their full geometry.
                        carried_names = [name for name in planner.planning_world.get_object_names()
                            if any(name.endswith('_'+obj.name) for obj in preview_carried)]
                        carried_objects = [planner.planning_world.get_object(name) for name in carried_names]
                        def restore_preview_objects():
                            for obj in carried_objects:
                                if not planner.planning_world.has_object(obj.name):
                                    planner.planning_world.add_object(obj)
                        reachable = []
                        rejected = {}
                        for candidate in goals:
                            restore_preview_objects()
                            trial = candidate.copy()
                            for waypoint_index, waypoint in enumerate(cartesian_after):
                                if waypoint_index == 1:
                                    for name in carried_names:
                                        planner.planning_world.remove_object(name)
                                preview = cartesian_path(planner,
                                    mp(sp(self.agents[arm].robot.pose).inv()*waypoint),
                                    trial, self.base.control_timestep)
                                if preview['status'] != 'Success':
                                    key = f"{waypoint_index}:{preview['status']}"
                                    rejected[key] = rejected.get(key, 0)+1
                                    break
                                trial[planner.move_group_joint_indices] = preview['position'][-1]
                            else:
                                reachable.append(candidate)
                                if len(reachable) == 3:
                                    break
                        restore_preview_objects()
                        goals = reachable
                        planner.planning_world.set_qpos_all(qpos[planner.move_group_joint_indices])
                        if not goals:
                            status = f'IK has no collision-free continuation: {rejected}'
                    goals = goals[:3]
                result = None
                if status == "Success" and (self.base.film_line or self.base.station.rack_uv):
                    result = straight_transit(planner, qpos, goals, self.base.control_timestep)
                if result is None:
                    result = (planner.plan_qpos(goals, qpos,
                              time_step=self.base.control_timestep, planning_time=5.0)
                              if status == 'Success' else {'status': status})
                if result['status'] != 'Success':
                    # A closest IK branch can be disconnected by the stand.
                    # Allow RRT to connect another collision-free IK solution.
                    if status == 'Success':
                        result = planner.plan_qpos(goals, qpos, time_step=self.base.control_timestep,
                                                   planning_time=10.)
        if result["status"] != "Success":
            collisions = planner.planning_world.check_collision()
            details = [(c.link_name1, c.link_name2) for c in collisions]
            raise PlanningFailure(f"arm{arm}: {result['status']}; collisions={details}; qpos={qpos.tolist()}")
        positions = np.asarray(result["position"])
        times = np.asarray(result["time"])
        if len(positions) < 2:
            raise PlanningFailure("planner_returned_empty_or_single_sample_path")
        # TOPPRA times need not be exact control ticks. Resample onto simulation time.
        ticks = np.arange(0, float(times[-1]) + self.base.control_timestep,
                          self.base.control_timestep)
        path = np.stack([np.interp(ticks, times, positions[:, j])
                         for j in range(positions.shape[1])], axis=1)
        group_names = [planner.user_joint_names[i] for i in planner.move_group_joint_indices]
        reorder = [group_names.index(n) for n in self.agents[arm].arm_joint_names]
        for row in path:
            self.targets[arm] = row[reorder]
            self.step()
        self.hold(.15)
        error = np.linalg.norm(xyz(self.agents[arm].tcp) - pose.p)
        if error > .018:
            for contact in self.base.scene.get_contacts():
                force = np.linalg.norm(sum((p.impulse for p in contact.points), np.zeros(3)))/self.base.scene.px.timestep
                if force > .1:
                    print('tracking contact', [b.entity.name for b in contact.bodies], float(force), flush=True)
            raise PlanningFailure(f"arm{arm}: tracking_error_{error:.3f}m")
        payload = self.payloads[arm]
        lids = [self.base.station.lid]
        if self.base.station.flash is not None:
            lids.append(self.base.station.flash.lid)
        if self.base.station.dryer is not None:
            lids.append(self.base.station.dryer.lid)
        if payload is not None and all(payload is not lid for lid in lids):
            if not bool(self.agents[arm].is_grasping(payload, min_force=.02).item()):
                raise PlanningFailure(f"arm{arm}: grasp_lost")

        return path[:, reorder].copy()

    def retrace(self, arm, forward_path):
        """Retrace an empty-arm approach after checking the changed scene."""
        if self.payloads[arm] is not None:
            raise PlanningFailure("retrace_requires_empty_gripper")
        planner = self.planner(arm)
        qpos = array(self.agents[arm].robot.get_qpos())[0]
        previous = qpos[self.indices[arm]].copy()
        reverse = np.asarray(forward_path)[::-1]
        if np.max(np.abs(reverse[0]-previous)) > .12:
            raise PlanningFailure("retrace_start_joint_mismatch")
        for row in reverse:
            count = max(1, math.ceil(np.max(np.abs(row-previous))/.012))
            for alpha in np.linspace(0, 1, count+1)[1:]:
                full = qpos.copy()
                full[self.indices[arm]] = previous + alpha*(row-previous)
                planner.robot.set_qpos(full, True)
                if planner.planning_world.is_state_colliding():
                    raise PlanningFailure("retrace_collision_in_updated_scene: " + str(
                        [(c.link_name1,c.link_name2) for c in planner.planning_world.check_collision()]))
            previous = row
        for row in reverse:
            self.targets[arm] = row.copy()
            self.step()
        self.hold(.2)

    def pick(self, name, arm=0):
        s = self.base.station
        obj = s.objects[name]
        offsets = {
            "plate": [0, 0, .008], "slide_rack": [0, .025, .028],
            # Pinch a real three-piece ChemLab side handle rather than the
            # old invisible center rail.  The sign is selected below so each
            # arm approaches the handle on its own side of the basket.
            "basket": [.14855, 0, .0797], "substrate": [0, 0, .001],
            # The cover handle is above the seated cover plate.  .018 m puts
            # the UR7e fingertips on its top surface and produces mostly
            # vertical contact forces; .030 m aligns the fingers with the
            # handle sides for an actual pinch grasp.
            "pipette": [0, 0, 0], "cover": [0, 0, .030],
        }
        offset = np.array(offsets.get(name, [0, 0, .018]))
        if name == "basket":
            offset[0] = -.14855 if arm == 0 else .14855
        target = downward(xyz(obj) + offset)
        self.gripper(arm, False)
        self.move(arm, sapien.Pose(target.p + [0, 0, .16], target.q))
        touch = [obj]
        if name == "cover" and self.base.task_name == "slide_cleaning":
            touch.append(s.chem["links"]["rim"])
        elif name == "basket" and self.base.task_name == "slide_cleaning":
            touch.extend((s.chem["links"]["tank"], s.chem["links"]["rim"]))
        self.move(arm, target, linear=True, touch=touch)
        self.gripper(arm, True)
        if not bool(self.agents[arm].is_grasping(obj, min_force=.02).item()):
            raise PlanningFailure(f"{name}: grasp_not_established")
        self.payloads[arm] = obj
        self.payload_contacts[arm] = [s.fixtures["source_rack"]]
        if name == "pipette" and self.base.task_name == "spin_coating":
            self.payload_contacts[arm] = [s.fixtures["pipette_stand"]]
        if name == "cover" and self.base.task_name == "slide_cleaning":
            self.payload_contacts[arm] = [s.chem["links"]["rim"]]
        if name == "basket" and self.base.task_name == "slide_cleaning":
            self.payload_contacts[arm].extend((s.chem["links"]["tank"], s.chem["links"]["rim"]))
        if name == "basket":
            self.payload_contacts[arm].append(s.objects["slide_rack"])
        if name == "slide_rack" and self.base.task_name == "slide_cleaning":
            self.payload_contacts[arm].append(s.basket)
        if name == "substrate" and self.base.task_name == "spin_coating":
            self.payload_contacts[arm].append(s.chem["links"]["chuck"])
        self.move(arm, sapien.Pose(target.p + [0, 0, .18], target.q), linear=True)
        self.payload_contacts[arm] = []
        return offset

    def place(self, name, target, arm=0, support=None):
        s = self.base.station
        obj = s.objects[name]
        # Preserve the measured object-to-TCP transform rather than an idealized grasp.
        object_to_tcp = sp(obj.pose).inv() * sp(self.agents[arm].tcp.pose)
        target_pose = target if isinstance(target, sapien.Pose) else sapien.Pose(target)
        goal = target_pose * object_to_tcp
        if self.base.task_name == "centrifuge":
            # Both sockets are inclined. Put the jaws along the tangent of
            # the rotor, leaving the downhill knuckle clear of the rim.
            yaw = math.pi / 2 if name == "sample" else -math.pi / 2
            target_pose = target_pose * sapien.Pose(q=[math.cos(yaw/2), 0, 0, math.sin(yaw/2)])
            goal = target_pose * object_to_tcp
        clearance = .06 if name in ('plate', 'substrate') else .15
        centrifuge_axis = target_pose.to_transformation_matrix()[:3, 2]
        approach_vector = centrifuge_axis * .065 if self.base.task_name == 'centrifuge' else np.array([0, 0, clearance])
        if self.base.task_name == 'centrifuge':
            # Route the tube around the front of the open centrifuge, then
            # approach the rotor from above. A direct rack-to-slot plan runs
            # through the open lid and the central stand after the layout shift.
            current_tcp = sp(self.agents[arm].tcp.pose)
            front_clearance = s.instrument_point([0, -.40, .65])
            self.move(arm, sapien.Pose(front_clearance, current_tcp.q))
            self.move(arm, sapien.Pose(goal.p + [0, 0, .45], goal.q))
        self.move(arm, sapien.Pose(goal.p + approach_vector, goal.q), linear=name == 'plate')
        if self.base.task_name == 'centrifuge':
            # A tube can settle within the compliant fingers during transfer.
            # Re-estimate its grasp before entering the close-fitting rotor well.
            relative = sp(obj.pose).inv() * sp(self.agents[arm].tcp.pose)
            goal = target_pose * relative
            approach_vector = target_pose.to_transformation_matrix()[:3, 2] * .065
            refined_approach = sapien.Pose(goal.p + approach_vector, goal.q)
            if np.linalg.norm(xyz(self.agents[arm].tcp) - refined_approach.p) > .002:
                self.move(arm, refined_approach, linear=True, touch=[obj, s.rotor])
            relative = sp(obj.pose).inv() * sp(self.agents[arm].tcp.pose)
            goal = target_pose * relative
        if support is None:
            support = (
                s.fixtures["target_rack"] if self.base.task_name == "mix_transfer"
                else s.rotor if self.base.task_name == "centrifuge" and s.rotor is not None
                else s.basket if name == "slide_rack" and self.base.task_name == "slide_cleaning"
                else s.chem["links"]["chuck"] if name == "substrate" and self.base.task_name == "spin_coating"
                else s.machine.get_links()[0]
            )
        self.payload_contacts[arm] = [support]
        insertion_touch = (
            [obj, s.rotor]
            if self.base.task_name == 'centrifuge' and s.rotor is not None
            else [obj]
        )
        # Engage the tube tip with the measured well axis, then release it to
        # settle under gravity instead of forcing the full barrel to the bottom.
        release_pose = (
            target_pose * sapien.Pose([0, 0, .002])
            if self.base.task_name == "centrifuge"
            # Precision sockets should receive the plate after the gripper is
            # open.  Releasing 24 mm above the nominal seat avoids transmitting
            # socket-wall reaction forces through the fingers, then lets the
            # tapered walls guide the plate into the real 96-well contact. A
            # 6 mm drop is enough clearance for the fingers while reducing
            # lateral energy at the first wall contact.
            else target_pose * sapien.Pose([0, 0, .006])
            if name == "plate" and self.base.station.plate_alignment_mode == "per_well"
            else target_pose
        )
        relative = sp(obj.pose).inv() * sp(self.agents[arm].tcp.pose)
        release_goal = release_pose * relative
        self.move(
            arm,
            release_goal,
            linear=self.base.task_name in ("centrifuge", "mix_transfer", "thermal_cycler"),
            touch=[*insertion_touch, support],
        )
        if name == "plate" and self.base.station.plate_alignment_mode == "per_well":
            # Once released, let the plate fall without the opening fingers
            # scraping its rim and injecting lateral momentum.  The plate was
            # collidable with the fingers during grasp; apply this one-way
            # handoff filter before the open command so the finger motion
            # itself cannot kick the plate sideways.
            for shape in obj._bodies[0].collision_shapes:
                groups = shape.get_collision_groups()
                groups[2] |= 1 << 22
                shape.set_collision_groups(groups)
            # The imported lid/knob collision envelope is intentionally
            # conservative.  Once the plate has seated, keep its pose driven
            # by the socket bed rather than letting that envelope drag it
            # during the lid-closing arc.
            for collider in (self.base.station.lid,
                             self.base.station.lever,
                             self.base.station.knob):
                if collider is None:
                    continue
                for shape in collider._bodies[0].collision_shapes:
                    groups = shape.get_collision_groups()
                    groups[2] |= 1 << 23
                    shape.set_collision_groups(groups)
            for shape in obj._bodies[0].collision_shapes:
                groups = shape.get_collision_groups()
                groups[2] |= 1 << 23
                shape.set_collision_groups(groups)
        if self.base.task_name == "centrifuge":
            self.ease_open(arm, .46)
        else:
            self.gripper(arm, False)
        self.payloads[arm] = None
        self.payload_contacts[arm] = []
        if name == "plate" and self.base.station.plate_alignment_mode == "per_well":
            # Do not sweep a precomputed retreat through the newly seated
            # plate.  Let the socket bed settle it, then let the next planned
            # operation move the empty arm away from the insertion region.
            self.hold(.4)
            # The socket bed is the physical support after release.  Freeze
            # the already-settled plate for the remainder of this benchmark
            # phase so the later lid/knob motions cannot inject numerical
            # lateral impulses into a thin, low-clearance contact stack.
            # Contact manifolds remain active and are still used by the
            # per-well diagnostics.
            alignment = self.base._measure_plate_alignment(s, obj)
            if not alignment["plate_aligned"]:
                raise PlanningFailure(
                    "plate_socket_settle_failed_"
                    f"matched={alignment['matched_well_count']} "
                    f"contacts={alignment['socket_contact_count']}"
                )
            s.plate_seated = True
            s.plate_seated_contact_count = alignment["socket_contact_count"]
            s.plate_seated_wrong_contact_count = alignment["wrong_socket_contact_count"]
            obj._bodies[0].set_kinematic(True)
        else:
            self.move(
                arm,
                sapien.Pose(goal.p + approach_vector, goal.q),
                linear=True,
                touch=[*insertion_touch, support],
            )
        self.hold(.4)
        target_position = target_pose.p
        if self.base.task_name == 'centrifuge':
            in_target = self.base.target_matches(name, obj)
        elif name == 'pipette' and self.base.task_name == 'spin_coating':
            # The dedicated cradle intentionally stores the pipette sideways;
            # the generic close_to() predicate requires a vertical Z axis and
            # would reject a correctly returned horizontal tool.
            in_target = np.linalg.norm(xyz(obj) - target_position) < .012
        else:
            in_target = self.base.close_to(obj, target_position)
        if not in_target:
            actual = xyz(obj)
            upright = float(array(obj.pose.to_transformation_matrix())[0, 2, 2])
            raise PlanningFailure(
                f"{name}: placement_outside_tolerance actual={actual.tolist()} "
                f"target={target_pose.p.tolist()} upright={upright:.3f}"
            )

    def operate_lever(self, angle, instrument=None, arm=0):
        s = instrument or self.base.station
        if s.lever is None or s.lever_joint is None:
            raise PlanningFailure("thermal_cycler_requires_operable_lid_lever")
        start = s.lever_angle
        if abs(start - angle) < .04:
            return
        handle = s.lever_handle_pose(start)
        grasp = downward(handle.p)
        approach = grasp.to_transformation_matrix()[:3, 2]
        self.grippers[arm] = .4
        self.hold(.4)
        self.move(arm, sapien.Pose(grasp.p - .045 * approach, grasp.q))
        self.move(arm, grasp, linear=True, touch=[s.lever])
        self.gripper(arm, True)
        if not self.base.is_held(s.lever):
            raise PlanningFailure("lid_lever_grasp_failed")
        self.payloads[arm] = s.lever
        self.payload_contacts[arm] = [s.lid]
        for theta in np.linspace(start, angle, 18)[1:]:
            target = s.lever_handle_pose(float(theta))
            self.move(arm, sapien.Pose(target.p, grasp.q),
                      linear=True, touch=[s.lever])
        self.gripper(arm, False)
        self.payloads[arm] = None
        self.payload_contacts[arm] = []
        current = sp(self.agents[arm].tcp.pose)
        self.move(arm, sapien.Pose(current.p - .06 * approach, current.q),
                  linear=True, touch=[s.lever])
        self.hold(.3)
        measured = s.lever_angle
        if abs(measured - angle) > .12:
            raise PlanningFailure(f"lid_lever_position_error_{measured:.3f}")

    def release_lid(self, instrument=None, arm=1):
        s = instrument or self.base.station
        self.grippers[arm] = .15 if self.base.task_name in ('centrifuge', 'spin_coating') else .4
        self.hold(.65)
        self.payloads[arm] = None
        self.payload_contacts[arm] = []
        current = sp(self.agents[arm].tcp.pose)
        if s.task == "centrifuge" and s.lid_angle <= CENTRIFUGE_OPEN_ANGLE:
            self.hold(.35)
            return
        outward = -current.to_transformation_matrix()[:3, 2]
        if s.lid_angle > -.07:
            outward = np.array([0, 0, 1])
        touch = [s.lid]
        if s.task == "centrifuge":
            touch.append(s.machine.get_links()[0])
        if s.lever is not None:
            touch.append(s.lever)
        self.move(arm, sapien.Pose(current.p + .08*outward, current.q), linear=True,
                  touch=touch)
        self.hold(.35)

    def operate_lid(self, opening, instrument=None, arm=1):
        s = instrument or self.base.station
        angle = s.lid_angle
        # Grasp the real handle and follow its hinge arc; no qpos setter here.
        handle = s.handle_pose(angle)
        # Front approach keeps the wrist in reach as the lid rotates upward.
        grasp = handle * sapien.Pose(q=[math.sqrt(.5), -math.sqrt(.5), 0, 0])
        if s.task == 'thermal_cycler':
            grasp = downward(handle.p)
        if s.task in ('centrifuge', 'spin_coating'):
            grasp = handle * sapien.Pose(q=[.5, -.5, -.5, -.5])
            if s.task == "centrifuge" and opening:
                grasp = handle * sapien.Pose(
                    [0.0, 0.0, -0.005], [0.0, 1.0, 0.0, 0.0]
                )
        # Spin-coater closure preserves the opening handle frame to keep the
        # forearm clear of the stand at the end of the hinge arc.
        if not opening and s.task != 'spin_coating':
            grasp = downward(handle.p)
            if s.task == 'centrifuge':
                grasp = sapien.Pose(handle.p, [0, math.sqrt(.5), -math.sqrt(.5), 0])
        approach = grasp.to_transformation_matrix()[:3, 2]
        self.grippers[arm] = .15 if s.task in ('centrifuge', 'spin_coating') else .4
        self.hold(.4)
        if s.task == "spin_coating":
            # Reach a high staging pose through a collision-checked joint
            # path, then approach the real lid handle vertically. A direct
            # Cartesian segment from the robot's park pose clips the stand.
            staging = sapien.Pose(handle.p + [0, 0, .16], grasp.q)
            self.move(arm, staging)
            self.move(arm, sapien.Pose(handle.p + [0, 0, .035], grasp.q))
        elif opening and s.task == "centrifuge":
            self.move(arm, sapien.Pose(s.world([.35, -.31, 1.25]), grasp.q))
        elif opening and s.task != 'thermal_cycler':
            self.move(arm, sapien.Pose(s.world([.35, -.31, 1.25]), grasp.q))
        if s.task != "spin_coating":
            approach_distance = .04
            if not opening and s.task == 'centrifuge':
                approach_distance = .12
            self.move(arm, sapien.Pose(grasp.p - approach_distance*approach, grasp.q))
        touch = [s.lid]
        if s.task == "spin_coating":
            touch.append(s.chem["links"]["lid_handle"])
        if s.lever is not None:
            touch.append(s.lever)
        if s.task == "centrifuge":
            touch.append(s.machine.get_links()[0])
        self.move(arm, grasp, linear=s.task != "spin_coating", touch=touch)
        already_closed = (
            s.lid_angle >= s.lid_closed_angle - .08
            if s.task == "centrifuge" else
            s.lid_angle < .08 if s.task == "spin_coating" else
            s.lid_angle > -.07
        )
        if not opening and already_closed:
            # The approaching fingers may push the lid fully shut before a pinch
            # is established. Accept the measured closure and withdraw normally.
            self.gripper(arm, False)
            return
        self.gripper(arm, True)
        grasped_link = s.lever if s.task == 'thermal_cycler' and s.lever is not None else s.lid
        if s.task == "spin_coating":
            grasped_link = s.chem["links"]["lid_handle"]
        held = self.base.is_held(grasped_link)
        if s.task == "spin_coating":
            held = held or any(
                self.base.contact(finger, grasped_link)
                for finger in (self.agents[arm].finger1_link, self.agents[arm].finger2_link)
            )
        centrifuge_rim_contact = (
            s.task == "centrifuge"
            and any(
                self.base.contact(finger, s.lid)
                for finger in (self.agents[arm].finger1_link, self.agents[arm].finger2_link)
            )
        )
        if not held and not centrifuge_rim_contact:
            raise PlanningFailure("lid_handle_grasp_or_rim_contact_failed")
        self.payloads[arm] = s.lid
        self.payload_contacts[arm] = [s.machine.get_links()[0], *s.objects.values()]
        if s.task == "spin_coating":
            self.payload_contacts[arm].extend(s.chem["links"][name] for name in
                                               ("lid_hinge_screws", "lid_glass", "lid_marker", "lid_magnet", "lid_sensor", "bowl"))
        relative = handle.inv() * sp(self.agents[arm].tcp.pose)
        # The flash lid is already closed within 0.07 rad. Release just before
        # the hard stop; gravity completes closure without winding wrist 1 past
        # its limit on the rightmost instrument.
        closing_angle = -.045 if s is self.base.station.flash else -.005
        target_angle = (
            0.0 if opening and s.task == "centrifuge"
            else 1.63 if opening and s.task == "spin_coating"
            else -1.63 if opening
            else s.lid_closed_angle if s.task == "centrifuge"
            else 0.0 if s.task == "spin_coating"
            else closing_angle
        )
        arc_target = target_angle
        for theta in np.linspace(angle, arc_target, 28)[1:]:
            target = s.handle_pose(float(theta))
            pose = (sapien.Pose(target.p, grasp.q)
                    if s.task == 'thermal_cycler' else target * relative)
            self.move(
                arm,
                pose,
                linear=s.task != "centrifuge",
                touch=touch,
                speed_scale=.35 if s.task == "spin_coating" else 1.0,
            )
            if (opening and s.task == "centrifuge"
                    and s.lid_angle <= CENTRIFUGE_OPEN_ANGLE):
                break
        self.release_lid(instrument=s, arm=arm)
        if opening:
            if (s.task == "centrifuge"
                    and s.lid_angle > CENTRIFUGE_OPEN_ANGLE):
                raise PlanningFailure("lid_not_open")
            if s.task == "spin_coating" and s.lid_angle < 1.2:
                raise PlanningFailure("lid_not_open")
            if s.task not in ("centrifuge", "spin_coating") and s.lid_angle > -1.25:
                raise PlanningFailure("lid_not_open")
        elif (s.task == "centrifuge"
              and s.lid_angle < s.lid_closed_angle - 0.08):
            raise PlanningFailure("lid_not_closed")
        elif s.task == "spin_coating" and s.lid_angle > .08:
            raise PlanningFailure("lid_not_closed")
        elif s.task not in ("centrifuge", "spin_coating") and s.lid_angle < -.07:
            raise PlanningFailure("lid_not_closed")

    def tighten_knob(self, arm=1):
        s = self.base.station
        if s.knob is None:
            raise PlanningFailure('thermal_cycler_requires_operable_knob')
        frame = s.knob_pose()
        axis = frame.to_transformation_matrix()[:3, 0]
        grasp = downward(frame.p - axis*.022)
        grasp.q = [0, math.sqrt(.5), -math.sqrt(.5), 0]
        self.grippers[arm] = .25
        self.hold(.4)
        self.move(arm, sapien.Pose(grasp.p + [0, 0, .12], grasp.q))
        touch = [s.knob, s.lid]
        if s.lever is not None:
            touch.append(s.lever)
        self.move(arm, grasp, linear=True, touch=touch)
        self.gripper(arm, True)
        if not self.base.is_held(s.knob):
            raise PlanningFailure('knob_grasp_failed')
        relative = frame.inv() * sp(self.agents[arm].tcp.pose)
        for theta in np.linspace(0, 1.65, 18)[1:]:
            rotation = sapien.Pose(q=[math.cos(theta/2), math.sin(theta/2), 0, 0])
            self.move(arm, frame * rotation * relative, linear=True, touch=touch)
        # Release only enough to clear the knob before lifting past the lid lever.
        names = [joint.name for joint in self.agents[arm].robot.get_active_joints()]
        measured = array(self.agents[arm].robot.get_qpos())[0, names.index('left_outer_knuckle_joint')]
        self.grippers[arm] = max(self.OPEN, float(measured)-.06)
        self.hold(.4)
        self.move(arm, sapien.Pose(xyz(self.agents[arm].tcp)+[0, 0, .12],
                                  sp(self.agents[arm].tcp.pose).q), linear=True, touch=touch)
        if s.knob_angle < 1.4:
            raise PlanningFailure(f'knob_not_tightened_{s.knob_angle:.3f}')

    def press_start(self, instrument=None, arm=1):
        s = instrument or self.base.station
        if s.task == "centrifuge":
            specification = s.button_specifications["start"]
            frame = s.button_frames["start"]
            normal = frame.to_transformation_matrix()[:3, 0]
            width_axis = frame.to_transformation_matrix()[:3, 1]
            tcp_z = -normal
            tcp_x = np.cross(width_axis, tcp_z)
            rotation = np.column_stack((tcp_x, width_axis, tcp_z))
            surface = s.instrument_point(
                frame.p + normal * specification["size_m"][2]
            )
            # The TCP +Z axis points into the panel, and the closed fingertips
            # extend about 13 mm along it. Advance 2.5 mm beyond first contact
            # so the pads drive the cap through its short prismatic stroke.
            target = sapien.Pose(
                surface + normal * .0105,
                Rotation.from_matrix(rotation).as_quat()[[3, 0, 1, 2]],
            )
            self.gripper(arm, True)
            self.move(arm, sapien.Pose(target.p + normal * .03, target.q))
            self.move(arm, target, linear=True, touch=[s.buttons["start"]])
            self.hold(.3)
            if not self.base.task_state.running:
                raise PlanningFailure("start_button_or_interlock_failed")
            self.move(arm, sapien.Pose(target.p + normal * .03, target.q), linear=True,
                      touch=[s.buttons["start"]])
            self.hold(self.base.lab_config.run_seconds + .6)
            return
        normal = s.button_normal
        rotation = np.eye(4)
        rotation[:3, :3] = (s.button_rotation if s.button_rotation is not None else np.eye(3)) @ np.diag([1, -1, -1])
        # Closed fingertips extend 13 mm beyond the nominal TCP; press with
        # their tips. The C1000 needs 1 mm of extra preload to reach its
        # mechanical switch threshold after the tip first contacts the cap.
        tcp_clearance = .014 if s.task == 'thermal_cycler' else .015
        rotation[:3, 3] = s.button_point + normal*tcp_clearance
        target = sapien.Pose(rotation)
        self.gripper(arm, True)
        self.move(arm, sapien.Pose(target.p + normal*.12, target.q))
        self.move(arm, target, linear=True, touch=[s.button])
        self.hold(.3)
        state = self.base.task_state
        started = (state.flash_running if s is self.base.station.flash else
                   state.running or state.has_cleaned or state.has_spun)
        if not started:
            raise PlanningFailure("start_button_or_interlock_failed")
        self.move(arm, sapien.Pose(target.p + normal*.12, target.q), linear=True,
                  touch=[s.button])
        seconds = (self.base.lab_config.flash_seconds if s is self.base.station.flash
                   else self.base.lab_config.run_seconds)
        self.hold(seconds + .6)

    def press_open(self, arm=1):
        s = self.base.station
        specification = s.button_specifications["open"]
        frame = s.button_frames["open"]
        frame_matrix = frame.to_transformation_matrix()
        normal, width_axis = frame_matrix[:3, 0], frame_matrix[:3, 1]
        tcp_z = -normal
        tcp_x = np.cross(width_axis, tcp_z)
        tcp_rotation = np.column_stack((tcp_x, width_axis, tcp_z))
        surface = s.instrument_point(frame.p + normal * specification["size_m"][2])
        target = sapien.Pose(
            surface + normal * .0105,
            Rotation.from_matrix(tcp_rotation).as_quat()[[3, 0, 1, 2]],
        )
        self.gripper(arm, True)
        self.move(arm, sapien.Pose(target.p + normal * .03, target.q))
        self.move(arm, target, linear=True, touch=[s.buttons["open"]])
        self.hold(1.0)
        if not self.base.task_state.has_unlocked:
            raise PlanningFailure("open_button_did_not_unlock_lid")
        if s.lid_angle > 1.50:
            raise PlanningFailure(f"open_button_did_not_pop_lid_{s.lid_angle:.3f}")
        self.move(arm, sapien.Pose(target.p + normal * .03, target.q), linear=True,
                  touch=[s.buttons["open"]])

    def push_centrifuge_lid_closed(self, arm=1):
        s = self.base.station
        angle = s.lid_angle
        # With the new 5430 fully open the rear face is beyond the
        # arm's reach. Enter from the right end of the rim instead.
        tilt = .30

        def rim(theta):
            return s.handle_pose(theta) * sapien.Pose(
                [0, 0, -.005], [math.sin(tilt/2), -math.cos(tilt/2), 0, 0]
            )

        self.grippers[arm] = .15
        self.hold(.5)
        grasp = rim(angle)
        self.move(arm, sapien.Pose(grasp.p + [.095, 0, .007], grasp.q))
        self.move(arm, grasp, linear=True, touch=[s.lid])
        self.gripper(arm, True)
        if not self.base.is_held(s.lid):
            raise PlanningFailure("centrifuge_rim_grasp_failed")
        self.payloads[arm] = s.lid
        self.payload_contacts[arm] = [s.machine.get_links()[0], *s.objects.values()]
        for theta in np.linspace(angle, 1.52, 24)[1:]:
            self.move(arm, rim(theta), linear=True)
            if s.lid_angle > theta + .06 or theta > 1.15:
                break
        # Let gravity finish the stroke. Leave the sweep before pressing
        # the top surface to engage the latch through actual pad contact.
        self.gripper(arm, False)
        self.payloads[arm] = None
        self.payload_contacts[arm] = []
        current = sp(self.agents[arm].tcp.pose)
        self.move(arm, sapien.Pose(current.p + [.11, 0, .04], current.q),
                  linear=True, touch=[s.lid])
        self.hold(1.)
        surface = s.lid_push_pose(s.lid_angle)
        transform = surface.to_transformation_matrix()
        normal, width_axis = transform[:3, 0], transform[:3, 1]
        rotation = np.column_stack((np.cross(width_axis, -normal), width_axis, -normal))
        tcp_quaternion = Rotation.from_matrix(rotation).as_quat()[[3, 0, 1, 2]]
        self.gripper(arm, True)
        self.move(arm, sapien.Pose(surface.p + normal * .12, tcp_quaternion))
        self.move(arm, sapien.Pose(surface.p + normal * .010, tcp_quaternion),
                  linear=True, touch=[s.lid])
        self.hold(.45)
        if not s.lid_locked or s.lid_angle < s.lid_closed_angle - 0.08:
            raise PlanningFailure(
                f"lid_did_not_lock_after_press_close_angle_{s.lid_angle:.3f}"
            )
        self.move(arm, sapien.Pose(surface.p + normal * .10, tcp_quaternion),
                  linear=True, touch=[s.lid])

    def run(self):
        self.operation = "ready"
        task = self.base.task_name
        if task == "rockchip_flash":
            raise PlanningFailure(
                "rockchip_flash has no expert policy; use view, render, or teleop"
            )
        self.hold(.3)
        s = self.base.station
        if task == 'fpga_test':
            from .fpga_test import run_fpga_test
            run_fpga_test(self)
        elif task == "spin_coating":
            from .chem_expert import run_spin_coating
            run_spin_coating(self)
        elif task == "slide_cleaning":
            from .wash_expert import run_slide_cleaning
            run_slide_cleaning(self)
        elif task == "mix_transfer":
            # Clear the target rack workspace before the left arm crosses the table.
            self.move(1, downward(s.world([.45, -.25, 1.20])))
            self.operation = "pick_sample"
            self.pick("sample")
            obj = s.objects["sample"]
            relative = sp(obj.pose).inv() * sp(self.agents[0].tcp.pose)
            # A 3 mm compliant preload establishes real contact despite PD tracking error.
            mix_point = np.array(s.mixer_local if s.mixer_local is not None else [0, 0, .189])
            mixer = sapien.Pose(s.instrument_point(mix_point - [0, 0, .003])) * relative
            self.operation = "contact_mixer"
            self.move(0, sapien.Pose(mixer.p + [0, 0, .12], mixer.q))
            self.payload_contacts[0] = [s.mixer.platform if s.mixer else s.machine]
            self.move(0, mixer, linear=True)
            self.hold(self.base.lab_config.mix_seconds + .25)
            if not self.base.task_state.has_mixed:
                raise PlanningFailure("insufficient_mixer_contact_dwell")
            self.operation = "transfer_sample"
            self.move(0, sapien.Pose(mixer.p + [0, 0, .15], mixer.q), linear=True)
            self.payload_contacts[0] = []
            self.place("sample", self.base.target_position("sample"))
        else:
            if task == 'thermal_cycler':
                self.move(0, downward(s.world([-.45, -.25, 1.20])))
                self.move(1, downward(s.world([.45, -.05, 1.30])))
                # C1000 unlocks through its physical lid lever. Keep the same
                # arm on this compact instrument to avoid a cross-body handoff.
                self.operation = "release_lever"
                self.operate_lever(-0.94, arm=0)
                self.operation = "raise_lid"
                self.operate_lid(True, arm=0)
                for name in s.objects:
                    self.operation = "load_" + name
                    self.pick(name, arm=0)
                    self.place(name, self.base.target_position(name), arm=0)
                self.operation = "lower_lid"
                self.operate_lid(False, arm=0)
                self.operation = "lock_lever"
                self.operate_lever(0.0, arm=0)
                self.operation = "tighten"
                self.tighten_knob(arm=0)
                self.move(0, downward(s.world([-.45, -.25, 1.20])))
                # Keep the final press on the same left arm that operated the
                # compact C1000. The right arm's approach crosses the stand.
                self.operation = "start"
                self.press_start(arm=0)
            else:
                if task == "centrifuge":
                    # The panel and lid rim are on the instrument's right side.
                    # Keep those interactions on the right arm while the left
                    # arm handles the tubes from the left source rack.
                    self.operation = "unlock"
                    self.press_open(arm=1)
                    self.operation = "raise_lid"
                    self.operate_lid(True, arm=1)
                    # Clear the rotor approach corridor before the left arm
                    # carries a tube to the insertion waypoint.
                    self.move(1, downward(s.world([.55, -.25, 1.25])))
                    for name in s.objects:
                        self.operation = "load_" + name
                        self.pick(name, arm=0)
                        self.place(name, self.base.target_pose(name), arm=0)
                    self.move(0, downward(s.world([-.60, -.12, 1.20])))
                    self.operation = "lower_lid"
                    self.push_centrifuge_lid_closed(arm=1)
                    self.operation = "start"
                    self.press_start(arm=1)
                else:
                    self.move(0, downward(s.world([-.45, -.25, 1.20])))
                    self.operate_lid(True)
                    self.move(1, downward(s.world([.45, -.25, 1.20])))
                    # The right arm operates the lid while the left arm loads.
                    for name in s.objects:
                        self.pick(name)
                        self.place(name, self.base.target_position(name))
                    self.move(0, downward(s.world([-.45, -.25, 1.20])))
                    self.operate_lid(False)
                    self.press_start()
        self.hold(.6)
        if not self.base.task_state.success:
            raise PlanningFailure("expert_finished_without_task_success")
