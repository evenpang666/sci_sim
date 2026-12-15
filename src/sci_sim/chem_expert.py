"""Contact trajectories for the two ChemLab stations, in world coordinates."""

import math

import numpy as np
import sapien
from scipy.spatial.transform import Rotation

from .edge_tool import ENTRY, pinch
from .edge_tool import release as release_glass
from .planning import PlanningFailure, downward


def _at_height(pose, z):
    return sapien.Pose([pose.p[0], pose.p[1], z], pose.q)


def _transfer(expert, arm, name, destination, source, support, height, *, contents=()):
    """Pick straight up, cross at clearance, then correct for measured finger slip."""
    s = expert.base.station
    obj = s.objects[name]
    tcp = expert.agents[arm].tcp
    offset = {
        "cover": 0.0315,  # 18.5 mm tip height, clear of the lid under the handle.
        "basket": 0.077,
        "substrate": 0.01335,
    }[name]
    if name == "substrate" and s.task == "spin_coating" and source[0] is s.chuck:
        offset += 0.00060  # 0.8 mm recess lip, gripping the exposed side wall.
    approach = downward(obj.pose.sp.p + [0, 0, offset])
    if name == "substrate":
        # Pinch across X, clear of the glass lid behind the chuck.
        approach.q = [0, math.sqrt(0.5), -math.sqrt(0.5), 0]
        if (
            s.task == "spin_coating"
            and arm == 1
            and (source[0] is s.chuck or source[0] is s.fixtures.get("anneal_plate"))
        ):
            # The passive recess leaves the glass at the actual braking angle.
            yaw = Rotation.from_quat(obj.pose.sp.q, scalar_first=True).as_euler("xyz")[2]
            yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
            grasp = Rotation.from_quat(approach.q, scalar_first=True)
            approach.q = (Rotation.from_euler("z", yaw) * grasp).as_quat(scalar_first=True)
    opening = ENTRY if name == "substrate" else 0.42
    expert.grippers[arm] = opening
    expert.hold(0.35)
    above = _at_height(approach, height)
    loading_chuck = name == "substrate" and arm == 1 and source[0] is s.fixtures.get("handover")
    if loading_chuck:
        # Pick a wrist branch that can lift and carry the glass past the stand.
        over_target = sapien.Pose([*destination.p[:2], height], approach.q)
        release = sapien.Pose(destination.p + [0, 0, 0.01405], approach.q)
        expert.move(
            arm,
            above,
            touch=[obj],
            preview_carried=[obj],
            cartesian_after=(approach, above, over_target, release),
        )
    else:
        # After annealing we may already be hovering over this exact site.
        # In that case descend from the measured pose instead of requesting
        # a zero-length RRT path. The descent always gets full collision checks.
        delta = tcp.pose.sp.inv() * above
        if np.linalg.norm(delta.p) > 0.0004 or np.linalg.norm(delta.q[1:]) > 0.00175:
            expert.move(arm, above)
    expert.move(arm, approach, linear=True, touch=[obj])
    if name == "substrate":
        pinch(expert, arm, obj)
    else:
        expert.gripper(arm, True)
    if not expert.base.is_held(obj):
        raise PlanningFailure(f"{name}: grasp_not_established")
    expert.payloads[arm] = obj
    expert.carried_contents[arm] = list(contents)
    expert.payload_contacts[arm] = source
    expert.move(arm, _at_height(approach, height), linear=True)
    expert.payload_contacts[arm] = []

    def tcp_goal(target):
        return target * obj.pose.sp.inv() * tcp.pose.sp

    expert.move(arm, _at_height(tcp_goal(destination), height), linear=True)
    expert.payload_contacts[arm] = support
    if loading_chuck:
        # Correct pad deflection after the long descent, then seat the slide
        # vertically. Releasing from above the rim can leave one edge on the lip.
        expert.move(arm, tcp_goal(destination * sapien.Pose([0, 0, 0.012])), linear=True)
        expert.hold(0.2)
    clearance = 0.0007 if loading_chuck else (0.00035 if name == "substrate" else 0.001)
    goal = tcp_goal(destination * sapien.Pose([0, 0, clearance]))
    expert.move(arm, goal, linear=True)
    if name == "substrate":
        release_glass(expert, arm)
    else:
        expert.ease_open(arm, opening)
    expert.payloads[arm] = None
    expert.payload_contacts[arm] = []
    expert.carried_contents[arm] = []
    expert.move(arm, _at_height(goal, height), linear=True, touch=[obj])
    if not expert.base.close_to(obj, destination.p):
        raise PlanningFailure(f"{name} off target: {obj.pose.sp} vs {destination}")


def _lid(expert, opening):
    """The handle is a round horizontal bar. Keep the pads vertical as it turns."""
    s = expert.base.station
    arm = 1
    angle = s.lid_angle
    handle = s.chem["links"]["lid_handle"]
    grasp = downward(handle.pose.sp.p)
    expert.grippers[arm] = 0.43 if opening else 0.67
    expert.hold(0.35)
    expert.move(arm, _at_height(grasp, 1.12), linear=expert.base.task_state.has_configured)
    expert.move(arm, grasp, linear=True, touch=[handle, s.chem["links"]["lid_glass"]])
    expert.gripper(arm, True)
    if not expert.base.is_held(handle):
        raise PlanningFailure("ossila_handle_missed")
    expert.payloads[arm] = s.lid
    for theta in np.linspace(angle, 1.67 if opening else 0.003, 15)[1:]:
        expert.move(arm, downward(s.handle_pose(float(theta)).p), linear=True)
        # Release before the end stop. The glass completes the last part
        # of the closing stroke under gravity.
        if not opening and s.lid_angle < 0.14:
            break
    expert.ease_open(arm, 0.67 if opening else 0.43)
    expert.payloads[arm] = None
    expert.move(
        arm,
        _at_height(expert.agents[arm].tcp.pose.sp, 1.12),
        linear=True,
        touch=[handle, s.chem["links"]["lid_glass"]],
    )
    if (opening and s.lid_angle < 1.2) or (not opening and s.lid_angle > 0.08):
        raise PlanningFailure(f"ossila_hinge_{s.lid_angle:.3f}")


def _button(expert, name, arm):
    s = expert.base.station
    link = s.chem["links"][name]
    # The URDF link frame is unrotated. Its collision box defines the panel slope.
    shape = link._bodies[0].collision_shapes[0]
    face = link.pose.sp * shape.local_pose
    normal = face.to_transformation_matrix()[:3, 2]
    point = face.p + normal * shape.half_size[2]
    preload = 0.012
    if s.task == "slide_cleaning":
        # The lower key is only 40 mm above the tabletop. Approach obliquely
        # with one pad, between the left timer knob and the indicator LED.
        normal = np.array([0, -math.sin(1.25), math.cos(1.25)])
        point += [-0.007, 0, -0.0042]
        preload = 0.0127
    elif name.startswith("key_menu_"):
        point[0] += -0.004 if name == "key_menu_0" else 0.004
    axis = np.array([1.0, 0.0, 0.0])
    q = Rotation.from_matrix(np.column_stack((axis, np.cross(-normal, axis), -normal)))
    target = sapien.Pose(point + normal * preload, q.as_quat()[[3, 0, 1, 2]])
    above = sapien.Pose(point + normal * 0.070, target.q)
    expert.gripper(arm, True)
    approach_path = expert.move(arm, above, linear=s.shared_output)
    expert.move(arm, target, linear=True, touch=[link])
    expert.hold(0.2)
    expert.move(arm, above, linear=True, touch=[link])
    expert.hold(0.2)
    if s.shared_output:
        # Return the free arm to its prior approach, after collision checking
        # the reverse path with the cover in its current pose.
        expert.retrace(arm, approach_path)


def run_spin_coating(expert):
    s = expert.base.station
    chuck = [s.chuck] + [s.chem["links"][f"chuck_recess_{i}"] for i in range(4)]
    from .oven_expert import close_oven, open_oven
    from .shelf_transfer import shelf_transfer

    open_oven(expert)
    shelf_transfer(expert, loading=True)
    if not expert.base.task_state.has_dryer_loaded:
        raise PlanningFailure("glass_not_registered_on_shelf")
    close_oven(expert)
    expert.operation = "dry_substrate"
    for _ in range(expert.base.control_freq * 30):
        if expert.base.task_state.input_dry:
            break
        expert.step()
    if not expert.base.task_state.input_dry:
        raise PlanningFailure("dryer_dwell_incomplete")
    open_oven(expert)
    shelf_transfer(expert, loading=False)
    if not expert.base.task_state.has_dryer_unloaded:
        raise PlanningFailure("missing_shelf_grasp")
    close_oven(expert)
    expert.operation = "handover"
    handover = s.fixtures["handover"]
    _transfer(
        expert,
        0,
        "substrate",
        handover.pose.sp * sapien.Pose([0, 0, 0.011]),
        [s.fixtures["source_rack"]],
        [handover],
        1.12,
    )
    expert.move(0, downward(s.world([-0.37, -0.31, 1.12])))
    expert.operation = "raise_lid"
    _lid(expert, True)
    expert.operation = "load_substrate"
    _transfer(
        expert,
        1,
        "substrate",
        s.chuck.pose.sp * sapien.Pose([0, 0, 0.003]),
        [handover],
        chuck,
        1.12,
    )
    if not expert.base.task_state.has_substrate_loaded:
        raise PlanningFailure("dry_glass_not_seated_in_recess")
    from .pipette_expert import transfer_liquid

    transfer_liquid(expert)
    if not expert.base.task_state.has_configured:
        raise PlanningFailure("preset_or_pipette_not_ready")
    expert.operation = "lower_lid"
    _lid(expert, False)
    expert.operation = "start_spin"
    _button(expert, "button_start", 1)
    expert.hold(expert.base.lab_config.run_seconds + 0.4)
    if not expert.base.task_state.has_spun:
        raise PlanningFailure("spin_interlock_or_start")
    expert.operation = "reopen_lid"
    _lid(expert, True)
    pad = [s.fixtures["anneal_plate"]]
    expert.operation = "transfer_to_plate"
    _transfer(
        expert,
        1,
        "substrate",
        sapien.Pose(expert.base.target_position("anneal_plate")),
        chuck,
        pad,
        1.12,
    )
    state = expert.base.task_state
    expert.operation = "dry_film"
    expert.hold(state.dry_required)
    expert.operation = "anneal_film"
    expert.hold(state.anneal_required + 0.5)
    if state.film_phase != "annealed":
        raise PlanningFailure("thermal_contact_incomplete")
    expert.operation = "retrieve_substrate"
    _transfer(
        expert,
        1,
        "substrate",
        sapien.Pose(expert.base.target_position("substrate")),
        pad,
        [s.fixtures["target_rack"]],
        1.12,
    )
    expert.operation = "cool_film"
    expert.hold(state.cool_required + 0.6)
