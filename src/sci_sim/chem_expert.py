"""Contact trajectories for the two ChemLab stations, in world coordinates."""

import math

import numpy as np
import sapien
from scipy.spatial.transform import Rotation

from .planning import PlanningFailure, downward
from .resources.bundled_assets.instruments.chemlab_runtime import cover_home_pose, cover_rest_pose


def _at_height(pose, z):
    return sapien.Pose([pose.p[0], pose.p[1], z], pose.q)


def _transfer(expert, arm, name, destination, source, support, height, *, contents=()):
    """Pick straight up, cross at clearance, then correct for measured finger slip."""
    s = expert.base.station
    obj = s.objects[name]
    tcp = expert.agents[arm].tcp
    offset = {
        "cover": 0.023,
        "slide_rack": 0.077,
        "basket": 0.077,
        "substrate": 0.016,
        "pipette": 0.055,
    }[name]
    approach = downward(obj.pose.sp.p + [0, 0, offset])
    if name == "substrate":
        # Pinch across X, clear of the glass lid behind the chuck.
        approach.q = [0, math.sqrt(0.5), -math.sqrt(0.5), 0]
    opening = 0.42
    if name == "slide_rack" and s.basket in source:
        approach = obj.pose.sp * downward([0, 0, offset])
        opening = 0.60
    expert.grippers[arm] = opening
    expert.hold(0.35)
    expert.move(arm, _at_height(approach, height))
    expert.move(arm, approach, linear=True, touch=[obj])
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

    if name == "pipette":
        over = sapien.Pose(s.objects["substrate"].pose.sp.p + [0, 0, 0.105])
        expert.move(arm, _at_height(tcp_goal(over), height), linear=True)
        expert.move(arm, tcp_goal(over), linear=True)
        expert.hold(0.55)
        if not expert.base.task_state.has_dispensed:
            raise PlanningFailure("pipette_tip_off_target")
        expert.operation = "return_pipette"
        expert.move(arm, _at_height(tcp_goal(over), height), linear=True)

    expert.move(arm, _at_height(tcp_goal(destination), height), linear=True)
    expert.payload_contacts[arm] = support
    goal = tcp_goal(destination * sapien.Pose([0, 0, 0.001]))
    expert.move(arm, goal, linear=True)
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
    if s.task == "elmasonic_cleaning":
        # The lower key is only 40 mm above the tabletop. Approach obliquely
        # with one pad, between the left timer knob and the indicator LED.
        normal = np.array([0, -math.sin(1.25), math.cos(1.25)])
        point += [-0.007, 0, -0.009]
        preload = 0.015
    elif name.startswith("key_menu_"):
        point[0] += -0.004 if name == "key_menu_0" else 0.004
    axis = np.array([1.0, 0.0, 0.0])
    q = Rotation.from_matrix(np.column_stack((axis, np.cross(-normal, axis), -normal)))
    target = sapien.Pose(point + normal * preload, q.as_quat()[[3, 0, 1, 2]])
    above = sapien.Pose(point + normal * 0.070, target.q)
    expert.gripper(arm, True)
    expert.move(arm, above)
    expert.move(arm, target, linear=True, touch=[link])
    expert.hold(0.2)
    expert.move(arm, above, linear=True, touch=[link])
    expert.hold(0.2)


def run_elmasonic_cleaning(expert):
    s = expert.base.station
    table = [s.furniture[0]]
    rim = [s.chem["links"][key] for key in ("rim", "tank")]
    basket_rest = expert.base.target_position("basket_table")
    bath = s.chem["links"]["tank"].pose.sp * sapien.Pose([0, 0, 0.1717])
    rack = s.objects["slide_rack"]

    def park_cover():
        expert.operation = "park_cover"
        _transfer(expert, 0, "cover", cover_rest_pose(s), rim, table, 1.15)

    park_cover()
    expert.operation = "load_carrier"
    _transfer(
        expert,
        1,
        "slide_rack",
        s.basket.pose.sp * sapien.Pose([0.060, 0, 0.001]),
        [s.fixtures["source_rack"]],
        [s.basket],
        1.02,
    )
    expert.operation = "load_bath"
    _transfer(expert, 1, "basket", bath, table, rim, 1.18, contents=[rack])
    expert.move(1, downward(s.world([0.44, -0.18, 1.17])), linear=True)
    expert.operation = "replace_cover"
    _transfer(expert, 0, "cover", cover_home_pose(s), table, rim, 1.15)
    expert.operation = "start_cleaning"
    _button(expert, "button_start", 0)
    expert.hold(expert.base.lab_config.run_seconds + 0.4)
    if not expert.base.task_state.has_cleaned:
        raise PlanningFailure("cleaning_interlock_or_start")
    park_cover()
    expert.operation = "return_basket"
    _transfer(expert, 1, "basket", basket_rest, rim, table, 1.18, contents=[rack])
    expert.operation = "retrieve_carrier"
    _transfer(
        expert,
        1,
        "slide_rack",
        sapien.Pose(expert.base.target_position("slide_rack")),
        [s.basket],
        [s.fixtures["target_rack"]],
        1.02,
    )


def run_ossila_coating(expert):
    s = expert.base.station
    chuck = [s.chuck] + [s.chem["links"][f"chuck_recess_{i}"] for i in range(4)]
    stand = [s.fixtures["pipette"]]
    expert.operation = "raise_lid"
    _lid(expert, True)
    expert.operation = "load_substrate"
    _transfer(
        expert,
        1,
        "substrate",
        sapien.Pose(s.chuck.pose.sp.p + [0, 0, 0.0048]),
        [s.fixtures["source_rack"]],
        chuck,
        1.12,
    )
    expert.operation = "dispense_sample"
    _transfer(expert, 1, "pipette", s.objects["pipette"].pose.sp, stand, stand, 1.13)
    expert.operation = "configure_program"
    _button(expert, "key_menu_0", 1)
    _button(expert, "key_menu_1", 1)
    if not expert.base.task_state.has_configured:
        raise PlanningFailure("menu_contact_missing")
    expert.operation = "lower_lid"
    _lid(expert, False)
    expert.operation = "start_spin"
    _button(expert, "button_start", 1)
    expert.hold(expert.base.lab_config.run_seconds + 0.4)
    if not expert.base.task_state.has_spun:
        raise PlanningFailure("spin_interlock_or_start")
    expert.operation = "reopen_lid"
    _lid(expert, True)
    expert.operation = "retrieve_substrate"
    _transfer(
        expert,
        1,
        "substrate",
        sapien.Pose(s.world(s.layout["target_rack"]) + [0, 0, 0.0116]),
        chuck,
        [s.fixtures["target_rack"]],
        1.12,
    )
