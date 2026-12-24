"""Execute local physical grasp/plug/MR/host actions with laboratory probes.

These actions are deliberately not a UR7e expert demonstration. The workpieces
are placed only in each test's setup, then move through PhysX contact with
kinematic finger pads/probe. The report records actual poses, forces and facts;
failed attempts remain failed and no task condition is relaxed to pass a test.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path

import gymnasium as gym
import numpy as np
import sapien
from scipy.spatial.transform import Rotation

import sci_sim.env  # noqa: F401 -- registers the environment for this standalone diagnostic
from sci_sim.asset_runtime.primitives import actor, box
from sci_sim.config import LabConfig
from sci_sim.rockchip_flash.runtime import (
    FLOOR_TOP,
    STANDOFF_HEIGHT,
    _contact_pair,
    _entities,
    _mr_contact,
    _pose,
    _proxy_floor,
    insertion_measurement,
    load_contract,
)


def pose_json(pose):
    return {"position_m": np.asarray(pose.p).tolist(), "quaternion_wxyz": np.asarray(pose.q).tolist()}


def rotation_pose(rotation, position):
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = position
    return sapien.Pose(transform)


def mating_pose(board_pose, interface, plug):
    board_rotation = board_pose.to_transformation_matrix()[:3, :3]
    inward = -board_rotation @ np.asarray(interface["outward_axis_local"])
    source = np.asarray(plug["insertion_axis_local"], dtype=float)
    source /= np.linalg.norm(source)
    inward /= np.linalg.norm(inward)
    if "up_axis_local" in interface and "up_axis_local" in plug:
        source_up = np.asarray(plug["up_axis_local"], dtype=float)
        target_up = board_rotation @ np.asarray(interface["up_axis_local"], dtype=float)
        rotation, _ = Rotation.align_vectors([inward, target_up], [source, source_up])
    else:
        rotation, _ = Rotation.align_vectors([inward], [source])
    matrix = rotation.as_matrix()
    tip = (board_pose * sapien.Pose(interface["position_m"])).p + inward * interface["insertion_depth_m"]
    return rotation_pose(matrix, tip - matrix @ np.asarray(plug["mating_tip_m"]))


class Trace:
    def __init__(self, base, output, render=False):
        self.base, self.output, self.render = base, output, render
        self.tick = 0
        self.records = []
        self.phases = {}
        self.phase = "setup"

    def step(self, objects):
        self.base.scene.step()
        self.tick += 1
        phase = self.phases.setdefault(self.phase, {"steps": 0, "max_contact_force_n": 0.0, "contact_pairs": [], "pair_max_force_n": {}, "max_penetration_m": 0.0, "pair_max_penetration_m": {}})
        phase["steps"] += 1
        contacts = self.base.scene.get_contacts()
        object_entities = set().union(*(_entities(obj) for obj in objects))
        for contact in contacts:
            if not object_entities.intersection(body.entity for body in contact.bodies):
                continue
            points = [point for point in contact.points
                      if point.separation <= 0.000005 or np.linalg.norm(point.impulse) > 1e-8]
            if not points:
                continue
            force = np.linalg.norm(sum((point.impulse for point in points), np.zeros(3))) / self.base.scene.px.timestep
            phase["max_contact_force_n"] = max(phase["max_contact_force_n"], float(force))
            names = sorted(body.entity.name for body in contact.bodies)
            key = " | ".join(names)
            phase["pair_max_force_n"][key] = max(phase["pair_max_force_n"].get(key, 0.0), float(force))
            penetration = max(0.0, -min(point.separation for point in points))
            phase["max_penetration_m"] = max(phase["max_penetration_m"], penetration)
            phase["pair_max_penetration_m"][key] = max(phase["pair_max_penetration_m"].get(key, 0.0), penetration)
            if names not in phase["contact_pairs"]:
                phase["contact_pairs"].append(names)
        if self.tick % 10 == 0:
            self.records.append({"time_s": self.tick * self.base.scene.px.timestep, "phase": self.phase,
                                 "objects": {obj.name: pose_json(_pose(obj)) for obj in objects}})
        if self.render and self.tick % 20 == 0:
            self.base.render_human()

    def hold(self, seconds, objects):
        for _ in range(math.ceil(seconds / self.base.scene.px.timestep)):
            self.step(objects)

    def dump(self, name, result):
        report = {**result, "phases": self.phases, "trajectory": self.records}
        (self.output / f"{name}.json").write_text(json.dumps(report, indent=2))
        return {key: value for key, value in report.items() if key != "trajectory"}


class FingerPads:
    """Two rubber pads in a frame with local Y as closing direction."""
    def __init__(self, base, name, pad_size=(0.012, 0.002, 0.006)):
        self.base = base
        self.half = np.asarray(pad_size) / 2
        self.actors = []
        self.frame = sapien.Pose([0, 0, -2])
        self.gap = 0.1
        for index in range(2):
            builder = base.scene.create_actor_builder()
            builder.initial_pose = sapien.Pose([0, 0, -2])
            builder.add_box_collision(half_size=self.half, material=sapien.physx.PhysxMaterial(1.0, 0.8, 0))
            builder.add_box_visual(half_size=self.half, material=sapien.render.RenderMaterial(base_color=[0.65, 0.52, 0.24, 1]))
            obj = builder.build_kinematic(name=f"local_probe_{name}_{index}")
            for body in obj._bodies:
                for shape in body.get_collision_shapes():
                    shape.set_contact_offset(0.00005)
                    shape.set_rest_offset(0)
            self.actors.append(obj)

    def target(self, frame, gap, immediate=False):
        self.frame, self.gap = frame, gap
        for side, obj in zip((-1, 1), self.actors):
            pose = frame * sapien.Pose([0, side * (gap / 2 + self.half[1]), 0])
            if immediate:
                obj.set_pose(pose)
            else:
                for body in obj._bodies:
                    body.set_kinematic_target(pose)

    def move(self, trace, frame=None, gap=None, seconds=0.5, objects=()):
        start_frame, start_gap = self.frame, self.gap
        frame = self.frame if frame is None else frame
        gap = self.gap if gap is None else gap
        steps = math.ceil(seconds / self.base.scene.px.timestep)
        # All local experiments keep orientation fixed after setup. Refuse an
        # accidental orientational jump rather than hiding it in a teleport.
        assert np.dot(start_frame.q, frame.q) ** 2 > 0.99999
        for t in np.linspace(0, 1, steps + 1)[1:]:
            self.target(sapien.Pose((1 - t) * start_frame.p + t * frame.p, frame.q), (1 - t) * start_gap + t * gap)
            trace.step(objects)

    def contacts(self, obj):
        contacts = self.base.scene.get_contacts()
        return [bool(_contact_pair(contacts, pad, obj)) for pad in self.actors]

    def park(self):
        self.target(sapien.Pose([0, 0, -2]), 0.1, immediate=True)


def _board_setup(base):
    """One initial placement, before the tested action begins."""
    s = base.station
    board = s.objects["board"]
    q = [1, 0, 0, 0]
    height = FLOOR_TOP + STANDOFF_HEIGHT + s.rockchip.contract["geometry"]["pcb_size_m"][2] / 2
    p = s.world(np.asarray(s.layout["instrument"]) + [0, 0, height + 0.0001])
    board.set_pose(sapien.Pose(p, q))
    board.set_linear_velocity(np.zeros((1, 3)))
    board.set_angular_velocity(np.zeros((1, 3)))
    return board


def board_grasp(env, output, render, grasp_center_x=None, seed=42):
    env.reset(seed=seed)
    base = env.unwrapped
    contract = base.station.rockchip.contract
    regions = contract.get("grasp_regions", contract.get("interactions", {}).get("grasp_regions", []))
    if isinstance(regions, dict):
        regions = list(regions.values())
    if not regions:
        return {"executed": False, "reason": "Asset contract has no verified board grasp region"}
    region = dict(regions[0])
    if grasp_center_x is not None:
        region["center_m"] = [grasp_center_x, *region["center_m"][1:]]
        region["name"] = "explicit_local_probe_grasp_candidate"
        region["basis"] = "Explicit validation-script candidate after CAD edge review; not a UR7e finger-access claim"
    board = base.station.objects["board"]
    trace = Trace(base, output, render)
    trace.hold(0.4, [board])
    initial = _pose(board)
    center = region.get("center_m", region.get("position_m"))
    closing = np.asarray(region.get("closing_axis_local", [0, 1, 0]), dtype=float)
    up = np.asarray(region.get("approach_axis_local", [0, 0, 1]), dtype=float)
    if abs(np.dot(closing, up)) > 0.01:
        return {"executed": False, "reason": "Invalid grasp-region axes"}
    axes = np.column_stack([np.cross(closing, up), closing, up])
    grip = initial * rotation_pose(axes, center)
    width = region.get("grip_width_m")
    if width is None:
        return {"executed": False, "reason": "Verified grasp region is missing grip_width_m"}
    pads = FingerPads(base, "board", region.get("probe_pad_size_m", [0.010, 0.002, 0.003]))
    pads.target(grip, width + 0.006, immediate=True)
    trace.phase = "grasp_close"
    pads.move(trace, gap=width - 0.00015, seconds=0.6, objects=[board])
    bilateral = all(pads.contacts(board))
    trace.phase = "grasp_lift"
    pads.move(trace, frame=sapien.Pose(grip.p + [0, 0, 0.025], grip.q), seconds=1.0, objects=[board])
    trace.hold(0.25, [board])
    lift = float(_pose(board).p[2] - initial.p[2])
    trace.phase = "grasp_lower"
    pads.move(trace, frame=grip, seconds=1.0, objects=[board])
    trace.phase = "release"
    pads.move(trace, gap=width + 0.006, seconds=0.6, objects=[board])
    trace.hold(0.5, [board])
    released = not any(pads.contacts(board))
    result = {"executed": True, "passed": bilateral and lift > 0.018 and released,
              "initial_pose": pose_json(initial), "final_pose": pose_json(_pose(board)),
              "grasp_region_used": region, "bilateral_grasp_contact": bilateral, "actual_lift_m": lift, "released": released,
              "scope": "Frictional two-pad grasp/release of actual dynamic board; not a robot gripper policy"}
    pads.park()
    return trace.dump("board_grasp_release", result)


def plug_action(env, name, output, render, socket=None, seed=42):
    env.reset(seed=seed)
    base, s = env.unwrapped, env.unwrapped.station
    board = _board_setup(base)
    contract = s.rockchip.contract
    socket = name if socket is None else socket
    interface, plug = contract["interfaces"][socket], contract["plugs"][name]
    width = plug.get("grip_width_m")
    if width is None or "grip_center_m" not in plug:
        return {"executed": False, "reason": "Asset contract lacks verified plug grip width/center"}
    obj = s.objects[name + "_plug"]
    trace = Trace(base, output, render)
    trace.hold(0.4, [board])
    goal = mating_pose(_pose(board), interface, plug)
    outward = _pose(board).to_transformation_matrix()[:3, :3] @ np.asarray(interface["outward_axis_local"])
    initial = sapien.Pose(goal.p + outward * 0.020, goal.q)
    obj.set_pose(initial)
    obj.set_linear_velocity(np.zeros((1, 3)))
    obj.set_angular_velocity(np.zeros((1, 3)))
    grip = initial * sapien.Pose(plug["grip_center_m"])
    # The small support is a local test fixture under the free connector. It
    # lowers after the gripper closes, so gravity retention must be physical.
    bottom = initial.p[2] + _proxy_floor(contract, name + "_plug", initial.q)
    support = actor(base.scene, "local_probe_" + name + "_support",
                    lambda builder: box(builder, (0.012, 0.004, 0.002), color=(0.3, 0.3, 0.32, 1)),
                    sapien.Pose([grip.p[0], grip.p[1], bottom - 0.002]))
    for body in support._bodies:
        for shape in body.get_collision_shapes():
            shape.set_contact_offset(0.00005)
            shape.set_rest_offset(0)
    pads = FingerPads(base, name, plug.get("probe_pad_size_m", [0.010, 0.002, 0.006]))
    pads.target(grip, width + 0.004, immediate=True)
    trace.phase = "plug_grasp"
    pads.move(trace, gap=width - 0.00015, seconds=0.7, objects=[board, obj])
    bilateral = all(pads.contacts(obj))
    trace.phase = "lower_setup_support"
    for delta in np.linspace(0, 0.025, math.ceil(0.4 / base.scene.px.timestep)):
        for body in support._bodies:
            body.set_kinematic_target(sapien.Pose([grip.p[0], grip.p[1], bottom - 0.002 - delta]))
        trace.step([board, obj])
    trace.phase = "plug_hold_against_gravity"
    trace.hold(0.3, [board, obj])
    retained_error = float(np.linalg.norm(_pose(obj).p - initial.p))
    trace.phase = "insert"
    pads.move(trace, frame=goal * sapien.Pose(plug["grip_center_m"]), seconds=2.0, objects=[board, obj])
    trace.hold(0.2, [board, obj])
    seated = insertion_measurement(_pose(board), _pose(obj), interface, plug,
                                   _contact_pair(base.scene.get_contacts(), board, obj))
    insertion_pose = _pose(obj)
    trace.phase = "release_inserted_plug"
    pads.move(trace, gap=width + 0.004, seconds=0.5, objects=[board, obj])
    trace.phase = "released_connection_retention"
    retention_seconds = 10.0
    retention_drift = 0.0
    retention_unseated_steps = 0
    retention_max_axial_error = 0.0
    retention_max_lateral_error = 0.0
    retention_steps = math.ceil(retention_seconds / base.scene.px.timestep)
    for _ in range(retention_steps):
        trace.step([board, obj])
        sample = insertion_measurement(_pose(board), _pose(obj), interface, plug,
                                       _contact_pair(base.scene.get_contacts(), board, obj))
        retention_unseated_steps += int(not sample["seated"])
        retention_drift = max(retention_drift, float(np.linalg.norm(_pose(obj).p - insertion_pose.p)))
        retention_max_axial_error = max(retention_max_axial_error, abs(sample["axial_error_m"]))
        retention_max_lateral_error = max(retention_max_lateral_error, sample["lateral_error_m"])
    released_connection = insertion_measurement(_pose(board), _pose(obj), interface, plug,
                                                _contact_pair(base.scene.get_contacts(), board, obj))
    release_drift = float(np.linalg.norm(_pose(obj).p - insertion_pose.p))
    insertion_facts = base.measure_facts().to_dict()
    insertion_facts_pass = (insertion_facts["wrong_port"] if socket != name
                            else insertion_facts[name + "_connected"] and not insertion_facts["wrong_port"])
    trace.phase = "regrasp_inserted_plug"
    pads.move(trace, gap=width - 0.00015, seconds=0.6, objects=[board, obj])
    trace.phase = "withdraw"
    pads.move(trace, frame=grip, seconds=2.0, objects=[board, obj])
    trace.hold(0.2, [board, obj])
    withdrawn = insertion_measurement(_pose(board), _pose(obj), interface, plug,
                                      _contact_pair(base.scene.get_contacts(), board, obj))
    result = {"executed": True, "passed": bilateral and retained_error < 0.002 and seated["within_mating_envelope"] and released_connection["seated"] and not withdrawn["seated"] and insertion_facts_pass and retention_unseated_steps == 0,
              "plug": name, "socket": socket, "facts_at_insertion": insertion_facts,
              "expected_connection_facts_pass": insertion_facts_pass,
              "bilateral_grasp_contact": bilateral, "gravity_retention_error_m": retained_error,
              "initial_pose": pose_json(initial), "insertion_pose": pose_json(insertion_pose),
              "final_pose": pose_json(_pose(obj)), "pre_release_insertion": seated, "insertion": released_connection, "released_connection": released_connection,
              "release_drift_m": release_drift, "withdrawal": withdrawn,
              "retention": {"measured_seconds": retention_steps * base.scene.px.timestep,
                            "sampled_physics_steps": retention_steps,
                            "all_steps_seated": retention_unseated_steps == 0,
                            "unseated_steps": retention_unseated_steps,
                            "max_drift_from_inserted_pose_m": retention_drift,
                            "max_axial_error_m": retention_max_axial_error,
                            "max_lateral_error_m": retention_max_lateral_error},
              "board_final_pose": pose_json(_pose(board)),
              "scope": "Two-pad physical rigid connector insertion/withdrawal, no flexible cable force or electrical contact model"}
    pads.park()
    support.set_pose(sapien.Pose([0, 0, -2]))
    return trace.dump(name + ("_wrong_" + socket if socket != name else "") + "_insert_withdraw", result)


def mr_action(env, output, render, seed=42):
    env.reset(seed=seed)
    base, s = env.unwrapped, env.unwrapped.station
    board = _board_setup(base)
    record = s.rockchip.contract["interfaces"]["mr"]
    trace = Trace(base, output, render)
    trace.hold(0.3, [board])
    normal = _pose(board).to_transformation_matrix()[:3, :3] @ np.asarray(record.get("normal_local", [0, 0, 1]))
    center = (_pose(board) * sapien.Pose(record["position_m"])).p
    top = center + normal * np.asarray(record["size_m"])[2] / 2
    radius = 0.0014
    initial = top + normal * (radius + 0.006)
    builder = base.scene.create_actor_builder()
    builder.initial_pose = sapien.Pose(initial)
    builder.add_sphere_collision(radius=radius, material=sapien.physx.PhysxMaterial(0.7, 0.6, 0))
    builder.add_sphere_visual(radius=radius, material=sapien.render.RenderMaterial(base_color=[0.85, 0.55, 0.25, 1]))
    probe = builder.build_kinematic(name="local_probe_mr")
    for body in probe._bodies:
        for shape in body.get_collision_shapes():
            shape.set_contact_offset(0.00005)
    pressed = False
    trace.phase = "mr_press"
    target = top + normal * (radius - 0.00010)
    for t in np.linspace(0, 1, math.ceil(0.7 / base.scene.px.timestep) + 1)[1:]:
        for body in probe._bodies:
            body.set_kinematic_target(sapien.Pose((1 - t) * initial + t * target))
        trace.step([board])
        pressed |= _mr_contact(s, base.scene.get_contacts(), _entities(probe))
    trace.hold(0.3, [board])
    pressed |= _mr_contact(s, base.scene.get_contacts(), _entities(probe))
    trace.phase = "mr_release"
    for t in np.linspace(0, 1, math.ceil(0.7 / base.scene.px.timestep) + 1)[1:]:
        for body in probe._bodies:
            body.set_kinematic_target(sapien.Pose((1 - t) * target + t * initial))
        trace.step([board])
    trace.hold(0.2, [board])
    released = not _mr_contact(s, base.scene.get_contacts(), _entities(probe))
    probe.set_pose(sapien.Pose([0, 0, -2]))
    return trace.dump("mr_press_release", {"executed": True, "passed": pressed and released,
                      "physical_mr_press_contact": pressed, "released": released,
                      "board_final_pose": pose_json(_pose(board)),
                      "scope": "Contact probe on board MR region; no electrical switch travel/force characterization"})


def host_action(env, output, render, seed=42):
    """Measure the existing host fact with a compliant laboratory fingertip.

    The host key is kinematic. A second kinematic contact shape would not
    produce the force required by the production predicate, so a collision-free
    kinematic guide drives a small dynamic tip through a compliant joint. Only
    the diagnostic agent's fingertip reference is substituted; measurement code,
    contact thresholds and task geometry are unchanged.
    """
    env.reset(seed=seed)
    base, s = env.unwrapped, env.unwrapped.station
    host = s.rockchip.host_start
    board = s.objects["board"]
    trace = Trace(base, output, render)
    radius = 0.003
    normal = _pose(host).to_transformation_matrix()[:3, :3] @ np.array([0.0, 0.0, 1.0])
    # The independent runtime host key has half-height 4 mm. This is an
    # original fixture dimension, unrelated to the board's MR geometry.
    top = (_pose(host) * sapien.Pose([0, 0, 0.004])).p
    initial = top + normal * (radius + 0.008)
    target = top + normal * (radius - 0.0002)
    guide_builder = base.scene.create_actor_builder()
    guide_builder.initial_pose = sapien.Pose(initial)
    guide = guide_builder.build_kinematic(name="local_probe_host_guide")
    tip_builder = base.scene.create_actor_builder()
    tip_builder.initial_pose = sapien.Pose(initial)
    tip_builder.add_sphere_collision(radius=radius, material=sapien.physx.PhysxMaterial(0.7, 0.6, 0))
    tip_builder.add_sphere_visual(radius=radius, material=sapien.render.RenderMaterial(base_color=[0.85, 0.55, 0.25, 1]))
    tip_builder.set_mass_and_inertia(0.02, sapien.Pose(), [7.2e-8] * 3)
    tip = tip_builder.build(name="local_probe_host_tip")
    for body in tip._bodies:
        body.disable_gravity = True
        for shape in body.get_collision_shapes():
            shape.set_contact_offset(0.00005)
            shape.set_rest_offset(0)
    drive = base.scene.create_drive(guide, sapien.Pose(), tip, sapien.Pose())
    for joint in drive._objs:
        joint.set_drive_property_x(1000.0, 12.0, 3.0)
        joint.set_drive_property_y(1000.0, 12.0, 3.0)
        joint.set_drive_property_z(1000.0, 12.0, 3.0)
    agent = base.active_agents[0]
    original_finger = agent.finger1_link
    samples, edges = [], []
    previous = False
    objects = [host, board, guide, tip]

    def sample():
        nonlocal previous
        facts = base.measure_facts()
        physical = bool(_contact_pair(base.scene.get_contacts(), tip, host))
        force = float(np.linalg.norm(base.scene.get_pairwise_contact_forces(tip, host).cpu().numpy()))
        record = {"time_s": trace.tick * base.scene.px.timestep, "phase": trace.phase,
                  "host_start_pressed": facts.host_start_pressed, "mr_pressed": facts.mr_pressed,
                  "physical_host_contact": physical, "host_contact_force_n": force}
        samples.append(record)
        if facts.host_start_pressed != previous:
            edges.append(record)
        previous = facts.host_start_pressed

    def move(start, end, seconds):
        for t in np.linspace(0, 1, math.ceil(seconds / base.scene.px.timestep) + 1)[1:]:
            for body in guide._bodies:
                body.set_kinematic_target(sapien.Pose((1 - t) * start + t * end))
            trace.step(objects)
            sample()

    try:
        # Use the complete production facts path, including its real force
        # query. No fact values or contact methods are replaced by the test.
        agent.finger1_link = tip
        trace.phase = "host_clear"
        for _ in range(math.ceil(0.2 / base.scene.px.timestep)):
            trace.step(objects)
            sample()
        trace.phase = "host_press"
        move(initial, target, 0.7)
        trace.phase = "host_hold"
        for _ in range(math.ceil(0.3 / base.scene.px.timestep)):
            trace.step(objects)
            sample()
        trace.phase = "host_release"
        move(target, initial, 0.7)
        trace.phase = "host_clear_after_release"
        for _ in range(math.ceil(0.2 / base.scene.px.timestep)):
            trace.step(objects)
            sample()
    finally:
        agent.finger1_link = original_finger
    pressed = any(row["host_start_pressed"] and row["physical_host_contact"] and row["host_contact_force_n"] > 0.02 for row in samples)
    released = bool(samples and not samples[-1]["host_start_pressed"] and not samples[-1]["physical_host_contact"])
    clear_before = all(not row["host_start_pressed"] for row in samples if row["phase"] == "host_clear")
    mr_clear = all(not row["mr_pressed"] for row in samples)
    edge_sequence = [row["host_start_pressed"] for row in edges]
    result = {"executed": True, "passed": pressed and released and clear_before and mr_clear and edge_sequence == [True, False],
              "physical_host_press_contact": pressed, "released": released, "clear_before_press": clear_before,
              "mr_false_throughout": mr_clear, "fact_edge_sequence": edge_sequence, "fact_edges": edges,
              "max_host_contact_force_n": max(row["host_contact_force_n"] for row in samples),
              "measurement_path": "base.measure_facts() with one diagnostic fingertip reference substituted, restored afterward; force/contact query unchanged",
              "probe": {"dynamic_tip_radius_m": radius, "dynamic_tip_mass_kg": 0.02,
                        "guide": "collision-free kinematic target", "joint_stiffness_n_m": 1000.0,
                        "joint_damping_n_s_m": 12.0, "joint_force_limit_n": 3.0, "gravity_disabled": True},
              "host_initial_pose": pose_json(_pose(host)), "host_final_pose": pose_json(_pose(host)),
              "facts_samples": samples,
              "scope": "Compliant laboratory fingertip press/release of independent physical host key; no UR7e reachability, real keyboard travel or task episode"}
    for obj in (guide, tip):
        obj.set_pose(sapien.Pose([0, 0, -2]))
    return trace.dump("host_press_release", result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--board-grasp-center-x", type=float, help="Explicit CAD-reviewed local probe grasp candidate; leaves asset contract unchanged")
    parser.add_argument("--socket", choices=("power", "usb"), help="Explicit socket for a local power/USB action, including wrong-port contact verification")
    parser.add_argument("--action", choices=("all", "board", "power", "usb", "mr", "host"), default="all")
    args = parser.parse_args()
    if args.socket is not None and args.action not in ("power", "usb"):
        parser.error("--socket requires --action power or --action usb")
    args.output.mkdir(parents=True, exist_ok=True)
    load_contract()
    options = {} if args.render else {"obs_mode": "state_dict", "render_backend": "none"}
    env = gym.make("SciSim-RockchipFlash-v0", lab_config=asdict(LabConfig(randomize=False, interactive=True)), render_mode="rgb_array", **options)
    report = {"scope": "Local physical laboratory probes; not expert execution", "actions": {},
              "seed": args.seed,
              "selection": {"action": args.action, "socket": args.socket, "board_grasp_center_x": args.board_grasp_center_x},
              "pad_friction_estimate": {"static": 1.0, "dynamic": 0.8},
              "limitations": ["Simple probes do not establish UR7e gripper reachability", "Kinematic probes idealize actuator stiffness; measured contact forces are diagnostic and no damage model is simulated", "No flexible cable physics", "No connector spring/detent/electrical contact model"]}
    try:
        env.reset(seed=args.seed)
        base = env.unwrapped
        report["asset_metadata"] = base.station.asset_metadata
        report["environment"] = {"physics_backend": base.scene.backend.sim_backend,
                                 "render_backend": base.scene.backend.render_backend,
                                 "simulation_frequency_hz": base.lab_config.sim_freq,
                                 "control_frequency_hz": base.lab_config.fps}
        functions = {"board": lambda *a: board_grasp(*a, grasp_center_x=args.board_grasp_center_x, seed=args.seed), "power": lambda *a: plug_action(a[0], "power", *a[1:], socket=args.socket, seed=args.seed),
                     "usb": lambda *a: plug_action(a[0], "usb", *a[1:], socket=args.socket, seed=args.seed), "mr": lambda *a: mr_action(*a, seed=args.seed),
                     "host": lambda *a: host_action(*a, seed=args.seed)}
        for name, action in functions.items():
            if args.action not in ("all", name):
                continue
            try:
                report["actions"][name] = action(env, args.output, args.render)
                print(json.dumps({"action": name, "executed": report["actions"][name].get("executed"), "passed": report["actions"][name].get("passed")}), flush=True)
            except (RuntimeError, ValueError, AssertionError, KeyError, OSError) as error:
                report["actions"][name] = {"executed": False, "passed": False, "error": f"{type(error).__name__}: {error}"}
        report["passed"] = bool(report["actions"]) and all(item.get("passed", False) for item in report["actions"].values())
    finally:
        env.close()
        (args.output / "contact_report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
