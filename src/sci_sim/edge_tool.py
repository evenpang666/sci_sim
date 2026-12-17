"""Passive parallel-plate tips for the existing Robotiq four-bar gripper.

The MIT-licensed PASCAL 1 mm Finger CAD supplies the 5 x 25 x 1 mm plate.
The 2F-85 shoulder, channel and flush fasteners are local designs. The
collision union includes the mounting area and the 5 mm exposed tip.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np

from .config import asset_root, bundled_asset_root

GLASS_TASKS = frozenset(("slide_cleaning", "spin_coating"))
# Full box dimensions and link-local centres in mm. Both pad frames use
# local -Y toward the workpiece, and +Z toward the free end. Distal faces
# end at the original tool length so other tasks keep the same TCP.
PAD_SECTIONS = (
    ("back", (22, 6.35, 27.5), (0, 0, -5)),
    ("neck", (9, 6.35, 5), (0, 0, 11.25)),
    ("blade", (5, 1, 5), (0, -2.675, 16.25)),
)


def _metres(values):
    return " ".join(f"{x * 0.001:.9f}" for x in values)


def _write_if_changed(path, raw):
    if path.exists() and path.read_bytes() == raw:
        return
    with NamedTemporaryFile(dir=path.parent, delete=False) as temp:
        temp.write(raw)
    Path(temp.name).replace(path)


def _pad_visuals(link, side):
    """Seat the original 25 mm plate in a 20 mm channel in the local adapter."""
    graphite = "0.20 0.26 0.30 1"
    steel = "0.77 0.81 0.85 1"

    def visual(name, xyz, color, rpy="0 0 0"):
        label = f"{side}_{name}"
        shape = ET.SubElement(link, "visual", name=label)
        ET.SubElement(shape, "origin", xyz=_metres(xyz), rpy=rpy)
        geometry = ET.SubElement(shape, "geometry")
        mat = ET.SubElement(shape, "material", name="edge_" + label)
        ET.SubElement(mat, "color", rgba=color)
        return geometry

    def block(name, size, xyz, color=graphite):
        ET.SubElement(visual(name, xyz, color), "box", size=_metres(size))

    block("backing", (22, 5.35, 27.5), (0, 0.5, -5))
    block("heel", (22, 1, 12.5), (0, -2.675, -12.5))
    block("shoulder", (9, 5.35, 5), (0, 0.5, 11.25), "0.34 0.41 0.46 1")
    for k, sign in enumerate((-1, 1)):
        block(f"guide_{k}", (8.5, 1, 15), (sign * 6.75, -2.675, 1.25))
        block(f"lip_{k}", (2, 1, 5), (sign * 3.5, -2.675, 11.25), "0.34 0.41 0.46 1")

    # STL coordinates in mm: tip at Y=0, fixing holes at Y=17 and 22.
    plate = visual("pascal", (-2.5, -3.175, 18.75), steel, "-1.57079632679 0 0")
    ET.SubElement(plate, "mesh", filename="pascal_finger.stl", scale=".001 .001 .001")
    for i, height in enumerate((1.75, -3.25)):
        # Flush screw proxies fill the mounting holes in the installed plate.
        head = visual(f"screw_{i}", (0, -2.675, height), "0.32 0.36 0.41 1", "1.57079632679 0 0")
        ET.SubElement(head, "cylinder", radius=".00168", length=".00098")
        block(f"slot_{i}", (2.0, 0.01, 0.31), (0, -3.17, height), ".07 .09 .13 1")


def ensure_edge_tool(model: str) -> Path:
    """Write a sibling URDF/SRDF, so PhysX and MPlib see identical tips."""
    folder = asset_root() / "robots" / model
    source = folder / "robot.urdf"
    dest = folder / "robot_pascal.urdf"
    insert = bundled_asset_root() / "labware" / "pascal"
    _write_if_changed(
        folder / "pascal_finger.stl", (insert / "20210630_1mm_Finger.STL").read_bytes()
    )
    _write_if_changed(folder / "pascal_finger.LICENSE", (insert / "LICENSE").read_bytes())
    tree = ET.parse(source)
    for side in ("left", "right"):
        link = tree.find(f'link[@name="{side}_inner_finger_pad"]')
        if link is None:
            raise ValueError(f"Missing 2F-85 {side} finger pad in {source}")
        for element in list(link):
            if element.tag in ("visual", "collision"):
                link.remove(element)
        _pad_visuals(link, side)
        # Each contact box exactly spans a section of the installed assembly.
        for label, size, xyz in PAD_SECTIONS:
            shape = ET.SubElement(link, "collision", name=f"{side}_{label}")
            ET.SubElement(shape, "origin", xyz=_metres(xyz), rpy="0 0 0")
            ET.SubElement(ET.SubElement(shape, "geometry"), "box", size=_metres(size))
    ET.indent(tree)
    _write_if_changed(dest, ET.tostring(tree.getroot(), encoding="utf-8", xml_declaration=True))
    _write_if_changed(dest.with_suffix(".srdf"), source.with_suffix(".srdf").read_bytes())
    return dest


# Measured unloaded 2F-85 jaw gaps: 27.15 mm at 0.575 and ~25 mm at 0.594.
# The limited closing command avoids the high preload of a fully closed jaw.
ENTRY = 0.575
PINCH = 0.595


def pinch(expert, arm, glass):
    from .planning import PlanningFailure

    for q in np.linspace(ENTRY, PINCH, 17)[1:]:
        expert.grippers[arm] = float(q)
        expert.step()
    expert.hold(0.2)
    if not expert.base.last_facts.edge_grasp or expert.base.last_facts.edge_arm != arm:
        raise PlanningFailure("glass_edge_grasp_not_established")
    expert.carrying_glass = arm


def release(expert, arm):
    if expert.carrying_glass != arm:
        raise RuntimeError("Cannot release the substrate from a different arm")
    expert.carrying_glass = None
    expert.ease_open(arm, ENTRY)


def _contact_local(body, point, timestep):
    # PhysX contact points belong to the beginning of the last solver substep.
    # Use the post-step twist to express them in the moving part's frame.
    pose = body.entity.pose
    radius = point.position - pose.p
    velocity = body.linear_velocity + np.cross(body.angular_velocity, radius)
    rotation = pose.to_transformation_matrix()[:3, :3]
    return (radius + timestep * velocity) @ rotation, point.normal @ rotation


def edge_side(point, normal, tip_point):
    """Sign of the contacted vertical glass edge, or zero for an invalid contact."""
    from .substrate_tray import SIDE, THICKNESS

    x, y, z = point
    u, v, w = tip_point
    # Tolerance for the numerical manifold, much smaller than the 2 mm edge.
    tol = 0.00020
    on_edge = (
        abs(abs(x) - SIDE / 2) <= tol
        and abs(y) <= SIDE / 2 + tol
        and -tol <= z <= THICKNESS + tol
        and abs(normal[0]) > 0.97
    )
    on_tip = (
        abs(u) <= 0.0025 + tol and abs(v + 0.003175) <= tol and 0.01375 - tol <= w <= 0.01875 + tol
    )
    return int(np.sign(x)) if on_edge and on_tip else 0


class EdgeContacts:
    """Collect all PhysX samples of one control period, including brief impacts."""

    def __init__(self, env):
        self.station = env.station
        self.glass = self.station.objects["substrate"]
        self.body = self.glass._bodies[0]
        self.dt = env.scene.px.timestep
        self.pads = {
            link._bodies[0].entity: (arm, index)
            for arm, agent in enumerate(env.active_agents)
            for index, link in enumerate((agent.finger1_link, agent.finger2_link))
        }
        self.robot_owner = {
            link._bodies[0].entity: i
            for i, agent in enumerate(env.agent.agents)
            for link in agent.robot.get_links()
        }
        self.robot = self.robot_owner.keys()
        source = self.station.upstream or self.station
        self.neighbours = {o._bodies[0].entity for o in source.stock.values()}
        self.seat = source.fixtures["source_rack"]._bodies[0].entity
        self.top = self.disturbed = False
        self.readings = []
        self.external = {}
        self.interarm = {}
        # Log paired physical pad support on the two nested payloads.
        self.containers = (
            {self.station.objects[k]._bodies[0].entity: k for k in ("slide_rack", "di_beaker")}
            if self.station.rack_uv and self.station.task == "slide_cleaning"
            else {}
        )
        self.loads = {name: [] for name in self.containers.values()}
        self.lid_sealed = True
        self.uv_hood = (
            self.station.chem["uv"]["links"]["hood"]._bodies[0].entity
            if self.station.rack_uv and self.station.task == "spin_coating"
            else None
        )

    def sample(self, contacts):
        # Last axis: negative/positive local X edge. Preserve independent pad loads.
        loads = np.zeros((2, 2, 2))
        if self.uv_hood is not None and abs(float(self.uv_hood.pose.q[1])) > 0.006:
            self.lid_sealed = False
        support = {name: np.zeros((2, 2)) for name in self.loads}
        for c in contacts:
            a, b = c.bodies
            if self.station.rack_uv and a.entity in self.robot and b.entity in self.robot:
                first, second = self.robot_owner[a.entity], self.robot_owner[b.entity]
                if first != second:
                    force = sum(abs(float(p.impulse @ p.normal)) for p in c.points) / self.dt
                    if force > 0.001:
                        key = f"{first}/{a.entity.name} - {second}/{b.entity.name}"
                        self.interarm[key] = max(force, self.interarm.get(key, 0.0))
            if self.station.rack_uv and (a.entity in self.robot) != (b.entity in self.robot):
                robot, item = (
                    (a.entity, b.entity) if a.entity in self.robot else (b.entity, a.entity)
                )
                force = sum(abs(float(p.impulse @ p.normal)) for p in c.points) / self.dt
                if force > 0.001:
                    pair = (robot, item)
                    self.external[pair] = max(force, self.external.get(pair, 0.0))
                    if item in self.containers and robot in self.pads:
                        support[self.containers[item]][self.pads[robot]] += force
            if (a.entity in self.neighbours or b.entity in self.neighbours) and (
                self.seat not in (a.entity, b.entity)
                and any(np.linalg.norm(p.impulse) > 0.001 * self.dt for p in c.points)
            ):
                self.disturbed = True
            if b.entity == self.body.entity:
                a, b = b, a
            if a.entity != self.body.entity or b.entity not in self.robot:
                continue
            for pt in c.points:
                force = abs(float(pt.impulse @ pt.normal)) / self.dt
                if force < 0.0001:
                    continue
                local, normal = _contact_local(self.body, pt, self.dt)
                if abs(normal[2]) > 0.95 and local[2] > 0.001 and force > 0.001:
                    self.top = True
                if b.entity not in self.pads:
                    continue
                arm, finger = self.pads[b.entity]
                tip, _ = _contact_local(b, pt, self.dt)
                sign = edge_side(local, normal, tip)
                if sign:
                    loads[arm, finger, int(sign > 0)] += force
        for name, forces in support.items():
            self.loads[name].append(float(max(min(row) for row in forces)))
        self.readings.append(loads)

    def pairs(self, arm):
        """Opposing edge forces (−X, +X) from different blades at every substep."""

        def pair(row):
            a, b = row[arm]
            return max(((float(a[0]), float(b[1])), (float(b[0]), float(a[1]))), key=min)

        return [pair(row) for row in self.readings]


def measure_edges(env, facts, contacts):
    """Require continuous opposing load plus an independent ManiSkill grasp check."""
    window = getattr(env, "_edge_contacts", None)
    if window is None or window.station is not env.station or not window.readings:
        # Reset and the switch of active arms do not advance the simulator.
        window = EdgeContacts(env)
        window.sample(contacts)
    facts.top_face_contact = window.top
    facts.stock_contact = facts.stock_disturbed = window.disturbed
    for arm in (0, 1):
        pairs = window.pairs(arm)
        pressure = min(map(min, pairs))
        if (
            pressure > 0.02
            and env.active_agents[arm].is_grasping(window.glass, min_force=0.02).item()
        ):
            facts.edge_arm = arm
            facts.edge_force_n = pressure
            facts.edge_grasp = True
    facts.substrate_held = env.is_held(window.glass)
