"""FPGA carrier test fixture with free rigid parts and contact-operated controls.

Protocol reference: Digilent Basys 3 reference manual, sections 1 and 2.
This is a generic robot-sized fixture, not a Basys 3 model or removable BGA.
Cable bodies and LEDs are visual only; plugs/carrier/socket have collisions.
"""

from dataclasses import dataclass, field

import numpy as np
import sapien

from ....asset_runtime.primitives import (
    BLUE,
    DARK,
    ORANGE,
    STEEL,
    WHITE,
    actor,
    box,
    cylinder,
    material,
)

SOURCE = "https://digilent.com/reference/_media/basys3:basys3_rm.pdf"
PCB = (0.035, 0.32, 0.20, 1)
GOLD = (0.85, 0.64, 0.18, 1)
TARGETS = {
    "chip": [-0.055, 0.015, 0.066],
    "power_plug": [0.085, -0.050, 0.086],
    "jtag_plug": [0.085, 0.065, 0.086],
}
HOMES = {
    "chip": ("source_rack", [0, 0, 0.066]),
    "power_plug": ("target_rack", [0, -0.055, 0.086]),
    "jtag_plug": ("target_rack", [0, 0.055, 0.086]),
}
BUTTONS = {
    "power": [-0.105, -0.145, 0.043],
    "program": [0, -0.145, 0.043],
    "test": [0.105, -0.145, 0.043],
}
LIGHTS = {
    "power": [-0.12, 0.105, 0.035],
    "done": [-0.07, 0.105, 0.035],
    "pass": [-0.02, 0.105, 0.035],
    "fault": [0.03, 0.105, 0.035],
}


@dataclass
class FPGAHardware:
    buttons: dict = field(default_factory=dict)
    lights: dict = field(default_factory=dict)
    cables: dict = field(default_factory=dict)


def draw_chip(b):
    # 70 x 50 mm carrier with an exposed chip and a raised grippable package.
    box(b, (0.035, 0.025, 0.006), color=PCB, density=600)
    box(b, (0.018, 0.015, 0.009), (0, 0, 0.015), DARK, density=600)
    box(b, (0.012, 0.010, 0.0004), (0, 0, 0.0244), STEEL, collision=False)
    cylinder(b, 0.002, 0.0005, (-0.014, -0.011, 0.0245), WHITE, collision=False)
    for x in np.linspace(-0.028, 0.028, 9):
        for y in (-0.023, 0.023):
            box(b, (0.0015, 0.002, 0.0003), (x, y, 0.0063), GOLD, collision=False)
    for x in (-0.028, 0.028):
        box(b, (0.002, 0.010, 0.001), (x, 0, 0.007), STEEL, collision=False)
    for x in np.linspace(-0.024, 0.024, 7):
        box(b, (0.0003, 0.004, 0.0001), (x, 0.018, 0.00615), GOLD, collision=False)
        box(b, (0.0003, 0.004, 0.0001), (x, -0.018, 0.00615), GOLD, collision=False)
    for x in (-0.031, 0.031):
        for y in (-0.020, 0.020):
            cylinder(b, 0.0015, 0.0002, (x, y, 0.0063), GOLD, collision=False)
            cylinder(b, 0.0007, 0.00025, (x, y, 0.00635), DARK, collision=False)


def draw_plug(b, power):
    color = ORANGE if power else BLUE
    box(b, (0.018, 0.013, 0.018), color=color, density=700)
    # Asymmetric insertion tongue; its orientation must match the socket.
    box(b, (0.011, 0.007, 0.012), (0.003, 0, -0.030), STEEL, density=700)
    box(b, (0.012, 0.003, 0.0005), (0, -0.010, 0.0185), WHITE, collision=False)
    for x in (-0.006, 0, 0.006):
        box(b, (0.001, 0.007, 0.0005), (x, 0, -0.042), GOLD, collision=False)


def chip_nest(b, center=(0, 0, 0)):
    p = np.array(center)
    box(b, (0.030, 0.020, 0.030), p + [0, 0, 0.030], DARK)
    # Corner guides leave the middle of each edge open for the fingers.
    for x in (-0.038, 0.038):
        for y in (-0.027, 0.027):
            box(b, (0.002, 0.004, 0.006), p + [x, y, 0.062], WHITE)
    cylinder(b, 0.003, 0.0005, p + [-0.038, -0.027, 0.0685], ORANGE, collision=False)


def plug_nest(b, center, power):
    p = np.array(center)
    color = ORANGE if power else BLUE
    # Load-bearing bottom and four walls form a real, open insertion slot.
    box(b, (0.023, 0.019, 0.0215), p + [0, 0, 0.0215], DARK)
    for x in (-0.013, 0.019):
        box(b, (0.002, 0.019, 0.011), p + [x, 0, 0.054], color)
    for y in (-0.012, 0.012):
        box(b, (0.015, 0.002, 0.011), p + [0.003, y, 0.054], color)


def build_fpga_test(scene, s, initial):
    s.fpga = FPGAHardware()
    s.instrument_size = (0.32, 0.34, 0.11)
    s.target_local.update(TARGETS)
    s.asset_metadata = {
        "source": SOURCE,
        "model": "Generic FPGA carrier test fixture",
        "size_xyz_m": list(s.instrument_size),
        "dimension_basis": "Robot-sized design assumptions; not manufacturer CAD",
        "protocol": "Seat carrier; connect power/JTAG; power on; configure; test; power off",
        "physics": "Free carrier and rigid keyed plugs; contact seating and button edges",
        "abstraction": "Decorative cables; timed configuration/test; no HDL, electrical, ESD or flexible-cable solver",
        "power": "Illustrative 5 V external supply; voltage is not a control variable",
        "carrier": "70 x 50 mm carrier, fixed FPGA package; not a removable bare BGA",
    }

    def fixture(b):
        box(b, (0.16, 0.17, 0.012), (0, 0, 0.012), WHITE)
        box(b, (0.15, 0.09, 0.001), (0, 0.025, 0.025), PCB, collision=False)
        chip_nest(b, [*TARGETS["chip"][:2], 0])
        for name in ("power_plug", "jtag_plug"):
            plug_nest(b, [*TARGETS[name][:2], 0], name == "power_plug")
        for name, point in BUTTONS.items():
            box(b, (0.027, 0.020, 0.006), np.array(point) - [0, 0, 0.010], DARK)
            # Power symbol / program bars / test triangle are simple silkscreen marks.
            marks = {"power": 1, "program": 2, "test": 3}[name]
            for i in range(marks):
                box(
                    b,
                    (0.002, 0.004, 0.0003),
                    np.array(point) + [(i - (marks - 1) / 2) * 0.006, -0.020, -0.010],
                    DARK,
                    collision=False,
                )
        for point in LIGHTS.values():
            cylinder(b, 0.006, 0.003, point, DARK, collision=False)

    s.machine = actor(scene, s.prefix + "fpga_fixture", fixture, initial)
    s.fixtures["source_rack"] = actor(
        scene,
        s.prefix + "chip_tray",
        lambda b: (box(b, (0.06, 0.05, 0.004), (0, 0, 0.004), BLUE), chip_nest(b)),
        initial,
    )

    def cable_rack(b):
        box(b, (0.06, 0.10, 0.004), (0, 0, 0.004), WHITE)
        for name in ("power_plug", "jtag_plug"):
            plug_nest(b, [*HOMES[name][1][:2], 0], name == "power_plug")

    s.fixtures["target_rack"] = actor(scene, s.prefix + "cable_rack", cable_rack, initial)

    def controller(b):
        box(b, (0.11, 0.09, 0.035), (0, 0, 0.035), DARK)
        box(b, (0.09, 0.065, 0.001), (0, 0, 0.071), STEEL, collision=False)
        box(
            b, (0.055, 0.030, 0.001), (-0.025, 0.015, 0.073), (0.08, 0.30, 0.38, 1), collision=False
        )
        # State-driven display is attached by instrument_feedback.
        for x in (0.035, 0.055, 0.075):
            cylinder(b, 0.005, 0.001, (x, 0.015, 0.074), BLUE, collision=False)

    s.fixtures["controller"] = actor(scene, s.prefix + "test_host_5v", controller, initial)
    s.objects["chip"] = actor(scene, s.prefix + "fpga_carrier", draw_chip, initial, dynamic=True)
    for name in ("power_plug", "jtag_plug"):
        s.objects[name] = actor(
            scene,
            s.prefix + name,
            lambda b, power=name == "power_plug": draw_plug(b, power),
            initial,
            dynamic=True,
        )
    for name in BUTTONS:
        color = {"power": ORANGE, "program": BLUE, "test": (0.12, 0.72, 0.35, 1)}[name]
        s.fpga.buttons[name] = actor(
            scene,
            s.prefix + name + "_button",
            lambda b, c=color: box(b, (0.014, 0.012, 0.004), color=c),
            initial,
        )
    s.button = s.fpga.buttons["test"]
    s.button_local = np.array(BUTTONS["test"])
    for name in LIGHTS:
        color = {
            "power": ORANGE,
            "done": BLUE,
            "pass": (0.1, 1, 0.25, 1),
            "fault": (1, 0.1, 0.1, 1),
        }[name]
        s.fpga.lights[name] = actor(
            scene,
            s.prefix + name + "_light",
            lambda b, c=color: cylinder(b, 0.005, 0.001, color=c, collision=False, emission=0.8),
            initial,
        )
    for name in ("power_plug", "jtag_plug"):

        def cable(b, c=ORANGE if name == "power_plug" else BLUE):
            b.add_capsule_visual(radius=0.0025, half_length=0.014, material=material(c))

        s.fpga.cables[name] = [
            actor(scene, s.prefix + name + f"_wire{i}", cable, initial) for i in range(24)
        ]
    return s


def reset_station(s, layout):
    from ....task_state import TaskState

    for name, obj in s.fixtures.items():
        obj.set_pose(sapien.Pose(s.world(layout[name])))
    s.machine.set_pose(sapien.Pose(s.world(layout["instrument"])))
    for name, obj in s.objects.items():
        fixture, offset = HOMES[name]
        obj.set_pose(sapien.Pose(s.world(np.array(layout[fixture]) + offset)))
        obj.set_linear_velocity(np.zeros((1, 3)))
        obj.set_angular_velocity(np.zeros((1, 3)))
    for name, button in s.fpga.buttons.items():
        button.set_pose(sapien.Pose(s.instrument_point(BUTTONS[name])))
    update_visuals(s, TaskState("fpga_test"))


def measure_fpga_facts(base, facts):
    from ....env import array

    s = base.station

    def seated(name):
        obj = s.objects[name]
        rotation = array(obj.pose.to_transformation_matrix())[0, :3, :3]
        return bool(
            base.close_to(obj, s.instrument_point(TARGETS[name]), 0.005, 0.004)
            and rotation[0, 0] > 0.985
            and rotation[2, 2] > 0.985
            and base.contact(obj, s.machine)
            and not base.is_held(obj)
        )

    facts.chip_seated = seated("chip")
    facts.power_connected = seated("power_plug")
    facts.jtag_connected = seated("jtag_plug")
    for name, attribute in [
        ("power", "power_button_contact"),
        ("program", "program_button_contact"),
        ("test", "button_contact"),
    ]:
        setattr(
            facts,
            attribute,
            any(
                base.contact(link, s.fpga.buttons[name])
                for a in base.active_agents
                for link in (a.finger1_link, a.finger2_link)
            ),
        )


def update_visuals(s, state):
    enabled = {
        "power": state.powered,
        "done": state.powered and state.configured,
        "pass": state.powered and state.has_tested,
        "fault": state.failed,
    }
    for name, light in s.fpga.lights.items():
        light.set_pose(
            sapien.Pose(
                s.instrument_point(np.array(LIGHTS[name]) + [0, 0, 0.003])
                if enabled[name]
                else s.world([0, 0, -2])
            )
        )
    # Overlapping capsule segments are a visual cable route. They exert no force.
    for name, segments in s.fpga.cables.items():
        start = s.world(
            np.array(s.layout["controller"])
            + [-0.06 if name == "power_plug" else 0.06, -0.07, 0.07]
        )
        end = np.asarray(s.objects[name].pose.p)[0] + [0, 0, 0.021]
        points = np.array(
            [
                (1 - t) * start + t * end + [0, 0, 0.035 * np.sin(np.pi * t)]
                for t in np.linspace(0, 1, len(segments) + 1)
            ]
        )
        for segment, a, b in zip(segments, points[:-1], points[1:]):
            direction = b - a
            direction /= max(np.linalg.norm(direction), 1e-8)
            # Quaternion rotating the capsule's local X to the segment direction.
            q = np.r_[1 + direction[0], 0, -direction[2], direction[1]]
            q = q / np.linalg.norm(q) if np.linalg.norm(q) > 1e-6 else [0, 0, 0, 1]
            segment.set_pose(sapien.Pose((a + b) / 2, q))


def run_fpga_test(expert):
    from ....planning import PlanningFailure, downward, sp

    s = expert.base.station
    expert.move(1, downward(s.world([0.45, -0.25, 1.20])))
    for name, arm in [("chip", 0), ("power_plug", 1), ("jtag_plug", 1)]:
        expert.operation = "insert_" + name
        obj = s.objects[name]
        offset = [0, 0, 0.025 if name == "chip" else 0.010]
        target = sp(obj.pose) * downward(offset)
        expert.gripper(arm, False)
        expert.move(arm, sapien.Pose(target.p + [0, 0, 0.14], target.q))
        expert.move(arm, target, linear=True, touch=[obj])
        expert.gripper(arm, True)
        if not expert.base.is_held(obj):
            raise PlanningFailure(name + ": grasp_not_established")
        expert.payloads[arm] = obj
        expert.payload_contacts[arm] = [s.fixtures[HOMES[name][0]]]
        expert.move(arm, sapien.Pose(target.p + [0, 0, 0.14], target.q), linear=True)
        expert.payload_contacts[arm] = []
        destination = s.instrument_point(TARGETS[name])
        relative = sp(obj.pose).inv() * sp(expert.agents[arm].tcp.pose)
        goal = sapien.Pose(destination) * relative
        expert.move(arm, sapien.Pose(goal.p + [0, 0, 0.14], goal.q))
        for height in (0.06, 0.025, 0.008, 0.001):
            relative = sp(obj.pose).inv() * sp(expert.agents[arm].tcp.pose)
            goal = sapien.Pose(destination + [0, 0, height]) * relative
            expert.payload_contacts[arm] = [s.machine]
            expert.move(arm, goal, linear=True)
        # Release gradually from the measured finger angle; a single fully-open
        # command can flick the lightweight connector out of its guide slot.
        agent = expert.agents[arm]
        names = [j.name for j in agent.robot.get_active_joints()]
        index = names.index("left_outer_knuckle_joint")
        measured = float(agent.robot.get_qpos()[0, index].item())
        for opening in np.linspace(measured, expert.OPEN, 21)[1:]:
            expert.grippers[arm] = float(opening)
            expert.hold(0.05)
        expert.hold(0.3)
        expert.payloads[arm] = None
        expert.payload_contacts[arm] = []
        expert.move(arm, sapien.Pose(goal.p + [0, 0, 0.14], goal.q), linear=True, touch=[obj])
        expert.hold(0.4)
        fact = {
            "chip": "chip_seated",
            "power_plug": "power_connected",
            "jtag_plug": "jtag_connected",
        }[name]
        if not getattr(expert.base.measure_facts(), fact):
            raise PlanningFailure(name + ": insertion_not_seated")
        if arm == 0:
            expert.move(arm, downward(s.world([-0.45, -0.25, 1.20])))

    def press(name):
        expert.operation = "power_off" if name == "power" and expert.base.task_state.powered else "press_" + name
        button = s.fpga.buttons[name]
        target = downward(s.instrument_point(BUTTONS[name]) + [0, 0, 0.015])
        expert.gripper(1, True)
        expert.move(1, sapien.Pose(target.p + [0, 0, 0.12], target.q))
        expert.move(1, target, linear=True, touch=[button])
        expert.hold(0.25)
        expert.move(1, sapien.Pose(target.p + [0, 0, 0.12], target.q), linear=True, touch=[button])

    press("power")
    if not expert.base.task_state.powered:
        raise PlanningFailure("power_button_contact_missing")
    press("program")
    expert.hold(expert.base.task_state.configure_required + 0.3)
    if not expert.base.task_state.configured:
        raise PlanningFailure("fpga_configuration_incomplete")
    press("test")
    expert.hold(expert.base.lab_config.run_seconds + 0.3)
    if not expert.base.task_state.has_tested:
        raise PlanningFailure("fpga_test_incomplete")
    press("power")
