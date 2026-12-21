"""Compose station scenes. Asset lengths are metres and Z points up."""

import math
from dataclasses import dataclass, field

import numpy as np
import sapien

from .asset_runtime.primitives import (
    BLUE,
    DARK,
    ORANGE,
    RED,
    STEEL,
    WHITE,
    actor,
    box,
    cylinder,
    ring,
)
from .config import TABLE_TOP
from .resources.bundled_assets.furniture.model import build_table_and_stand
from .resources.bundled_assets.labware.geometry import RACK_SLOTS
from .resources.bundled_assets.labware.model import (
    draw_beaker as _draw_beaker,
)
from .resources.bundled_assets.labware.model import (
    draw_plate as _draw_plate,
)
from .resources.bundled_assets.labware.model import (
    draw_rack,
    draw_tube,
)

CENTRIFUGE_OPEN_ANGLE = 0.16


def draw_plate(b, precision=False):
    return _draw_plate(b, precision=precision)


def draw_beaker(b):
    return _draw_beaker(b)


@dataclass
class Station:
    task: str
    origin: np.ndarray
    prefix: str
    fixtures: dict = field(default_factory=dict)
    objects: dict = field(default_factory=dict)
    stock: dict = field(default_factory=dict)
    stock_slot: str = "C2"
    batch: object = field(default=None, repr=False)
    output_slot: str = "C2"
    upstream: object = field(default=None, repr=False)
    shared_output: bool = False
    rack_uv: bool = False
    furniture: list = field(default_factory=list)
    machine: object = None
    lid: object = None
    lever: object = None
    lid_joint: object = None
    lever_joint: object = None
    lid_closed_angle: float = 0.0
    lever_handle_local: object = None
    lid_locked: bool = False
    lid_opened_since_unlock: bool = False
    lid_pop_assist_active: bool = False
    button: object = None
    layout: dict = field(default_factory=dict)
    panel_local: object = None
    lid_depth: float = 0
    lid_height: float = 0
    machine_height: float = 0
    instrument_size: tuple | None = None
    asset_metadata: dict | None = None
    chem: dict = field(default_factory=dict)
    hinge_frame: object = None
    handle_local: object = None
    button_local: object = None
    button_rotation: object = None
    buttons: dict = field(default_factory=dict)
    button_joints: dict = field(default_factory=dict)
    button_names: tuple = ()
    button_frames: dict = field(default_factory=dict)
    button_specifications: dict = field(default_factory=dict)
    lid_grasp_frame: object = None
    lid_push_frame: object = None
    plate_bed_top: float | None = None
    mixer_local: object = None
    mixer: object = None
    mixer_settings: dict = field(default_factory=dict)
    target_local: dict = field(default_factory=dict)
    target_pose_local: dict = field(default_factory=dict)
    knob: object = None
    knob_joint: object = None
    knob_frame: object = None
    beaker_water: bool = False
    bath_water: bool = False
    rotor: object = None
    spin_joint: object = None
    spin_joint_index: int = 0
    power_on: bool = True
    spin_angle: float = 0.0
    substrate_follow_relative: object = None
    substrate_follow_error: float = 0.0
    substrate_following: bool = False
    drying_oven_state: object = None
    drying_oven: object = None
    drying_oven_metadata: dict | None = None
    hotplate: object = None
    hotplate_state: object = None
    hotplate_metadata: dict | None = None
    drop_visual: object = None
    coating_visual: object = None
    dose_visual: object = None
    puddle_visual: object = None
    dryer: object = None
    flash: object = None
    status_light: object = None
    fpga: object = None
    appearance: object = None
    moving_visual: object = None
    moving_center: object = None
    _layout_reset: object = field(default=None, repr=False)
    plate_alignment_mode: str = "coarse"
    socket_actors: list = field(default_factory=list)
    socket_centers_local: tuple = ()
    socket_floor_z: float | None = None
    plate_seated: bool = False
    plate_seated_contact_count: int = 0
    plate_seated_wrong_contact_count: int = 0

    def world(self, p):
        return self.origin + np.asarray(p)

    def instrument_point(self, local):
        return self.world(np.asarray(self.layout["instrument"]) + local)

    @property
    def button_point(self):
        if "start" in self.button_frames:
            frame = self.button_frames["start"]
            depth = self.button_specifications["start"]["size_m"][2]
            normal = frame.to_transformation_matrix()[:3, 0]
            return self.instrument_point(frame.p + normal * depth / 2)
        if self.button_local is not None:
            return self.instrument_point(self.button_local)
        return self.instrument_point([0, -self.lid_depth / 2 + 0.027, 0.125])

    @property
    def button_normal(self):
        if "start" in self.button_frames:
            return self.button_frames["start"].to_transformation_matrix()[:3, 0]
        return np.array([0, 0, 1]) if self.button_rotation is None else self.button_rotation[:, 2]

    def handle_pose(self, angle):
        if self.task == "spin_coating":
            root_pose = self.machine.get_links()[0].pose.sp
            hinge = self.chem["lid_hinge_root"]
            # PhysX has already aligned joint-frame +X with URDF axis -X.
            rotation = sapien.Pose(q=[math.cos(angle / 2), math.sin(angle / 2), 0, 0])
            return root_pose * hinge * rotation * hinge.inv() * self.chem["handle_root"]
        if self.task == "thermal_cycler" and self.lever_joint is not None:
            return self.lever_handle_pose(self.lever_angle, lid_angle=angle)
        if self.task == "centrifuge" and self.lid_grasp_frame is not None:
            rotation = sapien.Pose(q=[math.cos(angle / 2), math.sin(angle / 2), 0, 0])
            body_pose = self.machine.get_links()[0].pose.sp
            return body_pose * self.hinge_frame * rotation * self.hinge_frame.inv() * self.lid_grasp_frame
        if self.hinge_frame is not None:
            rotation = sapien.Pose(q=[math.cos(angle / 2), math.sin(angle / 2), 0, 0])
            return (
                sapien.Pose(self.instrument_point([0, 0, 0]))
                * self.hinge_frame
                * rotation
                * self.hinge_frame.inv()
                * self.handle_local
            )
        hinge = sapien.Pose([0, self.lid_depth / 2 - 0.012, self.lid_height])
        rotation = sapien.Pose(q=[math.cos(angle / 2), math.sin(angle / 2), 0, 0])
        return (
            sapien.Pose(self.instrument_point([0, 0, 0]))
            * hinge
            * rotation
            * sapien.Pose([0, -self.lid_depth + 0.044, 0.025])
        )

    def lid_push_pose(self, angle):
        if self.lid_push_frame is None:
            raise RuntimeError(f"{self.task} has no measured lid push frame")
        rotation = sapien.Pose(q=[math.cos(angle / 2), math.sin(angle / 2), 0, 0])
        body_pose = self.machine.get_links()[0].pose.sp
        return body_pose * self.hinge_frame * rotation * self.hinge_frame.inv() * self.lid_push_frame

    @property
    def lid_angle(self):
        if self.lid_joint is not None:
            names = [joint.name for joint in self.machine.get_active_joints()]
            index = names.index(self.lid_joint.name)
            return float(np.asarray(self.machine.get_qpos()).reshape(-1)[index])
        return float(np.asarray(self.machine.get_qpos()).reshape(-1)[0])

    @property
    def lever_angle(self):
        if self.lever_joint is None:
            return 0.0
        names = [joint.name for joint in self.machine.get_active_joints()]
        index = names.index(self.lever_joint.name)
        return float(np.asarray(self.machine.get_qpos()).reshape(-1)[index])

    @property
    def knob_angle(self):
        if self.knob is None:
            return 0.0
        names = [joint.name for joint in self.machine.get_active_joints()]
        index = names.index(self.prefix + "knob_rotation")
        return float(np.asarray(self.machine.get_qpos()).reshape(-1)[index])

    def knob_pose(self):
        if self.knob_joint is not None:
            return self.lid.pose.sp * self.knob_joint.get_pose_in_parent().sp
        return self.lid.pose.sp * self.hinge_frame.inv() * self.knob_frame

    def lever_handle_pose(self, angle, lid_angle=None):
        """Return the lever grasp frame at a requested joint angle."""
        if lid_angle is None:
            lid_angle = self.lid_angle
        body_pose = self.machine.get_links()[0].pose.sp
        lid_pose = (
            body_pose
            * self.hinge_frame
            * sapien.Pose(q=[math.cos(lid_angle / 2), math.sin(lid_angle / 2), 0, 0])
        )
        joint_frame = lid_pose * self.lever_joint.get_pose_in_parent().sp
        rotation = sapien.Pose(q=[math.cos(angle / 2), math.sin(angle / 2), 0, 0])
        link_pose = joint_frame * rotation * self.lever_joint.get_pose_in_child().sp.inv()
        return link_pose * self.lever_handle_local

    def set_layout(self, layout):
        self.layout = layout
        if self._layout_reset is not None:
            self._layout_reset(self, layout)
            return
        for name, obj in self.fixtures.items():
            obj.set_pose(sapien.Pose(self.world(layout[name])))
        if self.task == "mix_transfer":
            self.machine.set_pose(sapien.Pose(self.world(layout["instrument"])))
        else:
            self.machine.set_root_pose(sapien.Pose(self.world(layout["instrument"])))
            zeros = np.zeros(len(self.machine.get_active_joints()), dtype=np.float32)
            if self.task == "centrifuge" and self.lid_joint is not None:
                joint_names = [joint.name for joint in self.machine.get_active_joints()]
                zeros[joint_names.index(self.lid_joint.name)] = self.lid_closed_angle
            self.machine.set_qpos(zeros)
            self.machine.set_qvel(zeros)
            if self.lid_joint is not None:
                self.lid_locked = True
                self.lid_opened_since_unlock = False
                self.lid_pop_assist_active = False
                self.lid_joint.set_drive_properties(
                    stiffness=10000, damping=100, force_limit=1000
                )
                self.lid_joint.set_drive_target(
                    self.lid_closed_angle if self.task == "centrifuge" else 0
                )
                if self.lever_joint is not None:
                    self.lever_joint.set_drive_target(0)
            if self.buttons:
                for joint in self.button_joints.values():
                    joint.set_drive_target(0)
            if self.task != "thermal_cycler":
                matrix = np.eye(4)
                if self.button_rotation is not None:
                    matrix[:3, :3] = self.button_rotation
                matrix[:3, 3] = self.button_point
                self.button.set_pose(sapien.Pose(matrix))
        if self.socket_actors:
            base = sapien.Pose(self.instrument_point([0, 0, 0]))
            for socket in self.socket_actors:
                socket.set_pose(base)
        for i, (name, obj) in enumerate(self.objects.items()):
            if name == "plate":
                point = np.asarray(layout["source_rack"]) + [0, 0, 0.045]
            else:
                point = np.asarray(layout["source_rack"]) + RACK_SLOTS[i]
            obj.set_pose(sapien.Pose(self.world(point)))
            obj.set_linear_velocity(np.zeros((1, 3)))
            obj.set_angular_velocity(np.zeros((1, 3)))


def build_station(
    scene,
    task,
    origin,
    prefix,
    instruments="bundled",
    plate_alignment_mode="coarse",
    upstream=None,
    rack_uv=False,
) -> Station:
    s = Station(task, np.asarray(origin), prefix)
    s.rack_uv = rack_uv and task in ("slide_cleaning", "spin_coating")
    if upstream is not None:
        if (upstream.task, task) != ("slide_cleaning", "spin_coating"):
            raise ValueError("A shared transfer tray requires adjacent wash and coating benches")
        s.upstream = upstream
        upstream.shared_output = True
    s.plate_alignment_mode = plate_alignment_mode
    s.furniture = build_table_and_stand(scene, origin, prefix)
    initial = sapien.Pose(s.world([0, 0, TABLE_TOP]))
    if task == "fpga_test":
        from .fpga_test import build_fpga_test, reset_station

        s._layout_reset = reset_station
        return build_fpga_test(scene, s, initial)
    if task == "rockchip_flash":
        from .rockchip_flash.runtime import (
            build_station as build_rockchip_station,
        )
        from .rockchip_flash.runtime import (
            reset_station,
        )

        s._layout_reset = reset_station
        return build_rockchip_station(scene, s, initial)
    if task in ("slide_cleaning", "spin_coating"):
        from .resources.bundled_assets.instruments.chemlab_runtime import build_task_station

        return build_task_station(scene, s, task, initial)

    def plate_nest(b):
        box(b, (0.040, 0.022, 0.020), (0, 0, 0.020), ORANGE)
        for x in (-0.060, 0.060):
            box(b, (0.0015, 0.030, 0.006), (x, 0, 0.046), ORANGE)

    for name in ("source_rack", "target_rack"):
        draw = plate_nest if task == "thermal_cycler" and name == "source_rack" else draw_rack
        s.fixtures[name] = actor(scene, prefix + name, draw, initial)
    s.fixtures["beaker"] = actor(scene, prefix + "beaker", draw_beaker, initial)
    names = (
        ("plate",)
        if task == "thermal_cycler"
        else (("sample", "balance") if task == "centrifuge" else ("sample",))
    )
    for name in names:
        draw = (
            (lambda b: draw_plate(b, precision=plate_alignment_mode == "per_well"))
            if name == "plate"
            else (lambda b, c=ORANGE if name == "balance" else BLUE: draw_tube(b, c))
        )
        s.objects[name] = actor(scene, prefix + name, draw, initial, dynamic=True)
    if instruments in ("bundled", "atombridge"):
        from .instruments import build_instrument

        return build_instrument(scene, s, initial)
    if task == "mix_transfer":

        def vortex(b):
            box(b, (0.061, 0.0825, 0.060), (0, 0, 0.060), BLUE)
            # Support collisions stay on the machine; only the visible cup
            # follows the eccentric motor, as with the imported model.
            q = [math.sqrt(0.5), 0, math.sqrt(0.5), 0]
            b.add_cylinder_collision(
                radius=0.022, half_length=0.021, pose=sapien.Pose([0, 0, 0.141], q)
            )
            b.add_cylinder_collision(
                radius=0.025, half_length=0.0015, pose=sapien.Pose([0, 0, 0.1635], q)
            )
            box(b, (0.022, 0.002, 0.009), (0, -0.083, 0.055), DARK, collision=False)

        s.machine = actor(scene, prefix + "vortex_genie_2", vortex, initial)

        def head(b):
            cylinder(b, 0.022, 0.021, (0, 0, 0.141), DARK, collision=False)
            cylinder(b, 0.025, 0.0015, (0, 0, 0.1635), DARK, collision=False)
            ring(b, 0.023, 0.003, 0.004, 0.164, DARK, collision=False)

        s.moving_visual = actor(scene, prefix + "mixing_head", head, initial)
        s.instrument_size = (0.122, 0.165, 0.165)
        return s

    thermal = task == "thermal_cycler"
    w, d, h = (0.26, 0.47, 0.23) if thermal else (0.24, 0.39, 0.24)
    s.instrument_size = (w, d, h)
    s.lid_depth, s.lid_height, s.machine_height = d, h - 0.015, h
    builder = scene.create_articulation_builder()
    root = builder.create_link_builder()
    root.set_name(prefix + "instrument_body")
    color = RED if thermal else WHITE
    # Low floor plus side walls; never a solid cube blocking the work cavity.
    box(root, (w / 2, d / 2, 0.055), (0, 0, 0.055), color)
    for x in (-w / 2 + 0.012, w / 2 - 0.012):
        box(root, (0.012, d / 2, 0.045), (x, 0, 0.155), color)
    for y in (-d / 2 + 0.018, d / 2 - 0.012):
        box(root, (w / 2, 0.012, 0.045), (0, y, 0.155), color)
    box(root, (0.043, 0.023, 0.001), (0, -d / 2 + 0.04, 0.111), BLUE, collision=False)
    if thermal:
        box(root, (0.076, 0.050, 0.010), (0, 0, 0.160), STEEL)
        box(root, (0.003, 0.051, 0.007), (0.079, 0, 0.177), DARK)
        # Leave a notch for the plate's added grasp tab at the left edge.
        for y in (-0.037, 0.037):
            box(root, (0.003, 0.014, 0.007), (-0.089, y, 0.177), DARK)
        for y in (-0.054, 0.054):
            box(root, (0.079, 0.003, 0.007), (0, y, 0.177), DARK)
    else:
        # Keep insertion collisions stationary; render the demonstration rotor
        # as a separate component, just like the imported 5430.
        axis_q = [math.sqrt(0.5), 0, math.sqrt(0.5), 0]
        for radius, half, z in ((0.087, 0.004, 0.136), (0.045, 0.019, 0.159)):
            root.add_cylinder_collision(
                radius=radius, half_length=half, pose=sapien.Pose([0, 0, z], axis_q)
            )
        for i in range(24):
            a = 2 * math.pi * i / 24
            root.add_box_collision(
                half_size=[0.013, 0.0013, 0.014],
                pose=sapien.Pose(
                    [0.066 * math.cos(a), 0.066 * math.sin(a), 0.154],
                    [math.cos(a / 2), 0, 0, math.sin(a / 2)],
                ),
            )
        for i in range(32):
            a = 2 * math.pi * i / 32
            root.add_box_collision(
                half_size=[0.0015, math.pi * 0.086 / 32 + 0.0003, 0.0175],
                pose=sapien.Pose(
                    [0.086 * math.cos(a), 0.086 * math.sin(a), 0.1575],
                    [math.cos(a / 2), 0, 0, math.sin(a / 2)],
                ),
            )
        from .labware_geometry import tube_well

        for angle in (math.pi / 24, math.pi / 24 + math.pi):
            tube_well(root, [0.066 * math.cos(angle), 0.066 * math.sin(angle), 0.165], DARK)

        def rotor_visual(b):
            cylinder(b, 0.087, 0.004, (0, 0, 0.136), STEEL, collision=False)
            cylinder(b, 0.045, 0.019, (0, 0, 0.159), DARK, collision=False)
            for i in range(24):
                a = 2 * math.pi * i / 24
                box(
                    b,
                    (0.013, 0.0013, 0.014),
                    (0.066 * math.cos(a), 0.066 * math.sin(a), 0.154),
                    STEEL,
                    collision=False,
                    q=(math.cos(a / 2), 0, 0, math.sin(a / 2)),
                )
            ring(b, 0.086, 0.003, 0.035, 0.1575, STEEL, collision=False)

        s.moving_visual = actor(scene, prefix + "rotor_visual", rotor_visual, initial)
        s.moving_center = np.zeros(3)
    lid = builder.create_link_builder(root)
    lid.set_name(prefix + "lid")
    lid.set_joint_name(prefix + "lid_hinge")
    lid.set_joint_properties(
        "revolute",
        limits=[[-1.70, 0]],
        pose_in_parent=sapien.Pose([0, d / 2 - 0.012, h - 0.015]),
        pose_in_child=sapien.Pose(),
        friction=0.02,
        damping=0.15,
    )
    box(lid, (w / 2, d / 2 - 0.012, 0.012), (0, -d / 2 + 0.012, 0), color, density=120)
    box(lid, (0.028, 0.010, 0.010), (0, -d + 0.044, 0.025), DARK, density=120)
    builder.initial_pose = initial
    s.machine = builder.build(name=prefix + ("t100" if thermal else "5425"), fix_root_link=True)
    s.lid = s.machine.links_map[prefix + "lid"]
    s.button = actor(
        scene,
        prefix + "start_button",
        lambda b: box(b, (0.013, 0.010, 0.004), color=(0.12, 0.68, 0.38, 1)),
        initial,
    )
    return s
