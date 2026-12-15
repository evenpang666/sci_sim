"""SAPIEN instruments reconstructed from local AtomBridge visual assemblies."""

import json
import math

import numpy as np
import sapien

from ....config import instrument_asset_root
from ..labware.geometry import (
    PCR_SOCKET_BOTTOM_HALF,
    PCR_SOCKET_HEIGHT,
    PCR_SOCKET_TOP_HALF,
    PCR_SOCKET_WALL,
    pcr_well_centers,
    square_socket_wall_proxy,
)
from .animation import MODELS, split_moving_visual


_BUTTON_GLYPHS = {
    "0": ("111", "101", "101", "101", "111"),
    "1": ("010", "110", "010", "010", "111"),
    "2": ("110", "001", "010", "100", "111"),
    "3": ("110", "001", "010", "001", "110"),
    "4": ("101", "101", "111", "001", "001"),
    "5": ("111", "100", "110", "001", "110"),
    "6": ("011", "100", "110", "101", "010"),
    "7": ("111", "001", "010", "010", "010"),
    "8": ("111", "101", "111", "101", "111"),
    "9": ("010", "101", "011", "001", "110"),
    "-": ("000", "000", "111", "000", "000"),
    ".": ("000", "000", "000", "000", "010"),
    "A": ("010", "101", "111", "101", "101"),
    "B": ("110", "101", "110", "101", "110"),
    "C": ("011", "100", "100", "100", "011"),
    "D": ("110", "101", "101", "101", "110"),
    "E": ("111", "100", "110", "100", "111"),
    "F": ("111", "100", "110", "100", "100"),
    "I": ("111", "010", "010", "010", "111"),
    "K": ("101", "101", "110", "101", "101"),
    "L": ("100", "100", "100", "100", "111"),
    "N": ("101", "111", "111", "111", "101"),
    "O": ("010", "101", "101", "101", "010"),
    "R": ("110", "101", "110", "101", "101"),
    "S": ("011", "100", "010", "001", "110"),
    "T": ("111", "010", "010", "010", "010"),
    "U": ("101", "101", "101", "101", "111"),
    "V": ("101", "101", "101", "101", "010"),
    "W": ("101", "101", "111", "111", "101"),
    "Y": ("101", "101", "010", "010", "010"),
}


def add_button_legend(link, label, color):
    """Print compact 3x5 legends on the moving face of a physical key."""
    from ....asset_runtime.primitives import material

    pixel, gap = 0.00068, 0.00014
    advance = 3 * pixel + gap
    width = len(label) * advance - gap
    label_material = material(color)
    for column, character in enumerate(label):
        glyph = _BUTTON_GLYPHS[character]
        for row, line in enumerate(glyph):
            run_start = None
            for index in range(4):
                active = index < 3 and line[index] == "1"
                if active and run_start is None:
                    run_start = index
                if not active and run_start is not None:
                    run_width = (index - run_start) * pixel
                    local_y = -width / 2 + column * advance + (run_start * pixel + run_width / 2)
                    local_z = (2 - row) * pixel
                    link.add_box_visual(
                        pose=sapien.Pose([0.00915, local_y, local_z]),
                        half_size=[0.00012, run_width / 2, pixel / 2],
                        material=label_material,
                    )
                    run_start = None


def add_button_arrow(link, direction, color):
    from ....asset_runtime.primitives import material

    angles = {"up": 0, "right": -math.pi / 2, "down": math.pi, "left": math.pi / 2}
    angle = angles[direction]
    rotation = sapien.Pose(q=[math.cos(angle / 2), math.sin(angle / 2), 0, 0])
    arrow_material = material(color)
    bars = (
        (0, -0.00025, 0.00045, 0.00125),
        (0, 0.0021, 0.00045, 0.00035),
        (0, 0.00145, 0.0010, 0.00035),
        (0, 0.0008, 0.0015, 0.00035),
    )
    for local_y, local_z, half_y, half_z in bars:
        pose = rotation * sapien.Pose([0.00915, local_y, local_z])
        link.add_box_visual(
            pose=pose,
            half_size=[0.00012, half_y, half_z],
            material=arrow_material,
        )


def add_collision(builder, record, local=None):
    pose = sapien.Pose(np.asarray(record["matrix"], dtype=np.float32))
    if local is not None:
        pose = local * pose
    kind, size = record["kind"], record["size"]
    if kind == "box":
        builder.add_box_collision(pose=pose, half_size=size, density=120)
    elif kind == "sphere":
        builder.add_sphere_collision(pose=pose, radius=size[0], density=120)
    elif kind == "cylinder":
        pose = pose * sapien.Pose(q=[math.sqrt(0.5), 0, math.sqrt(0.5), 0])
        builder.add_cylinder_collision(pose=pose, radius=size[0], half_length=size[1], density=120)
    else:
        raise ValueError(f"Unsupported source primitive: {kind}")


def add_thermal_body_collision(builder, record, center):
    """Keep the source shell, with an explicit open rectangular plate cavity.

    Source boxes can cover the visible reaction-block opening. Clip their AABBs
    around the cavity; this remains a documented conservative shell approximation.
    """
    if record["kind"] != "box":
        return add_collision(builder, record)
    matrix = np.asarray(record["matrix"])
    extent = np.abs(matrix[:3, :3]) @ np.asarray(record["size"])
    low, high = matrix[:3, 3] - extent, matrix[:3, 3] + extent
    cut_low = np.array([center[0] - 0.061, center[1] - 0.042, 0.178])
    cut_high = np.array([center[0] + 0.061, center[1] + 0.042, 0.40])
    overlap_low, overlap_high = np.maximum(low, cut_low), np.minimum(high, cut_high)
    if np.any(overlap_low >= overlap_high):
        return add_collision(builder, record)
    work_low, work_high = low.copy(), high.copy()
    for axis in range(3):
        for lower in (True, False):
            a, b = work_low.copy(), work_high.copy()
            if lower:
                b[axis] = overlap_low[axis]
                work_low[axis] = overlap_low[axis]
            else:
                a[axis] = overlap_high[axis]
                work_high[axis] = overlap_high[axis]
            if np.all(b - a > 1e-6):
                builder.add_box_collision(
                    half_size=(b - a) / 2, pose=sapien.Pose((a + b) / 2), density=120
                )


def add_physical_buttons(builder, root, panel, prefix):
    from ....asset_runtime.primitives import material

    frames = {}
    for name, specification in panel["buttons"].items():
        frame = sapien.Pose(np.asarray(specification["frame_model"], dtype=float))
        width, height, depth = specification["size_m"]
        travel = specification.get("travel_m", 0.003)
        link = builder.create_link_builder(root)
        link.set_name(prefix + name + "_button")
        link.set_joint_name(prefix + name + "_button_stroke")
        link.set_joint_properties(
            "prismatic",
            limits=[[-travel, 0]],
            pose_in_parent=frame,
            pose_in_child=sapien.Pose(),
            friction=0.02,
            damping=0.08,
        )
        cap_pose = sapien.Pose([depth / 2, 0, 0])
        color = specification.get("color_rgba", [0.16, 0.20, 0.22, 1])
        link.add_box_visual(
            pose=cap_pose,
            half_size=[depth / 2, width / 2, height / 2],
            material=material(color),
        )
        link.add_box_collision(
            pose=cap_pose,
            half_size=[depth / 2, width / 2, height / 2],
            density=120,
        )
        frames[name] = frame
    return frames


def build_instrument(scene, station, initial):
    from ....asset_runtime.primitives import DARK, actor, box, material

    s = station
    folder = instrument_asset_root() / MODELS[s.task]
    if not (folder / "model.json").is_file():
        raise FileNotFoundError(
            f"Missing bundled instrument at {folder}; reinstall sci-sim or run "
            "sci-sim prepare-instruments"
        )
    data = json.loads((folder / "model.json").read_text())
    s.asset_metadata = {"model": data["model"], "source": "AtomBridge local reconstruction"}
    s.instrument_size = tuple(data["size_xyz_m"])
    body_file = folder / "body.glb"
    has_rebuilt_5430_assets = (
        s.task == "centrifuge"
        and (folder / "urdf_visuals/body.glb").is_file()
        and (folder / "centrifuge.urdf").is_file()
        and "physics" in data
        and "rotor_slots" in data
    )
    if s.task == "mix_transfer" and data.get("urdf"):
        from .vortex_mixer_genie_2.runtime import build

        return build(scene, s, folder, data, initial)
    if s.task == "mix_transfer":
        # Keep prepared asset overrides from before the URDF rebuild loadable.
        body_file, moving_file = split_moving_visual(folder, "platform")
        s.moving_center = np.mean(data["body_bounds"]["platform"], axis=0)
        s.moving_visual = actor(
            scene,
            s.prefix + "platform_visual",
            lambda b: b.add_visual_from_file(str(moving_file)),
            initial,
        )

        def vortex(builder):
            builder.add_visual_from_file(str(body_file))
            low, high = np.array(data["body_bounds"]["body"])
            builder.add_box_collision(
                half_size=(high - low) / 2, pose=sapien.Pose((high + low) / 2)
            )
            for record in data["collisions"]:
                add_collision(builder, record)

        s.machine = actor(scene, s.prefix + data["model"], vortex, initial)
        s.mixer_local = np.array(data["sites"]["platform-function"]) + [0, 0, .024]
        return s
    if s.task == "centrifuge" and has_rebuilt_5430_assets:
        body_file = folder / "urdf_visuals/body.glb"
    elif s.task == "centrifuge":
        body_file, moving_file = split_moving_visual(folder, "rotor")
        s.moving_center = np.mean(data["body_bounds"]["rotor"], axis=0)
        s.moving_visual = actor(
            scene,
            s.prefix + "rotor_visual",
            lambda b: b.add_visual_from_file(str(moving_file)),
            initial,
        )
    _w, d, h = s.instrument_size
    s.lid_depth, s.lid_height, s.machine_height = d, h, h
    builder = scene.create_articulation_builder()
    root = builder.create_link_builder()
    root.set_name(s.prefix + "instrument_body")
    root.add_visual_from_file(str(body_file))
    hinge = data["hinge"]
    # Imported models have a horizontal X hinge; retain the measured pivot.
    if not np.allclose(hinge["axis"], [1, 0, 0], atol=1e-5):
        raise ValueError("Instrument hinge requires an explicit axis conversion")
    if has_rebuilt_5430_assets:
        s.hinge_frame = sapien.Pose(
            np.asarray(data["articulation_frames"]["lid_link_frame_model"], dtype=float)
        )
    else:
        s.hinge_frame = sapien.Pose(hinge["pivot"])
    lid = builder.create_link_builder(root)
    lid.set_name(s.prefix + "lid")
    lid.set_joint_name(s.prefix + "lid_hinge")
    # AutoBio's source joint closes at -travel. SAPIEN uses the opposite axis,
    # so its closed position is +travel and its open position is zero.
    lid_joint_limits = [[-1.65, 0]]
    if has_rebuilt_5430_assets:
        s.lid_closed_angle = float(data["hinge"]["travel"])
        lid_joint_limits = [[0, s.lid_closed_angle]]
    lid.set_joint_properties(
        "revolute",
        limits=lid_joint_limits,
        pose_in_parent=s.hinge_frame,
        pose_in_child=sapien.Pose(),
        friction=1.0,
        damping=0.6,
    )
    # Rebuilt C1000 meshes already use their link frames. Older instruments
    # store their lid visual in the instrument frame and need this conversion.
    if s.task == "centrifuge" and has_rebuilt_5430_assets:
        lid_visual = folder / "urdf_visuals/lid.glb"
        lid_visual_pose = sapien.Pose()
    else:
        lid_visual = folder / "lid.glb"
        lid_visual_pose = sapien.Pose() if s.task == "thermal_cycler" else s.hinge_frame.inv()
    lid.add_visual_from_file(str(lid_visual), pose=lid_visual_pose)
    rotor = None
    if has_rebuilt_5430_assets:
        rotor_frame = sapien.Pose(np.asarray(data["articulation_frames"]["rotor_pivot_model"]))
        rotor = builder.create_link_builder(root)
        rotor.set_name(s.prefix + "rotor")
        rotor.set_joint_name(s.prefix + "rotor_axis")
        rotor.set_joint_properties(
            "revolute",
            limits=[[-np.inf, np.inf]],
            pose_in_parent=rotor_frame,
            pose_in_child=sapien.Pose(),
        )
        rotor.add_visual_from_file(str(folder / "urdf_visuals/rotor.glb"))
        collision_dir = folder / data["asset_files"]["collision_directory"]
        collision_refs = data["physics"]["collision_meshes"]
        for filename in collision_refs["body"]:
            if filename in {"body_05.stl", "body_10.stl"}:
                # These front-panel shells overlap the reconstructed key caps
                # and block the gripper pads before their short strokes. The
                # remaining source proxies preserve the instrument shell.
                continue
            collision_path = str(collision_dir / filename)
            if filename == collision_refs["body"][-1]:
                root.add_nonconvex_collision_from_file(collision_path, density=0)
            else:
                root.add_convex_collision_from_file(collision_path, density=0)
        for filename in collision_refs["lid"]:
            lid.add_convex_collision_from_file(str(collision_dir / filename), density=0)
        for filename in collision_refs["rotor"]:
            rotor.add_nonconvex_collision_from_file(str(collision_dir / filename), density=0)
        for link_name, link_builder in (("body", root), ("lid", lid), ("rotor", rotor)):
            properties = data["physics"]["links"][link_name]
            values, vectors = np.linalg.eigh(properties["inertia_kg_m2"])
            if np.linalg.det(vectors) < 0:
                vectors[:, 0] *= -1
            inertial_pose = np.eye(4)
            inertial_pose[:3, :3] = vectors
            inertial_pose[:3, 3] = properties["center_of_mass_m"]
            link_builder.set_mass_and_inertia(
                properties["mass_kg"], sapien.Pose(inertial_pose), values
            )
    knob = None
    lever = None
    if s.task == "thermal_cycler" and "knob" in data:
        articulation = data["articulation"]
        physics = json.loads((folder / articulation["physics"]).read_text())
        frames = physics["joint_origins_model_frame"]
        lever_frame = sapien.Pose(np.asarray(frames["lid_lever"]))
        lever = builder.create_link_builder(lid)
        lever.set_name(s.prefix + "lid_lever")
        lever.set_joint_name(s.prefix + "lid_lever_joint")
        lever.set_joint_properties(
            "revolute",
            limits=[[-0.94, 0]],
            pose_in_parent=s.hinge_frame.inv() * lever_frame,
            pose_in_child=sapien.Pose(),
            friction=0.0005,
            damping=0.03,
        )
        lever.add_visual_from_file(str(folder / "lid-lever.glb"))
        info = data["knob"]
        axis = np.asarray(info["axis"], dtype=float)
        axis /= np.linalg.norm(axis)
        tangent = np.cross(axis, [1, 0, 0])
        tangent /= np.linalg.norm(tangent)
        matrix = np.eye(4)
        matrix[:3, :3] = np.c_[axis, tangent, np.cross(axis, tangent)]
        matrix[:3, 3] = info["pivot"]
        knob_joint_frame = sapien.Pose(matrix)
        s.knob_frame = sapien.Pose(np.asarray(frames["pressure_knob"]))
        knob = builder.create_link_builder(lid)
        knob.set_name(s.prefix + "knob")
        knob.set_joint_name(s.prefix + "knob_rotation")
        knob.set_joint_properties(
            "revolute",
            limits=[info["limits"]],
            pose_in_parent=s.hinge_frame.inv() * knob_joint_frame,
            pose_in_child=s.knob_frame.inv() * knob_joint_frame,
            friction=0.006,
            damping=0.002,
        )
        knob.add_visual_from_file(str(folder / "knob.glb"))
        reaction = builder.create_link_builder(root)
        reaction.set_name(s.prefix + "reaction_block")
        reaction.set_joint_name(s.prefix + "reaction_block_fixed")
        reaction.set_joint_properties(
            "fixed",
            limits=[],
            pose_in_parent=sapien.Pose(np.asarray(frames["reaction_block"])),
            pose_in_child=sapien.Pose(),
        )
        reaction.add_visual_from_file(str(folder / "reaction-block.glb"))
        collision_dir = folder / articulation["collision_directory"]
        for link, link_builder in (
            ("body", root),
            ("lid", lid),
            ("lid_lever", lever),
            ("pressure_knob", knob),
            ("reaction_block", reaction),
        ):
            if link == "reaction_block":
                # The full source block mesh caps the PCR-plate insertion pocket.
                # The body carries a lower bed and perimeter guides for this task.
                continue
            for filename in physics["collision_meshes"][link]:
                add_collision_mesh = (
                    link_builder.add_nonconvex_collision_from_file
                    if link == "reaction_block"
                    else link_builder.add_convex_collision_from_file
                )
                add_collision_mesh(str(collision_dir / filename), density=0)
        for link, link_builder in (
            ("body", root),
            ("lid", lid),
            ("lid_lever", lever),
            ("pressure_knob", knob),
            ("reaction_block", reaction),
        ):
            properties = physics["links"][link]
            values, vectors = np.linalg.eigh(properties["inertia_kg_m2"])
            if np.linalg.det(vectors) < 0:
                vectors[:, 0] *= -1
            inertial_pose = np.eye(4)
            inertial_pose[:3, :3] = vectors
            inertial_pose[:3, 3] = properties["center_of_mass_m"]
            link_builder.set_mass_and_inertia(
                properties["mass_kg"], sapien.Pose(inertial_pose), values
            )
    skip_legacy_collisions = (
        s.task == "thermal_cycler" or has_rebuilt_5430_assets
    )
    for record in (() if skip_legacy_collisions else data["collisions"]):
        group = record["group"]
        target, local = (
            (root, None)
            if group == "body"
            else (knob, s.knob_frame.inv())
            if group == "knob"
            else (lid, s.hinge_frame.inv())
        )
        if s.task == "thermal_cycler" and group == "body":
            block_center = np.mean(data["body_bounds"]["reaction-block"], axis=0)
            add_thermal_body_collision(target, record, block_center)
        else:
            add_collision(target, record, local)
    # C1000 uses its source lever. The 5430 lid is manipulated at its real rim.
    handle_point = np.array(data["sites"].get("lid-lever", data["sites"].get("lid")))
    if s.task not in ("thermal_cycler", "centrifuge"):
        handle_point[0] += 0.05
    s.handle_local = sapien.Pose(handle_point)
    hp = (s.hinge_frame.inv() * s.handle_local).p
    if s.task not in ("thermal_cycler", "centrifuge"):
        box(lid, (0.026, 0.009, 0.009), hp, DARK, density=120)
    if s.task == "thermal_cycler":
        low, high = np.array(data["body_bounds"]["reaction-block"])
        center = (low + high) / 2
        # The PCR plate and the reconstructed reaction-block wells have
        # different pitches, so nesting them makes the block intersect the
        # plate. In coarse mode, seat the plate on the block's top surface.
        # Precision mode replaces the broad support with 96 independent hollow
        # square sockets, leaving the negative space needed for insertion.
        bed_top = float(high[2])
        plate_target_z = bed_top + 0.005
        if s.plate_alignment_mode == "coarse":
            root.add_box_collision(
                half_size=[0.076, 0.050, 0.004],
                pose=sapien.Pose([center[0], center[1], bed_top - 0.004]),
            )
        else:
            wall_files = {
                side: square_socket_wall_proxy(
                    side,
                    PCR_SOCKET_TOP_HALF,
                    PCR_SOCKET_BOTTOM_HALF,
                    PCR_SOCKET_WALL,
                    PCR_SOCKET_HEIGHT,
                )
                for side in ("north", "south", "east", "west")
            }
            # The socket floor is the common datum for the visual well bottom
            # and the plate-side frustum bottom.  The plate target is therefore
            # lowered from the old broad-bed datum by roughly 5.3 mm.
            floor_z = bed_top - 0.0053
            plate_target_z = floor_z + 0.005
            socket_centers = tuple(
                np.array([center[0] + x, center[1] + y], dtype=float)
                for x, y in pcr_well_centers()
            )
            s.socket_centers_local = socket_centers
            s.socket_floor_z = floor_z
            for index, (socket_x, socket_y) in enumerate(socket_centers):
                socket_builder = scene.create_actor_builder()
                for side, filename in wall_files.items():
                    socket_builder.add_convex_collision_from_file(
                        filename,
                        pose=sapien.Pose([socket_x, socket_y, floor_z]),
                        density=0,
                    )
                socket_builder.add_box_collision(
                    pose=sapien.Pose([socket_x, socket_y, floor_z]),
                    half_size=[PCR_SOCKET_BOTTOM_HALF, PCR_SOCKET_BOTTOM_HALF, 0.0005],
                    density=0,
                )
                socket_builder.initial_pose = initial
                socket = socket_builder.build_kinematic(
                    name=f"{s.prefix}plate_socket_{index:02d}"
                )
                # Keep the intentional plate/socket contact active, while
                # filtering socket walls against the two robot grippers.  The
                # latter would otherwise make the final release collide even
                # though the fingers are outside the plate footprint.
                for shape in socket._bodies[0].collision_shapes:
                    groups = shape.get_collision_groups()
                    groups[2] |= (1 << 20) | (1 << 21)
                    shape.set_collision_groups(groups)
                s.socket_actors.append(socket)
        s.target_local["plate"] = np.array([center[0], center[1], plate_target_z])
        for y in (-0.041, 0.041):
            box(root, (0.061, 0.0015, 0.005), center + [0, y, bed_top - center[2] + 0.004], DARK)
        for x in (-0.060, 0.060):
            box(root, (0.0015, 0.041, 0.005), center + [x, 0, bed_top - center[2] + 0.004], DARK)
        s.plate_bed_top = bed_top
        s.button_rotation = np.array(data.get("button", {}).get("rotation", np.eye(3)))
        normal = s.button_rotation[:, 2]
        # Source reference point for the classic C1000 inclined control panel.
        s.button_local = np.array(data["sites"]["button"]) + 0.002 * normal
        s.panel_local = s.button_local.copy()
        panel_rotation = s.button_rotation.copy()
        panel_rotation[:, :2] *= -1
        axis_frame = np.column_stack(
            (normal, panel_rotation[:, 0], panel_rotation[:, 1])
        )
        button_layout = [
            ("run", -0.225, 0.047, "blue", "RUN"),
            ("edit", -0.225, 0.027, "blue", "EDIT"),
            ("status", -0.225, 0.007, "blue", "STAT"),
            ("view", -0.225, -0.013, "blue", "VIEW"),
            ("f1", -0.175, -0.025, "soft", "F1"),
            ("f2", -0.145, -0.025, "soft", "F2"),
            ("f3", -0.115, -0.025, "soft", "F3"),
            ("f4", -0.085, -0.025, "soft", "F4"),
            ("key_1", -0.047, 0.0455, "blue", "1"),
            ("key_2", -0.031, 0.0455, "blue", "2"),
            ("key_3", -0.015, 0.0455, "blue", "3"),
            ("key_4", -0.047, 0.0275, "blue", "4"),
            ("key_5", -0.031, 0.0275, "blue", "5"),
            ("key_6", -0.015, 0.0275, "blue", "6"),
            ("key_7", -0.047, 0.0095, "blue", "7"),
            ("key_8", -0.031, 0.0095, "blue", "8"),
            ("key_9", -0.015, 0.0095, "blue", "9"),
            ("key_decimal", -0.047, -0.0085, "blue", "."),
            ("key_0", -0.031, -0.0085, "blue", "0"),
            ("key_minus", -0.015, -0.0085, "blue", "-"),
            ("up", 0.034, 0.0355, "blue", ""),
            ("left", 0.018, 0.0195, "blue", ""),
            ("enter", 0.034, 0.0195, "soft", "ENT"),
            ("right", 0.050, 0.0195, "blue", ""),
            ("down", 0.034, 0.0035, "blue", ""),
            ("back", 0.018, -0.0085, "soft", "BACK"),
        ]
        s.button_names = tuple(entry[0] for entry in button_layout)
        s.button_centers = {
            name: s.button_local
            + panel_rotation[:, 0] * x
            + panel_rotation[:, 1] * y
            for name, x, y, _, _ in button_layout
        }
        for name, _, _, color_name, label in button_layout:
            color = (
                (0.18, 0.39, 0.82, 1)
                if color_name == "blue"
                else (0.78, 0.80, 0.73, 1)
            )
            link = builder.create_link_builder(root)
            link.set_name(s.prefix + name + "_button")
            link.set_joint_name(s.prefix + name + "_button_stroke")
            parent_pose = np.eye(4)
            parent_pose[:3, :3] = axis_frame
            parent_pose[:3, 3] = s.button_centers[name] - 0.006 * normal
            link.set_joint_properties(
                "prismatic",
                limits=[[-0.003, 0]],
                pose_in_parent=sapien.Pose(parent_pose),
                pose_in_child=sapien.Pose(),
                friction=0.02,
                damping=0.08,
            )
            cap_pose = sapien.Pose([0.006, 0, 0])
            link.add_cylinder_visual(
                pose=cap_pose,
                radius=0.0065,
                half_length=0.003,
                material=material(color),
            )
            link.add_cylinder_collision(
                pose=cap_pose,
                radius=0.0065,
                half_length=0.003,
                density=120,
            )
            legend_color = (
                (0.95, 0.96, 0.90, 1)
                if color_name == "blue"
                else (0.16, 0.25, 0.28, 1)
            )
            if name in ("up", "down", "left", "right"):
                add_button_arrow(link, name, legend_color)
            elif label:
                add_button_legend(link, label, legend_color)
    else:
        if has_rebuilt_5430_assets:
            for name, matrix in data["rotor_slots"]["target_frames_model"].items():
                target_frame = sapien.Pose(np.asarray(matrix, dtype=float))
                object_name = "sample" if name == "0" else "balance"
                s.target_pose_local[object_name] = target_frame
                s.target_local[object_name] = np.asarray(target_frame.p)
            s.button_frames = add_physical_buttons(builder, root, data["panel"], s.prefix)
        else:
            low, high = np.array(data["body_bounds"]["rotor"])
            center = (low + high) / 2
            # Backward-compatible collision proxy for older cached model data.
            bottom, radius = float(low[2]), 0.076
            root.add_cylinder_collision(
                radius=0.105,
                half_length=0.003,
                pose=sapien.Pose(
                    [center[0], center[1], bottom], [math.sqrt(0.5), 0, math.sqrt(0.5), 0]
                ),
            )
            for i in range(30):
                a = 2 * math.pi * i / 30
                p = center[:2] + radius * np.array([math.cos(a), math.sin(a)])
                root.add_box_collision(
                    half_size=[0.012, 0.001, 0.014],
                    pose=sapien.Pose(
                        [p[0], p[1], bottom + 0.017], [math.cos(a / 2), 0, 0, math.sin(a / 2)]
                    ),
                )
            for i, name in enumerate(("sample", "balance")):
                a = math.pi / 30 + i * math.pi
                s.target_local[name] = np.array(
                    [center[0] + radius * math.cos(a), center[1] + radius * math.sin(a), bottom + 0.027]
                )
                # Close-fitting insertion guides for the two occupied, opposed wells.
                p = s.target_local[name]
                from ..labware.geometry import tube_well

                tube_well(root, p, DARK)
            s.button_frames = add_physical_buttons(builder, root, data["panel"], s.prefix)
    builder.initial_pose = initial
    s.machine = builder.build(
        name=s.prefix + data["model"], fix_root_link=True
    )
    links = {link.name: link for link in s.machine.get_links()}
    s.lid = links[s.prefix + "lid"]
    if s.task == "thermal_cycler":
        s.lid_joint = next(
            joint for joint in s.machine.get_active_joints()
            if joint.name == s.prefix + "lid_hinge"
        )
        s.lever_joint = next(
            joint for joint in s.machine.get_active_joints()
            if joint.name == s.prefix + "lid_lever_joint"
        )
        s.lever = links[s.prefix + "lid_lever"]
        s.buttons = {
            name: links[s.prefix + name + "_button"] for name in s.button_names
        }
        s.button_joints = {
            name: next(
                joint for joint in s.machine.get_active_joints()
                if joint.name == s.prefix + name + "_button_stroke"
            )
            for name in s.button_names
        }
        for joint in s.button_joints.values():
            joint.set_drive_properties(stiffness=18, damping=0.25, force_limit=12)
            joint.set_drive_target(0)
        s.button = s.buttons["run"]
        s.button_local = s.button_centers["run"]
        s.lever_handle_local = sapien.Pose(np.asarray(frames["lid_lever"])).inv() * sapien.Pose(
            data["sites"]["lid-lever"]
        )
        s.lid_locked = True
        s.lid_joint.set_drive_properties(stiffness=10000, damping=100, force_limit=1000)
        s.lid_joint.set_drive_target(0)
        s.lever_joint.set_drive_properties(stiffness=0.025, damping=0.006, force_limit=0.08)
        s.lever_joint.set_drive_target(0)
    elif s.task == "centrifuge":
        panel = data["panel"]
        s.button_specifications = panel["buttons"]
        s.lid_joint = next(
            joint for joint in s.machine.get_active_joints()
            if joint.name == s.prefix + "lid_hinge"
        )
        s.buttons = {
            name: links[s.prefix + name + "_button"] for name in s.button_frames
        }
        s.button_joints = {
            name: next(
                joint for joint in s.machine.get_active_joints()
                if joint.name == s.prefix + name + "_button_stroke"
            )
            for name in s.button_frames
        }
        for joint in s.button_joints.values():
            joint.set_drive_properties(stiffness=18, damping=0.25, force_limit=12)
            joint.set_drive_target(0)
        s.button = s.buttons["start"]
        s.button_local = s.button_frames["start"].p
        s.button_rotation = s.button_frames["start"].to_transformation_matrix()[:3, :3]
        if has_rebuilt_5430_assets:
            s.rotor = links[s.prefix + "rotor"]
            s.spin_joint = next(
                joint
                for joint in s.machine.get_active_joints()
                if joint.name == s.prefix + "rotor_axis"
            )
            s.spin_joint_index = list(s.machine.get_active_joints()).index(s.spin_joint)
        s.lid_grasp_frame = sapien.Pose(np.asarray(panel["lid_grasp_frame_model"], dtype=float))
        s.lid_push_frame = sapien.Pose(np.asarray(panel["lid_push_frame_model"], dtype=float))
        s.lid_locked = True
        s.lid_opened_since_unlock = False
        s.lid_pop_assist_active = False
        s.lid_joint.set_drive_properties(stiffness=10000, damping=100, force_limit=1000)
        s.lid_joint.set_drive_target(s.lid_closed_angle)
        joint_names = [joint.name for joint in s.machine.get_active_joints()]
        qpos = np.asarray(s.machine.get_qpos()).reshape(-1)
        qpos[joint_names.index(s.lid_joint.name)] = s.lid_closed_angle
        s.machine.set_qpos(qpos)
    if knob is not None:
        s.knob = links[s.prefix + "knob"]
        s.knob_joint = next(
            joint for joint in s.machine.get_active_joints()
            if joint.name == s.prefix + "knob_rotation"
        )
    if s.task not in ("thermal_cycler", "centrifuge"):
        s.button = actor(
            scene,
            s.prefix + "start_button",
            lambda b: box(b, (0.010, 0.009, 0.004), color=(0.12, 0.68, 0.38, 1)),
            initial,
        )
    return s
