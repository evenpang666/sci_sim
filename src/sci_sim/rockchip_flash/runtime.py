"""LubanCat-4 scene assembly, measured contact facts, and visual feedback.

The asset contract is the only source of board/connector geometry. Fixtures and
host UI are original simulation props. Firmware execution, indicator lights and
host messages are explicit deterministic proxies; they do not emulate a SoC.
Only reset moves rigid board/plug actors. Feedback moves collision-free visuals.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import sapien
from PIL import Image, ImageDraw, ImageFont

from ..asset_runtime.primitives import actor, box, material
from ..config import TABLE_TOP, asset_root
from .state import RockchipFacts, RockchipFlashState

ASSET_DIRECTORY = Path(__file__).resolve().parents[1] / "resources/bundled_assets/instruments/lubancat4"
# Original prop dimensions, not manufacturer hardware dimensions.
TRAY_SIZE = np.array([0.16, 0.12, 0.012])
BENCH_SIZE = np.array([0.24, 0.20, 0.020])
FLOOR_TOP = 0.008
STANDOFF_HEIGHT = 0.012  # Original fixture: clears measured bottom-component envelope.
HOST_BUTTON_LOCAL = np.array([0.105, -0.050, 0.025])
HOST_SCREEN_LOCAL = np.array([-0.015, 0.012, 0.0221])


def _array(value):
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    return np.asarray(value)


def _pose(actor):
    return actor.pose.sp


def _unit(value):
    vector = np.asarray(value, dtype=float)
    norm = np.linalg.norm(vector)
    if vector.shape != (3,) or not np.isfinite(vector).all() or norm < 1e-10:
        raise ValueError(f"Invalid direction: {value!r}")
    return vector / norm


def _record_pose(record):
    return sapien.Pose(record.get("position_m", [0, 0, 0]), record.get("quaternion_wxyz", [1, 0, 0, 0]))


def _asset_path(folder, relative):
    path = (folder / relative).resolve()
    if not path.is_relative_to(folder.resolve()) or not path.is_file():
        raise FileNotFoundError(f"LubanCat-4 asset missing or outside its package: {relative}")
    return path


def load_contract(folder=None):
    """Load validated runtime geometry; no generic board fallback is supplied."""
    folder = ASSET_DIRECTORY if folder is None else Path(folder)
    path = folder / "asset_contract.json"
    if not path.is_file():
        raise FileNotFoundError(f"LubanCat-4 assets are not prepared: {path}")
    contract = json.loads(path.read_text())
    coordinates = contract["coordinate_system"]
    if coordinates.get("unit") != "m" or coordinates.get("up") != "+Z":
        raise ValueError("LubanCat-4 runtime requires metres and a +Z-up asset contract")
    size = np.asarray(contract["geometry"]["pcb_size_m"], dtype=float)
    if size.shape != (3,) or not np.isfinite(size).all() or np.any(size <= 0):
        raise ValueError("pcb_size_m must contain three finite positive dimensions")
    collision_file = _asset_path(folder, contract["artifacts"]["collision_file"])
    if json.loads(collision_file.read_text()) != contract["collision"]:
        raise ValueError("LubanCat-4 collision.json differs from asset_contract.json collision records")
    for name in ("board", "power_plug", "usb_plug"):
        _asset_path(folder, contract["artifacts"][f"{name}_visual"])
        physics = contract["physics"][name]
        if not math.isfinite(physics["mass_kg"]) or physics["mass_kg"] <= 0:
            raise ValueError(f"Invalid {name} mass")
        inertia = np.asarray(physics["inertia_kg_m2"], dtype=float)
        inertia = np.diag(inertia) if inertia.shape == (3,) else inertia
        if (inertia.shape != (3, 3) or not np.isfinite(inertia).all()
                or not np.allclose(inertia, inertia.T) or np.linalg.eigvalsh(inertia).min() <= 0):
            raise ValueError(f"Invalid {name} inertia tensor")
        values = np.linalg.eigvalsh(inertia)
        if values[-1] > values[:2].sum() * (1 + 1e-6):
            raise ValueError(f"Non-physical principal inertia for {name}")
        parts = contract["collision"][name]["primitives"]
        if not parts:
            raise ValueError(f"No independent collision proxies for {name}")
        for part in parts:
            if part["shape"] == "convex":
                _asset_path(folder, part["path"])
            elif part["shape"] == "box":
                if np.any(np.asarray(part["size_m"]) <= 0):
                    raise ValueError(f"Non-positive collision box: {name}")
            elif part["shape"] == "cylinder":
                if min(part["radius_m"], part["length_m"]) <= 0:
                    raise ValueError(f"Invalid collision cylinder: {name}")
            else:
                raise ValueError(f"Unsupported collision shape: {part['shape']}")
    for name in ("power", "usb"):
        interface = contract["interfaces"][name]
        _unit(interface["outward_axis_local"])
        _unit(contract["plugs"][name]["insertion_axis_local"])
        if interface["insertion_depth_m"] <= 0:
            raise ValueError(f"Invalid insertion depth: {name}")
    return contract


@dataclass
class RockchipHardware:
    contract: dict
    folder: Path
    test_nest: dict = field(default_factory=dict)
    test_nest_collision: dict = field(default_factory=dict)
    screen: object = None
    screen_materials: list = field(default_factory=list)
    feedback_key: tuple | None = None
    cables: dict = field(default_factory=dict)
    leds: dict = field(default_factory=dict)
    host_start: object = None
    labels: dict = field(default_factory=dict)
    elapsed: float = 0.0
    measured: dict = field(default_factory=dict)
    reset_poses: dict = field(default_factory=dict)


def load_test_nest(folder):
    """Validate the original passive tooling and all independent collision files."""
    spec = json.loads(_asset_path(folder, "test_nest.json").read_text())
    if spec.get("unit") != "m" or spec.get("up") != "+Z":
        raise ValueError("Test nest requires metres and +Z up")
    expected = [0, 0, FLOOR_TOP + STANDOFF_HEIGHT + 0.0008]
    if not np.allclose(spec["board_seated_center_m"], expected, atol=1e-8, rtol=0):
        raise ValueError("Test nest seating height differs from runtime support height")
    _asset_path(folder, spec["visual"])
    friction = spec["guide_friction_estimate"]
    if any(not math.isfinite(friction[key]) or friction[key] < 0
           for key in ("static", "dynamic", "restitution")):
        raise ValueError("Invalid estimated test nest friction")
    collision = json.loads(_asset_path(folder, spec["collision"]).read_text())
    if not collision["primitives"]:
        raise ValueError("Missing test nest collision proxies")
    for part in collision["primitives"]:
        position = np.asarray(part["position_m"])
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError("Invalid test nest collision position")
        if part["shape"] == "convex":
            _asset_path(folder, part["path"])
        elif part["shape"] == "box":
            size = np.asarray(part["size_m"])
            if size.shape != (3,) or not np.isfinite(size).all() or np.any(size <= 0):
                raise ValueError("Invalid test nest collision box")
        else:
            raise ValueError(f"Unsupported test nest collision: {part['shape']}")
    return spec, collision


def sample_layout(rng, randomize=True, instrument_size=None):
    """Separated original trays, cable rests and host within the lab table."""
    nominal = {
        "source_rack": (-0.31, -0.17),
        "instrument": (-0.02, -0.15),
        "pass_area": (0.28, -0.22),
        "fail_area": (0.28, -0.02),
        "cable_rack": (-0.31, 0.04),
        "controller": (0.00, 0.19),
    }
    # Small independent jitter cannot close the nominal fixture clearance.
    return {
        name: [float(position[0] + delta[0]), float(position[1] + delta[1]), TABLE_TOP]
        for name, position in nominal.items()
        for delta in [rng.uniform(-0.012, 0.012, 2) if randomize else np.zeros(2)]
    }


def _mass(builder, record):
    tensor = np.asarray(record["inertia_kg_m2"], dtype=float)
    tensor = np.diag(tensor) if tensor.shape == (3,) else tensor
    moments, axes = np.linalg.eigh(tensor)
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    transform = np.eye(4)
    transform[:3, :3] = axes
    transform[:3, 3] = record["center_of_mass_m"]
    builder.set_mass_and_inertia(record["mass_kg"], sapien.Pose(transform), moments)


def _build_rigid(scene, s, name, initial):
    hw = s.rockchip
    builder = scene.create_actor_builder()
    builder.initial_pose = initial
    visual = hw.contract["artifacts"][f"{name}_visual"]
    # GLBs deliberately retain the contract's world-up coordinates; importer
    # conversion is recorded by the export script and verified independently.
    visual_pose = _record_pose(hw.contract.get("export", {}).get("runtime_visual_transform", {}))
    builder.add_visual_from_file(str(_asset_path(hw.folder, visual)), pose=visual_pose)
    physics = hw.contract["physics"][name]
    friction = physics.get("friction", {})
    if isinstance(friction, (float, int)):
        friction = {"static": friction, "dynamic": friction}
    physical_material = sapien.physx.PhysxMaterial(
        friction.get("static", 0.55), friction.get("dynamic", 0.45), friction.get("restitution", 0.0)
    )
    for part in hw.contract["collision"][name]["primitives"]:
        options = {"pose": _record_pose(part), "material": physical_material, "density": 0}
        if part["shape"] == "box":
            builder.add_box_collision(half_size=np.asarray(part["size_m"]) / 2, **options)
        elif part["shape"] == "cylinder":
            # SAPIEN cylinder length axis is X; local quaternion is explicit.
            builder.add_cylinder_collision(radius=part["radius_m"], half_length=part["length_m"] / 2, **options)
        else:
            builder.add_convex_collision_from_file(str(_asset_path(hw.folder, part["path"])), **options)
    _mass(builder, physics)
    obj = builder.build(name=s.prefix + "lubancat4_" + name)
    for body in obj._bodies:
        body.set_linear_damping(0.15)
        body.set_angular_damping(0.15)
        body.set_solver_position_iterations(16)
        body.set_solver_velocity_iterations(4)
        # Default centimetre-scale offsets would obscure real USB clearances.
        for shape in body.get_collision_shapes():
            shape.set_contact_offset(0.00015)
            shape.set_rest_offset(0.0)
    return obj


def _tray(scene, s, key, size, color, initial):
    def draw(builder):
        box(builder, (size[0] / 2, size[1] / 2, FLOOR_TOP / 2), (0, 0, FLOOR_TOP / 2), (0.14, 0.18, 0.21, 1))
        # The surrounding rim stays outside the real PCB and all plug routes.
        for side in (-1, 1):
            box(builder, (size[0] / 2, 0.002, 0.002), (0, side * (size[1] / 2 - 0.002), 0.010), color)
            box(builder, (0.002, size[1] / 2 - 0.004, 0.002), (side * (size[0] / 2 - 0.002), 0, 0.010), color)
        box(builder, (size[0] / 2 - 0.004, size[1] / 2 - 0.004, 0.0002), (0, 0, FLOOR_TOP + 0.0002), (0.23, 0.28, 0.30, 1), collision=False)
        if key == "workbench":
            nest = s.rockchip.test_nest
            builder.add_visual_from_file(str(_asset_path(s.rockchip.folder, nest["visual"])))
            friction = nest["guide_friction_estimate"]
            mat = sapien.physx.PhysxMaterial(friction["static"], friction["dynamic"], 0)
            pieces = s.rockchip.test_nest_collision
            for part in pieces["primitives"]:
                options = {"pose": _record_pose(part), "material": mat}
                if part["shape"] == "box":
                    builder.add_box_collision(half_size=np.asarray(part["size_m"]) / 2, **options)
                else:
                    builder.add_convex_collision_from_file(
                        str(_asset_path(s.rockchip.folder, part["path"])), **options
                    )
        if key == "source_rack":
            # Four open collars support the PCB around its actual mounting
            # holes. The bottom components stay clear of the tray floor.
            # The 2.9 mm square bore remains open through every collar.
            outer, inner = 0.00215, 0.00145
            wall, middle = (outer - inner) / 2, (outer + inner) / 2
            z = FLOOR_TOP + STANDOFF_HEIGHT / 2
            for hole in s.rockchip.contract["geometry"]["holes_m"]:
                for sign in (-1, 1):
                    box(builder, (wall, outer, STANDOFF_HEIGHT / 2),
                        (hole[0] + sign * middle, hole[1], z), (0.36, 0.40, 0.42, 1))
                    box(builder, (inner, wall, STANDOFF_HEIGHT / 2),
                        (hole[0], hole[1] + sign * middle, z), (0.36, 0.40, 0.42, 1))
    fixture = actor(scene, s.prefix + "rockchip_" + key, draw, initial)
    if key == "workbench":
        for body in fixture._bodies:
            for shape in body.get_collision_shapes():
                shape.set_contact_offset(0.00015)
                shape.set_rest_offset(0.0)
    return fixture


def build_station(scene, s, initial):
    """Build the real board and independent task props from the asset contract."""
    contract = load_contract()
    s.rockchip = RockchipHardware(contract, ASSET_DIRECTORY)
    nest_path = ASSET_DIRECTORY / "test_nest.json"
    nest, nest_collision = load_test_nest(ASSET_DIRECTORY)
    s.rockchip.test_nest = nest
    s.rockchip.test_nest_collision = nest_collision
    s.instrument_size = tuple(BENCH_SIZE)
    contract_path = ASSET_DIRECTORY / "asset_contract.json"
    sources_path = ASSET_DIRECTORY / "sources.json"
    sources = json.loads(sources_path.read_text())
    source_step = next((record for record in sources.get("sources", [])
                        if str(record.get("path", "")).lower().endswith((".step", ".stp"))), {})
    s.asset_metadata = {
        "model": "LubanCat-4", "contract": "instruments/lubancat4/asset_contract.json",
        "contract_sha256": hashlib.sha256(contract_path.read_bytes()).hexdigest(),
        "source_step_sha256": source_step.get("sha256"),
        "sources_manifest_sha256": hashlib.sha256(sources_path.read_bytes()).hexdigest(),
        "visual_sha256": {name: hashlib.sha256(_asset_path(ASSET_DIRECTORY, contract["artifacts"][name + "_visual"]).read_bytes()).hexdigest()
                          for name in ("board", "power_plug", "usb_plug")},
        "collision_file_sha256": hashlib.sha256(_asset_path(ASSET_DIRECTORY, contract["artifacts"]["collision_file"]).read_bytes()).hexdigest(),
        "hardware_revision": contract.get("hardware_revision", "see asset contract"),
        "physics": "Independent primitive/convex proxies with contract mass and inertia",
        "abstraction": "Host recognition, flashing, first boot, reboot and LEDs are simulation proxies; cables visual only",
        "indicator_proxy": {"power": "Constant while powered", "sys": "After final boot pass only: two pulses per 1 second, [0,.12) and [.24,.36); timing is a display proxy. Earlier patterns are not simulated"},
        "fixture_dimension_basis": "Original simulation prop design; not manufacturer CAD",
        "guided_test_nest": {
            "spec_sha256": hashlib.sha256(nest_path.read_bytes()).hexdigest(),
            "collision_sha256": hashlib.sha256(_asset_path(ASSET_DIRECTORY, nest["collision"]).read_bytes()).hexdigest(),
            "visual_sha256": hashlib.sha256(_asset_path(ASSET_DIRECTORY, nest["visual"]).read_bytes()).hexdigest(),
            "convex_mesh_sha256": {
                part["path"]: hashlib.sha256(_asset_path(ASSET_DIRECTORY, part["path"]).read_bytes()).hexdigest()
                for part in nest_collision["primitives"] if part["shape"] == "convex"
            },
            "specification": nest,
        },
        "fixture_geometry_m": {
            "workbench": [0.24, 0.20, 0.026], "source_rack": [0.16, 0.12, 0.020],
            "pass_area": [0.16, 0.12, 0.012], "fail_area": [0.16, 0.12, 0.012],
            "cable_rack": [0.17, 0.08, 0.012], "controller_with_key": [0.29, 0.19, 0.029],
            "board_support_collar": {"height": STANDOFF_HEIGHT, "outer_width": 0.0043, "bore_width": 0.0029,
                                     "scope": "source rack only; workbench bearing lands are in test_nest_collision.json"},
        },
    }
    s.machine = _tray(scene, s, "workbench", BENCH_SIZE, (0.43, 0.61, 0.68, 1), initial)
    for key, color in (
        ("source_rack", (0.35, 0.48, 0.56, 1)),
        ("pass_area", (0.20, 0.62, 0.39, 1)),
        ("fail_area", (0.72, 0.29, 0.26, 1)),
    ):
        s.fixtures[key] = _tray(scene, s, key, TRAY_SIZE, color, initial)

    def cable_rest(builder):
        box(builder, (0.085, 0.040, 0.004), (0, 0, 0.004), (0.20, 0.26, 0.29, 1))
        for x in (-0.038, 0.038):
            for y in (-0.013, 0.013):
                box(builder, (0.025, 0.002, 0.002), (x, y, 0.010), (0.38, 0.45, 0.48, 1))
    s.fixtures["cable_rack"] = actor(scene, s.prefix + "rockchip_cable_rest", cable_rest, initial)

    def host(builder):
        box(builder, (0.145, 0.095, 0.010), (0, 0, 0.010), (0.10, 0.13, 0.17, 1))
        box(builder, (0.115, 0.065, 0.0007), (-0.015, 0.012, 0.0207), (0.035, 0.045, 0.06, 1), collision=False)
        for x in (-0.11, 0.11):
            box(builder, (0.006, 0.0006, 0.003), (x, 0.0955, 0.015), (0.025, 0.03, 0.035, 1), collision=False)
    s.fixtures["controller"] = actor(scene, s.prefix + "rockchip_host", host, initial)
    s.rockchip.host_start = actor(
        scene, s.prefix + "rkdevtool_upgrade_key",
        lambda builder: box(builder, (0.019, 0.013, 0.004), color=(0.22, 0.49, 0.65, 1)), initial,
    )
    # This is a separate physical host-side control, never the board MR key.
    for name in ("board", "power_plug", "usb_plug"):
        s.objects[name] = _build_rigid(scene, s, name, initial)
    return s


def _proxy_floor(contract, name, quaternion):
    rotation = sapien.Pose(q=quaternion).to_transformation_matrix()[:3, :3]
    low = math.inf
    for part in contract["collision"][name]["primitives"]:
        transform = _record_pose(part).to_transformation_matrix()
        center = rotation @ transform[:3, 3]
        if part["shape"] == "box":
            half = np.asarray(part["size_m"]) / 2
            radius_z = (np.abs(rotation @ transform[:3, :3])[2] * half).sum()
            low = min(low, center[2] - radius_z)
        elif part["shape"] == "cylinder":
            axis = (rotation @ transform[:3, :3])[:, 0]
            radius_z = abs(axis[2]) * part["length_m"] / 2 + math.sqrt(max(0, 1 - axis[2] ** 2)) * part["radius_m"]
            low = min(low, center[2] - radius_z)
        elif "bounds_m" in part:
            corners = np.array(np.meshgrid(*zip(*part["bounds_m"]))).T.reshape(-1, 3)
            low = min(low, ((corners @ transform[:3, :3].T + transform[:3, 3]) @ rotation.T)[:, 2].min())
        else:
            raise ValueError(f"Convex collision requires bounds_m for a safe reset: {name}")
    return float(low)


def reset_station(s, layout):
    """The sole rigid-actor repositioning path, called by Station.set_layout."""
    hw = s.rockchip
    for key, fixture in s.fixtures.items():
        fixture.set_pose(sapien.Pose(s.world(layout[key])))
    s.machine.set_pose(sapien.Pose(s.world(layout["instrument"])))
    for name, obj in s.objects.items():
        plug = None if name == "board" else name.removesuffix("_plug")
        q = [1, 0, 0, 0] if plug is None else hw.contract["plugs"][plug].get("rest_quaternion_wxyz", [1, 0, 0, 0])
        anchor = np.asarray(layout["source_rack" if plug is None else "cable_rack"])
        offset = np.zeros(3) if plug is None else np.array([-0.038 if plug == "power" else 0.038, 0, 0])
        offset[2] = ((FLOOR_TOP + STANDOFF_HEIGHT + hw.contract["geometry"]["pcb_size_m"][2] / 2)
                     if plug is None else (FLOOR_TOP - _proxy_floor(hw.contract, name, q))) + 0.0004
        pose = sapien.Pose(s.world(anchor + offset), q)
        obj.set_pose(pose)
        obj.set_linear_velocity(np.zeros((1, 3)))
        obj.set_angular_velocity(np.zeros((1, 3)))
        hw.reset_poses[name] = pose
    hw.host_start.set_pose(sapien.Pose(s.world(np.asarray(layout["controller"]) + HOST_BUTTON_LOCAL)))
    hw.elapsed = 0
    hw.measured.clear()
    hw.feedback_key = None
    _position_labels(s)


def _font(size):
    try:
        return ImageFont.truetype("DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default()


def _plane_file():
    path = asset_root() / "generated" / "rockchip_panel_v1.obj"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("v -0.5 -0.5 0\nv 0.5 -0.5 0\nv 0.5 0.5 0\nv -0.5 0.5 0\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\nf 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n")
    return str(path)


def _wire_segment_file():
    """Original 64-triangle smooth capsule, replacing the 1024-triangle primitive."""
    path = asset_root() / "generated" / "rockchip_cable_segment_v2.obj"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        radius, half, sides = 0.0016, 0.008, 8
        a = math.sqrt(0.5)
        vertices, normals = [[-half - radius, 0, 0]], [[-1, 0, 0]]
        for x, r, nx, radial in ((-half - radius * a, radius * a, -a, a),
                                  (-half, radius, 0, 1), (half, radius, 0, 1),
                                  (half + radius * a, radius * a, a, a)):
            for index in range(sides):
                angle = 2 * math.pi * index / sides
                vertices.append([x, r * math.cos(angle), r * math.sin(angle)])
                normals.append([nx, radial * math.cos(angle), radial * math.sin(angle)])
        vertices.append([half + radius, 0, 0])
        normals.append([1, 0, 0])
        faces = []
        for index in range(sides):
            faces.append([1, 2 + (index + 1) % sides, 2 + index])
        for ring in range(3):
            for index in range(sides):
                a, b = 2 + ring * sides + index, 2 + ring * sides + (index + 1) % sides
                c, d = a + sides, b + sides
                faces.extend([[a, b, d], [a, d, c]])
        for index in range(sides):
            faces.append([2 + 3 * sides + index, 2 + 3 * sides + (index + 1) % sides, len(vertices)])
        lines = ["# Original Sci-Sim visual cable capsule, X axis; 64 triangles"]
        lines.extend("v " + " ".join(map(str, value)) for value in vertices)
        lines.extend("vn " + " ".join(map(str, value)) for value in normals)
        lines.extend("f " + " ".join(f"{index}//{index}" for index in face) for face in faces)
        path.write_text("\n".join(lines) + "\n")
    return str(path)


def _texture(image):
    return sapien.render.RenderTexture2D(np.asarray(image).copy(), "R8G8B8A8Unorm", srgb=True)


def _panel(scene, name, image, width, height, initial):
    mat = material((1, 1, 1, 1))
    mat.base_color_texture = _texture(image)
    mat.roughness = 0.55
    panel = actor(scene, name, lambda builder: builder.add_visual_from_file(
        _plane_file(), scale=[width, height, 1], material=mat), initial)
    materials = []
    for body in panel._bodies:
        render = body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
        if render:
            materials.extend(shape.material for shape in render.render_shapes
                             if isinstance(shape, sapien.render.RenderShapeTriangleMesh))
    return panel, materials


def _screen_image(state):
    image = Image.new("RGBA", (1200, 680), "#111b24")
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 1200, 75), fill="#203846")
    draw.text((32, 18), "LubanCat-4 | RKDevTool", font=_font(36), fill="#e5eef1")
    draw.text((32, 99), "Debian update.img  ->  eMMC", font=_font(32), fill="#e5eef1")
    connected = "MASKROM DETECTED" if state.maskrom_recognized else "Waiting for MASKROM"
    draw.text((32, 153), connected, font=_font(30), fill="#72d3e8")
    color = "#e78273" if state.board_result == "fail" or state.failed else "#8bd1a5"
    draw.text((32, 222), state.phase.upper().replace("_", " "), font=_font(42), fill=color)
    # Wrap the readable measured/proxy status without truncating result reasons.
    words, lines, line = state.host_status.split(), [], ""
    for word in words:
        candidate = f"{line} {word}".strip()
        if draw.textlength(candidate, font=_font(26)) > 1110:
            lines.append(line)
            line = word
        else:
            line = candidate
    lines.append(line)
    for index, line in enumerate(lines[:3]):
        draw.text((32, 294 + index * 36), line, font=_font(26), fill="#d8e0e4")
    draw.rounded_rectangle((32, 425, 1168, 462), radius=8, fill="#2c414c")
    if state.progress > 0:
        draw.rounded_rectangle((32, 425, 32 + max(10, int(1136 * state.progress)), 462), radius=8, fill=color)
    draw.text((32, 492), "Board result: " + state.board_result.upper(), font=_font(30), fill=color)
    draw.line((32, 554, 1168, 554), fill="#415763", width=2)
    draw.text((32, 578), "SIMULATION PROXY: firmware, timing, boot and indicators", font=_font(24), fill="#a1b3be")
    draw.text((32, 620), "Physical host key: START UPGRADE", font=_font(24), fill="#9cd7e5")
    return image


def build_feedback(scene, s):
    hw = s.rockchip
    initial = sapien.Pose(s.world([0, 0, TABLE_TOP]))
    hw.screen, hw.screen_materials = _panel(scene, s.prefix + "rockchip_screen", _screen_image(RockchipFlashState()), 0.218, 0.1235, initial)
    for key, title, color in (
        ("source_rack", "UNTESTED", "#c5d2da"),
        ("instrument", "LUBANCAT-4 / TEST", "#bbdae4"),
        ("pass_area", "PASS", "#8bd1a5"),
        ("fail_area", "FAIL", "#e99b91"),
        ("cable_rack", "POWER     USB OTG", "#c5d2da"),
        ("host_key", "START", "#c5e4eb"),
    ):
        image = Image.new("RGBA", (640, 96), "#24343e")
        draw = ImageDraw.Draw(image)
        draw.text((320, 48), title, anchor="mm", font=_font(44), fill=color)
        width = 0.14 if key != "host_key" else 0.030
        hw.labels[key], _ = _panel(scene, s.prefix + "rockchip_label_" + key, image, width, width * 0.15, initial)
    for name in ("power", "usb"):
        # Many short spheres overlap along a smooth curve; visuals have no
        # collision or cable physics. Segment count does not change endpoints.
        def wire(builder):
            builder.add_visual_from_file(_wire_segment_file(), material=material((0.035, 0.045, 0.055, 1)))
        hw.cables[name] = [actor(scene, s.prefix + f"rockchip_{name}_cable_{i}", wire, initial) for i in range(64)]
    for index, led in enumerate(hw.contract["interfaces"].get("leds", [])):
        color = led.get("colour", [0.2, 0.9, 0.3, 1])
        color = list(color) + [1] if len(color) == 3 else color
        def light(builder, color=color):
            builder.add_sphere_visual(radius=0.00065, material=material(color, emission=1))
        hw.leds[led.get("id", str(index))] = (led, actor(scene, s.prefix + "rockchip_led_" + str(index), light, initial))


def _position_labels(s):
    hw = s.rockchip
    if hw.screen:
        hw.screen.set_pose(sapien.Pose(s.world(np.asarray(s.layout["controller"]) + HOST_SCREEN_LOCAL)))
    for key, label in hw.labels.items():
        if key == "host_key":
            position = np.asarray(s.layout["controller"]) + HOST_BUTTON_LOCAL + [0, 0, 0.0042]
        else:
            position = np.asarray(s.layout[key]) + [0, -0.081 if key == "instrument" else -0.048 if key != "cable_rack" else -0.030, 0.0123]
        label.set_pose(sapien.Pose(s.world(position)))


def _entities(obj):
    return {body.entity for body in obj._bodies}


def _contact_pair(contacts, one, two):
    # PhysX also returns speculative manifolds within its contact offsets. A
    # nonzero impulse or near-zero separation is required for actual contact.
    a, b = _entities(one), _entities(two)
    return [contact for contact in contacts
            if ((contact.bodies[0].entity in a and contact.bodies[1].entity in b)
                or (contact.bodies[1].entity in a and contact.bodies[0].entity in b))
            and any(point.separation <= 0.000005 or np.linalg.norm(point.impulse) > 1e-8
                    for point in contact.points)]


def insertion_measurement(board_pose, plug_pose, interface, plug, contact):
    """Evaluate a physical mating pose and contact, without snapping either body.

    The socket frame is its outer mouth. The plug's foremost mating point must
    reach the recorded depth inside that mouth. Contact alone is insufficient.
    """
    board_matrix = board_pose.to_transformation_matrix()
    plug_matrix = plug_pose.to_transformation_matrix()
    rotation = board_matrix[:3, :3]
    outward = rotation @ _unit(interface["outward_axis_local"])
    mouth = board_matrix[:3, 3] + rotation @ np.asarray(interface["position_m"])
    tip = plug_matrix[:3, 3] + plug_matrix[:3, :3] @ np.asarray(plug["mating_tip_m"])
    target = mouth - outward * interface["insertion_depth_m"]
    difference = tip - target
    depth_error = float(difference @ outward)
    lateral_error = float(np.linalg.norm(difference - outward * depth_error))
    alignment = float((plug_matrix[:3, :3] @ _unit(plug["insertion_axis_local"])) @ -outward)
    clearance = np.asarray(interface.get("socket_clearance_m", [0.0005, 0.0005]), dtype=float)
    # These are numerical contact tolerances, not enlarged sockets. The
    # contract may tighten them after measuring its collision clearance.
    lateral_tolerance = float(interface.get("lateral_tolerance_m", max(0.0003, clearance.min() / 2)))
    axial_tolerance = float(interface.get("axial_tolerance_m", 0.00065))
    roll_ok = True
    # Cylindrical power plugs are roll symmetric. USB-C accepts 180 degrees;
    # its transverse frame still matters, otherwise a 90-degree tip fits by pose.
    if "up_axis_local" in interface and "up_axis_local" in plug:
        socket_up = rotation @ _unit(interface["up_axis_local"])
        plug_up = plug_matrix[:3, :3] @ _unit(plug["up_axis_local"])
        roll_ok = abs(float(socket_up @ plug_up)) > math.cos(math.radians(8))
    within = bool(abs(depth_error) <= axial_tolerance and lateral_error <= lateral_tolerance
                  and alignment > math.cos(math.radians(8)) and roll_ok)
    seated = bool(contact and within)
    return {"seated": seated, "within_mating_envelope": within, "axial_error_m": depth_error, "lateral_error_m": lateral_error,
            "axis_alignment": alignment, "roll_ok": bool(roll_ok), "physical_contact": bool(contact)}


def _board_in_region(s, key, contacts):
    board = s.objects["board"]
    fixture = s.machine if key == "instrument" else s.fixtures[key]
    pose = _pose(board)
    transform = pose.to_transformation_matrix()
    size = np.asarray(s.rockchip.contract["geometry"]["pcb_size_m"])
    corners = np.array([[x, y, 0] for x in (-size[0] / 2, size[0] / 2) for y in (-size[1] / 2, size[1] / 2)])
    corners = corners @ transform[:3, :3].T + transform[:3, 3]
    half = (BENCH_SIZE if key == "instrument" else TRAY_SIZE)[:2] / 2 - 0.005
    center = s.world(s.layout[key])
    within = np.all(np.abs(corners[:, :2] - center[:2]) <= half)
    return bool(within and transform[2, 2] > math.cos(math.radians(5))
                and abs(pose.p[2] - center[2]) < 0.05 and _contact_pair(contacts, board, fixture))


def _mr_contact(s, contacts, fingers):
    board = s.objects["board"]
    record = s.rockchip.contract["interfaces"]["mr"]
    inverse = _pose(board).inv().to_transformation_matrix()
    normal = _unit(record.get("normal_local", [0, 0, 1]))
    center = np.asarray(record["position_m"])
    half = np.asarray(record["size_m"]) / 2
    board_entities = _entities(board)
    for contact in contacts:
        entities = {body.entity for body in contact.bodies}
        if not entities.intersection(board_entities) or not entities.intersection(fingers):
            continue
        for point in contact.points:
            # A point on the real MR collision top, approached by a fingertip.
            local = inverse[:3, :3] @ point.position + inverse[:3, 3]
            if (np.all(np.abs(local - center) <= half + [0.0002, 0.0002, 0.0003])
                    and (local - center) @ normal >= -0.0003
                    and abs(float((_pose(board).to_transformation_matrix()[:3, :3] @ normal) @ point.normal)) > 0.6
                    and np.linalg.norm(point.impulse) > 1e-7):
                return True
    return False


def measure_facts(base):
    s = base.station
    hw = s.rockchip
    contacts = base.scene.get_contacts()
    board = s.objects["board"]
    measurements = {}
    for name in ("power", "usb"):
        obj = s.objects[name + "_plug"]
        measurements[name] = insertion_measurement(
            _pose(board), _pose(obj), hw.contract["interfaces"][name], hw.contract["plugs"][name],
            _contact_pair(contacts, board, obj),
        )
    # Wrong-port feedback uses a measured mating envelope and board contact;
    # no electrical connection can be inferred from a cable action command.
    wrong = []
    for name, other in (("power", "usb"), ("usb", "power")):
        wrong.append(insertion_measurement(
            _pose(board), _pose(s.objects[name + "_plug"]), hw.contract["interfaces"][other], hw.contract["plugs"][name],
            _contact_pair(contacts, board, s.objects[name + "_plug"]),
        )["seated"])
    fingers = {body.entity for agent in base.active_agents
               for link in (agent.finger1_link, agent.finger2_link) for body in link._bodies}
    left, right = [set().union(*(_entities(link) for link in agent.robot.get_links())) for agent in base.active_agents]
    impulses = {}
    for contact in contacts:
        a, b = (body.entity for body in contact.bodies)
        if a in right and b in left:
            a, b = b, a
            sign = -1
        elif a in left and b in right:
            sign = 1
        else:
            continue
        impulses.setdefault((a, b), np.zeros(3))
        impulses[(a, b)] += sign * sum((point.impulse for point in contact.points), np.zeros(3))
    host_pressed = any(_contact_pair(contacts, link, hw.host_start)
                       and base.contact(link, hw.host_start, threshold=0.02)
                       for agent in base.active_agents for link in (agent.finger1_link, agent.finger2_link))
    stable = np.linalg.norm(_array(board.linear_velocity)) < 0.005 and np.linalg.norm(_array(board.angular_velocity)) < 0.05
    facts = RockchipFacts(
        board_on_bench=_board_in_region(s, "instrument", contacts),
        board_stable=stable,
        board_released=not base.is_held(board),
        power_connected=measurements["power"]["seated"], usb_connected=measurements["usb"]["seated"],
        mr_pressed=_mr_contact(s, contacts, fingers), host_start_pressed=host_pressed,
        board_in_pass=_board_in_region(s, "pass_area", contacts),
        board_in_fail=_board_in_region(s, "fail_area", contacts),
        dropped=any(_pose(obj).p[2] < TABLE_TOP - 0.04 for obj in s.objects.values()),
        robot_collision=any(np.linalg.norm(value) / base.scene.px.timestep > 2.0 for value in impulses.values()),
        wrong_port=any(wrong),
    )
    hw.measured = {"facts": facts.to_dict(), "insertions": measurements,
                   "board_linear_speed_m_s": float(np.linalg.norm(_array(board.linear_velocity))),
                   "board_angular_speed_rad_s": float(np.linalg.norm(_array(board.angular_velocity)))}
    return facts


def _cable_curve(controller, name, end, count):
    # Route behind and around the host, keeping its display/key readable.
    start = controller + [-0.11 if name == "power" else 0.11, 0.096, 0.015]
    knots = np.array([start, start + [0, 0.035, 0.008],
                      controller + [-0.18, 0.14, 0.010],
                      controller + [-0.18, -0.13, 0.010],
                      end + [0.030, 0, 0.015], end])
    padded = np.vstack([knots[0], knots, knots[-1]])
    dense = []
    t = np.linspace(0, 1, 40, endpoint=False)[:, None]
    for index in range(len(knots) - 1):
        a, b, c, d = padded[index:index + 4]
        dense.append(0.5 * ((2 * b) + (-a + c) * t
                           + (2 * a - 5 * b + 4 * c - d) * t ** 2
                           + (-a + 3 * b - 3 * c + d) * t ** 3))
    dense = np.vstack([*dense, end])
    distance = np.r_[0, np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))]
    parameters = np.linspace(0, distance[-1], count + 1)
    return np.column_stack([np.interp(parameters, distance, dense[:, axis]) for axis in range(3)])


def update_feedback(s, state, facts=None, dt=0, reset=False):
    """Update collision-free cables/indicators and host UI, never rigid parts."""
    hw = s.rockchip
    if reset:
        hw.elapsed, hw.feedback_key = 0.0, None
    hw.elapsed += dt
    _position_labels(s)
    key = (state.phase, state.board_result, state.host_status, state.maskrom_recognized, int(state.progress * 100))
    if key != hw.feedback_key and hw.screen_materials:
        texture = _texture(_screen_image(state))
        for mat in hw.screen_materials:
            mat.base_color_texture = texture
            mat.emission_texture = texture
            mat.emission = [0.35, 0.35, 0.35, 1]
        hw.feedback_key = key
    board_pose = _pose(s.objects["board"])
    for name, (record, light) in hw.leds.items():
        mode = record.get("role", "power" if name.lower() in ("power", "pwr") else "activity")
        cycle = hw.elapsed % 1.0
        pulse = cycle < 0.12 or 0.24 <= cycle < 0.36
        visible = state.powered and (mode == "power" or (state.board_result == "pass" and pulse))
        light.set_pose(board_pose * sapien.Pose(record["position_m"]) if visible else sapien.Pose(s.world([0, 0, -2])))
    for name, segments in hw.cables.items():
        plug_pose = _pose(s.objects[name + "_plug"])
        cable_local = hw.contract["plugs"][name].get("cable_anchor_m", hw.contract["plugs"][name].get("cable_exit_m", [0, 0, 0]))
        end = (plug_pose * sapien.Pose(cable_local)).p
        points = _cable_curve(s.world(s.layout["controller"]), name, end, len(segments))
        for segment, a, b in zip(segments, points[:-1], points[1:]):
            direction = _unit(b - a)
            q = np.r_[1 + direction[0], 0, -direction[2], direction[1]]
            q = q / np.linalg.norm(q) if np.linalg.norm(q) > 1e-8 else [0, 0, 0, 1]
            segment.set_pose(sapien.Pose((a + b) / 2, q))
