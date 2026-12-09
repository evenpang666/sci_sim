"""Rebuild 5430 link-local visuals, collision meshes, URDF and panel metadata.

The source model is AutoBio's MuJoCo model.  The source density is 1000 kg/m^3,
as declared by its inertia geoms.  The generated URDF uses metres, kilograms,
radians and a Z-up body frame matching the bundled ``model.json`` coordinates.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from scipy.spatial.transform import Rotation


ASSET_DIR = Path(__file__).resolve().parent
DEFAULT_SOURCE = Path(
    "/mnt/Project/EIWorkspace/AutoBio/autobio/assets/instrument/"
    "centrifuge_eppendorf_5430"
)
DEFAULT_MODEL_XML = Path(
    "/mnt/Project/EIWorkspace/AutoBio/autobio/model/instrument/"
    "centrifuge_eppendorf_5430.xml"
)
LINKFORGE_ROOT = Path(
    "/home/goldfish/.config/blender/5.3/extensions/user_default/linkforge"
)
BLENDER = Path("/usr/local/blender/blender-5.3.0-linux-x64/blender")
SOURCE_DENSITY_KG_M3 = 1000.0


BUTTONS = {
    "program_1": (690, 666, 132, 54, "prog 1", "white"),
    "program_2": (856, 674, 132, 54, "prog 2", "white"),
    "program_3": (1018, 674, 132, 54, "prog 3", "white"),
    "program_4": (1178, 674, 132, 54, "prog 4", "white"),
    "program_5": (1344, 670, 132, 54, "prog 5", "white"),
    "nav_up": (365, 710, 52, 52, "up", "blue"),
    "nav_left": (240, 824, 52, 52, "left", "blue"),
    "menu_enter": (364, 830, 52, 52, "menu enter", "blue"),
    "nav_right": (494, 840, 52, 52, "right", "blue"),
    "nav_down": (364, 954, 52, 52, "down", "blue"),
    "open": (1700, 690, 100, 100, "open", "white"),
    "short": (1540, 864, 92, 92, "short", "blue"),
    "start": (1700, 860, 130, 130, "start stop", "blue"),
    "power": (1696, 1016, 92, 92, "power", "white"),
    "rpm_rcf": (494, 1108, 92, 92, "rpm rcf", "white"),
    "time_up": (744, 1130, 90, 90, "time up", "blue"),
    "time_down": (740, 1258, 90, 90, "time down", "blue"),
    "speed_up": (1280, 1136, 90, 90, "speed up", "blue"),
    "speed_down": (1280, 1256, 90, 90, "speed down", "blue"),
}


def vector(text: str | None, fallback: str) -> np.ndarray:
    return np.asarray([float(value) for value in (text or fallback).split()])


def pose_matrix(position: np.ndarray, quaternion_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = quaternion_wxyz
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    matrix[:3, 3] = position
    return matrix


def matrix_from_pose_attributes(element: ET.Element) -> np.ndarray:
    return pose_matrix(
        vector(element.get("pos"), "0 0 0"),
        vector(element.get("quat"), "1 0 0 0"),
    )


def transform_point(matrix: np.ndarray, point: np.ndarray) -> np.ndarray:
    return (matrix @ np.r_[point, 1.0])[:3]


def frame_matrix(center: np.ndarray, width_axis: np.ndarray, up_axis: np.ndarray) -> np.ndarray:
    width_axis = width_axis / np.linalg.norm(width_axis)
    up_axis = up_axis - width_axis * np.dot(width_axis, up_axis)
    up_axis /= np.linalg.norm(up_axis)
    outward = np.cross(width_axis, up_axis)
    outward /= np.linalg.norm(outward)
    matrix = np.eye(4)
    matrix[:3, :3] = np.column_stack([outward, width_axis, up_axis])
    matrix[:3, 3] = center
    return matrix


def matrix_text(matrix: np.ndarray) -> list[list[float]]:
    return np.round(matrix, 10).tolist()


def matrix_origin_attributes(matrix: np.ndarray) -> tuple[str, str]:
    roll, pitch, yaw = Rotation.from_matrix(matrix[:3, :3]).as_euler("xyz")
    xyz = " ".join(f"{value:.10g}" for value in matrix[:3, 3])
    rpy = " ".join(f"{value:.10g}" for value in (roll, pitch, yaw))
    return xyz, rpy


def parse_obj_uv(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    vertices: list[list[float]] = []
    texcoords: list[list[float]] = []
    triangles: list[list[tuple[int, int]]] = []
    for line in path.read_text().splitlines():
        values = line.split()
        if not values:
            continue
        if values[0] == "v":
            vertices.append([float(value) for value in values[1:4]])
        elif values[0] == "vt":
            texcoords.append([float(value) for value in values[1:3]])
        elif values[0] == "f":
            face = [tuple(int(index) - 1 for index in value.split("/")[:2]) for value in values[1:]]
            for index in range(1, len(face) - 1):
                triangles.append([face[0], face[index], face[index + 1]])
    return np.asarray(vertices), np.asarray(texcoords), np.asarray(triangles)


def panel_point(
    pixel_x: float,
    pixel_y: float,
    source_vertices: np.ndarray,
    texcoords: np.ndarray,
    triangles: np.ndarray,
    image_size: tuple[int, int],
    root_frame: np.ndarray,
) -> np.ndarray:
    uv = np.asarray([pixel_x / image_size[0], 1 - pixel_y / image_size[1]])
    for triangle in triangles:
        triangle_uv = np.asarray([texcoords[uv_index] for _, uv_index in triangle])
        edge_matrix = np.column_stack(
            [triangle_uv[1] - triangle_uv[0], triangle_uv[2] - triangle_uv[0]]
        )
        try:
            weights_12 = np.linalg.solve(edge_matrix, uv - triangle_uv[0])
        except np.linalg.LinAlgError:
            continue
        weights = np.asarray([1 - weights_12.sum(), *weights_12])
        if np.min(weights) >= -1e-6:
            points = np.asarray([source_vertices[index] for index, _ in triangle])
            return transform_point(root_frame, weights @ points)
    raise ValueError(f"Panel texture coordinate {pixel_x}, {pixel_y} is not on the source mesh")


def make_panel_metadata(source_assets: Path, root_frame: np.ndarray) -> dict:
    texture_path = source_assets / "body-0.png"
    image_size = Image.open(texture_path).size
    vertices, texcoords, triangles = parse_obj_uv(source_assets / "body-visual-2.obj")
    result = {}
    for name, (pixel_x, pixel_y, pixel_width, pixel_height, label, color) in BUTTONS.items():
        center = panel_point(
            pixel_x, pixel_y, vertices, texcoords, triangles, image_size, root_frame
        )
        left = panel_point(
            pixel_x - pixel_width / 2,
            pixel_y,
            vertices,
            texcoords,
            triangles,
            image_size,
            root_frame,
        )
        right = panel_point(
            pixel_x + pixel_width / 2,
            pixel_y,
            vertices,
            texcoords,
            triangles,
            image_size,
            root_frame,
        )
        top = panel_point(
            pixel_x,
            pixel_y - pixel_height / 2,
            vertices,
            texcoords,
            triangles,
            image_size,
            root_frame,
        )
        bottom = panel_point(
            pixel_x,
            pixel_y + pixel_height / 2,
            vertices,
            texcoords,
            triangles,
            image_size,
            root_frame,
        )
        width_axis = right - left
        up_axis = top - bottom
        surface_frame = frame_matrix(center, width_axis, up_axis)
        result[name] = {
            "frame_model": matrix_text(surface_frame),
            "size_m": [
                round(float(np.linalg.norm(width_axis)), 6),
                round(float(np.linalg.norm(up_axis)), 6),
                0.004,
            ],
            "travel_m": 0.003,
            "color_rgba": (
                [0.055, 0.12, 0.34, 1.0] if color == "blue" else [0.95, 0.95, 0.92, 1.0]
            ),
            "label": label,
            "semantic": name if name in ("open", "start") else "other",
            "source": "center and outline mapped from the AutoBio body-0 texture through body-visual-2 UV triangles",
        }

    button_frames = [
        np.asarray(specification["frame_model"], dtype=float)
        for specification in result.values()
    ]
    panel_center = np.mean([frame[:3, 3] for frame in button_frames], axis=0)
    width_axis = np.mean([frame[:3, 1] for frame in button_frames], axis=0)
    up_axis = np.mean([frame[:3, 2] for frame in button_frames], axis=0)
    panel_frame = frame_matrix(panel_center, width_axis, up_axis)
    return {
        "surface_frame_model": matrix_text(panel_frame),
        "buttons": result,
        "coordinate_source": "AutoBio body-visual-2.obj UV triangles and body-0.png, mapped into the model/body frame",
        "surface_note": "The panel is sloped/curved across the shell. Each button has its own tangent frame sampled from its local UV neighborhood.",
    }


def as_scene(geometries: list[tuple[str, trimesh.Trimesh]]) -> trimesh.Scene:
    scene = trimesh.Scene()
    for name, mesh in geometries:
        scene.add_geometry(mesh, geom_name=name, node_name=name)
    return scene


def load_glb_meshes(path: Path) -> dict[str, trimesh.Trimesh]:
    scene = trimesh.load(path, force="scene", process=False)
    meshes = {}
    for node in scene.graph.nodes_geometry:
        transform, geometry_name = scene.graph.get(node)
        mesh = scene.geometry[geometry_name].copy()
        mesh.apply_transform(transform)
        meshes[node] = mesh
    return meshes


def box_mesh(half_size: np.ndarray, transform: np.ndarray) -> trimesh.Trimesh:
    mesh = trimesh.creation.box(extents=2 * half_size)
    mesh.apply_transform(transform)
    return mesh


def primitive_collision(geom: ET.Element) -> trimesh.Trimesh:
    kind = geom.get("type")
    size = vector(geom.get("size"), "")
    if kind == "box":
        shape = trimesh.creation.box(extents=2 * size)
    elif kind == "cylinder":
        shape = trimesh.creation.cylinder(radius=size[0], height=2 * size[1], sections=32)
    else:
        raise ValueError(f"Unsupported source collision type {kind}")
    shape.apply_transform(matrix_from_pose_attributes(geom))
    return shape


def write_collision_meshes(
    source_assets: Path,
    model: dict,
    root_frame: np.ndarray,
    source_lid: ET.Element,
    source_rotor: ET.Element,
    lid_body_frame: np.ndarray,
    lid_link_frame: np.ndarray,
    rotor_body_frame: np.ndarray,
    rotor_link_frame: np.ndarray,
) -> tuple[dict, dict]:
    collision_dir = ASSET_DIR / "collision"
    collision_dir.mkdir(exist_ok=True)
    for old in collision_dir.glob("*.stl"):
        old.unlink()
    references = {"body": [], "lid": [], "rotor": []}

    for index, record in enumerate(item for item in model["collisions"] if item["group"] == "body"):
        transform = np.asarray(record["matrix"], dtype=float)
        mesh = box_mesh(np.asarray(record["size"], dtype=float), transform)
        name = f"body_{index:02d}.stl"
        mesh.export(collision_dir / name)
        references["body"].append(name)
    body_collision = trimesh.load(source_assets / "body-collision-0.obj", force="mesh", process=False)
    body_collision.apply_transform(root_frame)
    name = f"body_{len(references['body']):02d}.stl"
    body_collision.export(collision_dir / name)
    references["body"].append(name)

    for index, geom in enumerate(source_lid.findall("./geom[@class='collision']")):
        mesh = primitive_collision(geom)
        mesh.apply_transform(np.linalg.inv(lid_link_frame) @ lid_body_frame)
        name = f"lid_{index:02d}.stl"
        mesh.export(collision_dir / name)
        references["lid"].append(name)

    source_joint = source_rotor.find("joint[@name='rotor']")
    pivot = vector(source_joint.get("pos"), "0 0 0")
    replicate = source_rotor.find("frame/replicate")
    if replicate is None:
        raise ValueError("AutoBio rotor collision replicate frame is missing")
    slot_frame = replicate.find("frame")
    if slot_frame is None:
        raise ValueError("AutoBio rotor collision child frame is missing")
    slot_offset = matrix_from_pose_attributes(slot_frame)
    replicate_text = replicate.get("euler", "0 0 0")
    angle = float(replicate_text.split()[2])
    slot_frames = {}
    site = slot_frame.find("site[@name='slot']")
    if site is None:
        raise ValueError("AutoBio rotor slot reference site is missing")
    source_site = matrix_from_pose_attributes(site)
    for slot_index in (0, 15):
        turn = np.eye(4)
        turn[:3, :3] = Rotation.from_euler("z", angle * slot_index).as_matrix()
        pivot_frame = np.eye(4)
        pivot_frame[:3, 3] = pivot
        # The replicated child frame already carries the inverse-pivot offset.
        slot_transform = rotor_body_frame @ pivot_frame @ turn @ slot_offset
        slot_frames[str(slot_index)] = matrix_text(
            slot_transform @ source_site
        )
    rotor_collision_name = "rotor_manual.stl"
    source_collision = ASSET_DIR / "ManuallyConstructed" / "RotorCollision.stl"
    repair_script = ASSET_DIR / "repair_rotor_collision.py"
    blender_project = ASSET_DIR / "ManuallyConstructed" / "RotorCollision.blend"
    if not source_collision.is_file() or not blender_project.is_file():
        raise FileNotFoundError("Manually authored rotor collision source files are missing")
    subprocess.run(
        [
            str(BLENDER), "--background", "--python", str(repair_script), "--",
            str(ASSET_DIR), str(collision_dir / rotor_collision_name),
        ],
        check=True,
    )
    references["rotor"].append(rotor_collision_name)
    return references, slot_frames


def export_rotor_visual() -> None:
    """Export the hand-aligned rotor mesh from its rotor-link coordinates."""
    blender_script = ASSET_DIR / "export_rotor_visual.py"
    if not BLENDER.is_file():
        raise FileNotFoundError(f"Blender executable not found: {BLENDER}")
    visuals_dir = ASSET_DIR / "urdf_visuals"
    with tempfile.TemporaryDirectory(prefix="sci-sim-5430-rotor-") as temporary_dir:
        extracted_obj = Path(temporary_dir) / "rotor_visual.obj"
        subprocess.run(
            [
                str(BLENDER), "--background", "--python", str(blender_script), "--",
                str(ASSET_DIR), str(extracted_obj),
            ],
            check=True,
        )
        rotor = trimesh.load(extracted_obj, force="mesh", process=False)
    if len(rotor.vertices) != 6743 or len(rotor.faces) != 9074:
        raise ValueError(
            "The Blender rotor visual topology changed unexpectedly: "
            f"{len(rotor.vertices)} vertices, {len(rotor.faces)} faces"
        )
    original = load_glb_meshes(ASSET_DIR / "body.glb")["rotor-visual-0.obj"]
    rotor.visual.material = original.visual.material
    as_scene([("rotor_visual", rotor)]).export(visuals_dir / "rotor.glb")


def source_link_inertia(source_assets: Path, filename: str, transform: np.ndarray) -> dict:
    sys.path.insert(0, str(LINKFORGE_ROOT))
    from core.physics.inertia import calculate_mesh_inertia_from_triangles

    mesh = trimesh.load(source_assets / filename, force="mesh", process=False)
    mesh.apply_transform(transform)
    if not mesh.is_watertight:
        raise ValueError(f"Source inertia mesh is not watertight: {filename}")
    volume = abs(float(mesh.volume))
    mass = volume * SOURCE_DENSITY_KG_M3
    center = np.asarray(mesh.center_mass, dtype=float)
    try:
        inertia = calculate_mesh_inertia_from_triangles(
            mesh.vertices.tolist(), mesh.faces.tolist(), mass
        )
        tensor = np.asarray(
            [
                [inertia.ixx, inertia.ixy, inertia.ixz],
                [inertia.ixy, inertia.iyy, inertia.iyz],
                [inertia.ixz, inertia.iyz, inertia.izz],
            ]
        )
        calculation = "LinkForge Core 1.6.0 calculate_mesh_inertia_from_triangles (Mirtich integration)"
    except Exception as error:
        # Some AutoBio inertia meshes are closed and have positive volume, but
        # their joined internal surfaces trigger LinkForge's global-winding
        # cancellation guard. Trimesh's polyhedral integration handles them.
        if "inconsistent global winding" not in str(error):
            raise
        properties = mesh.mass_properties
        center = np.asarray(properties["center_mass"], dtype=float)
        tensor = np.asarray(properties["inertia"], dtype=float) * SOURCE_DENSITY_KG_M3
        calculation = (
            "trimesh 4.x polyhedral mass_properties after LinkForge rejected the joined "
            "AutoBio mesh for global-winding cancellation"
        )
    if np.min(np.linalg.eigvalsh(tensor)) <= 0:
        raise ValueError(f"LinkForge produced invalid inertia for {filename}")
    return {
        "source_mesh": filename,
        "volume_m3": volume,
        "density_kg_m3": SOURCE_DENSITY_KG_M3,
        "mass_kg": mass,
        "center_of_mass_m": center.tolist(),
        "inertia_kg_m2": tensor.tolist(),
        "calculation": calculation,
    }


def write_urdf(inertials: dict, collision_refs: dict, model: dict) -> None:
    def inertial_xml(properties: dict) -> str:
        x, y, z = properties["center_of_mass_m"]
        tensor = properties["inertia_kg_m2"]
        return (
            f'<inertial><origin xyz="{x:.10g} {y:.10g} {z:.10g}" rpy="0 0 0"/>'
            f'<mass value="{properties["mass_kg"]:.10g}"/>'
            f'<inertia ixx="{tensor[0][0]:.10g}" ixy="{tensor[0][1]:.10g}" '
            f'ixz="{tensor[0][2]:.10g}" iyy="{tensor[1][1]:.10g}" '
            f'iyz="{tensor[1][2]:.10g}" izz="{tensor[2][2]:.10g}"/></inertial>'
        )

    def mesh_elements(kind: str, files: list[str]) -> str:
        return "".join(
            f'<{kind} name="{kind}_{index:03d}"><geometry><mesh filename="collision/{name}"/></geometry></{kind}>'
            for index, name in enumerate(files)
        )

    links = []
    for name in ("body", "lid", "rotor"):
        links.append(
            f'<link name="{name}">{inertial_xml(inertials[name])}'
            f'<visual name="{name}_visual"><geometry><mesh filename="urdf_visuals/{name}.glb"/></geometry></visual>'
            f'{mesh_elements("collision", collision_refs[name])}</link>'
        )
    hinge = model["hinge"]
    hinge_xyz = " ".join(f"{value:.10g}" for value in hinge["pivot"])
    lid_frame = np.asarray(model["articulation_frames"]["lid_link_frame_model"])
    hinge_rpy = Rotation.from_matrix(lid_frame[:3, :3]).as_euler("xyz")
    hinge_rpy_text = " ".join(f"{value:.10g}" for value in hinge_rpy)
    rotor_frame = np.asarray(model["articulation_frames"]["rotor_pivot_model"])
    rotor_xyz = " ".join(f"{value:.10g}" for value in rotor_frame[:3, 3])
    rotor_rpy = Rotation.from_matrix(rotor_frame[:3, :3]).as_euler("xyz")
    rotor_rpy_text = " ".join(f"{value:.10g}" for value in rotor_rpy)
    sections = [
        '<?xml version="1.0"?>',
        '<robot name="centrifuge_eppendorf_5430">',
        *links,
        f'<joint name="lid_hinge" type="revolute"><parent link="body"/><child link="lid"/>'
        f'<origin xyz="{hinge_xyz}" rpy="{hinge_rpy_text}"/><axis xyz="-1 0 0"/>'
        '<limit lower="-1.723" upper="0" effort="80" velocity="1.5"/>'
        '<dynamics damping="20" friction="3.2"/></joint>',
        f'<joint name="rotor_axis" type="continuous"><parent link="body"/><child link="rotor"/>'
        f'<origin xyz="{rotor_xyz}" rpy="{rotor_rpy_text}"/><axis xyz="0 0 1"/>'
        '<limit effort="0.5" velocity="100"/><dynamics damping="0.0001" friction="0"/></joint>',
        '</robot>',
    ]
    (ASSET_DIR / "centrifuge.urdf").write_text("\n".join(sections) + "\n")


def build(source_assets: Path, source_xml: Path) -> None:
    model_path = ASSET_DIR / "model.json"
    model = json.loads(model_path.read_text())
    xml_root = ET.parse(source_xml).getroot()
    outer_frame = xml_root.find("worldbody/frame")
    root_frame = matrix_from_pose_attributes(outer_frame)
    source_body = outer_frame.find("body")
    source_lid = source_body.find("body[@name='lid']")
    source_rotor = source_body.find("body[@name='rotor']")
    lid_body_frame = root_frame @ matrix_from_pose_attributes(source_lid)
    lid_pivot = transform_point(
        lid_body_frame, vector(source_lid.find("joint[@name='lid']").get("pos"), "0 0 0")
    )
    lid_link_frame = lid_body_frame.copy()
    lid_link_frame[:3, 3] = lid_pivot
    rotor_body_frame = root_frame @ matrix_from_pose_attributes(source_rotor)
    rotor_pivot = transform_point(
        rotor_body_frame,
        vector(source_rotor.find("joint[@name='rotor']").get("pos"), "0 0 0"),
    )
    rotor_link_frame = rotor_body_frame.copy()
    rotor_link_frame[:3, 3] = rotor_pivot
    rotor_link_frame[:3, :3] = rotor_body_frame[:3, :3]

    model["articulation_frames"] = {
        "coordinate_convention": "metres, kilograms, radians; Z up; model/body frame; SAPIEN quaternions are wxyz",
        "root_frame_source_transform": matrix_text(root_frame),
        "lid_pivot_model": lid_pivot.tolist(),
        "lid_link_frame_model": matrix_text(lid_link_frame),
        "rotor_pivot_model": matrix_text(rotor_link_frame),
        "source_joint_parameters": {
            "lid_axis_source": vector(source_lid.find("joint[@name='lid']").get("axis"), "1 0 0").tolist(),
            "lid_range_rad": [-1.723, 0.0],
            "rotor_axis_source": vector(source_rotor.find("joint[@name='rotor']").get("axis"), "0 0 1").tolist(),
            "rotor_damping": float(source_rotor.find("joint[@name='rotor']").get("damping", "0")),
        },
        "coordinate_note": "The body.glb and model.json are expressed in the fixed body/model frame after the source XML's outer +0.0263094 m Z frame transform. URDF child visuals are exported in their own link frames.",
    }

    visuals_dir = ASSET_DIR / "urdf_visuals"
    visuals_dir.mkdir(exist_ok=True)
    body_meshes = load_glb_meshes(ASSET_DIR / "body.glb")
    lid_meshes = load_glb_meshes(ASSET_DIR / "lid.glb")
    static_body = [(name, mesh) for name, mesh in body_meshes.items() if name != "rotor-visual-0.obj"]
    as_scene(static_body).export(visuals_dir / "body.glb")
    export_rotor_visual()
    local_lid = []
    local_lid_transform = np.linalg.inv(lid_link_frame) @ lid_body_frame
    for name in ("lid-visual-0.obj", "lid-visual-1.obj"):
        mesh = trimesh.load(source_assets / name, force="mesh", process=False)
        mesh.apply_transform(local_lid_transform)
        reference = lid_meshes.get(name)
        if reference is not None and hasattr(reference.visual, "material"):
            mesh.visual.material = reference.visual.material
        local_lid.append((name, mesh))
    as_scene(local_lid).export(visuals_dir / "lid.glb")
    model["panel"] = make_panel_metadata(source_assets, root_frame)
    # The lid sites lie on the existing source lid geometry. Frames are in the
    # fixed body frame and follow the rigid lid link at runtime.
    source_lid_site = source_lid.find("site[@name='lid']")
    grasp_frame = lid_body_frame @ matrix_from_pose_attributes(source_lid_site)
    # The centered source site puts the gripper over the program keys. Keep
    # the grasp on the same lid rim while moving it toward the right end.
    grasp_frame[:3, 3] += np.array([0.13, 0.0, 0.0])
    push_point_link = np.array([-0.17, 0.014, 0.18])
    push_point = transform_point(lid_link_frame, push_point_link)
    push_width = lid_link_frame[:3, :3] @ np.array([-1.0, 0.0, 0.0])
    push_up = lid_link_frame[:3, :3] @ np.array([0.0, 0.0, 1.0])
    model["panel"]["lid_grasp_frame_model"] = matrix_text(
        grasp_frame
    )
    model["panel"]["lid_push_frame_model"] = matrix_text(
        frame_matrix(push_point, push_width, push_up)
    )
    model["panel"]["lid_frame_note"] = "The grasp frame starts from AutoBio's lid site transformed through the source lid body frame, then shifts 0.13 m along the body X axis to the right end of the existing rim so the gripper clears the program keys. The push center is an engineering estimate in the lid link frame, placed on the exterior surface away from the hinge and latch pinch points."

    collisions, slot_frames = write_collision_meshes(
        source_assets,
        model,
        root_frame,
        source_lid,
        source_rotor,
        lid_body_frame,
        lid_link_frame,
        rotor_body_frame,
        rotor_link_frame,
    )
    inertials = {
        "body": source_link_inertia(source_assets, "body-inertia.obj", root_frame),
        "lid": source_link_inertia(source_assets, "lid-inertia.obj", np.linalg.inv(lid_link_frame) @ lid_body_frame),
        "rotor": source_link_inertia(source_assets, "rotor-inertia.obj", np.linalg.inv(rotor_link_frame) @ rotor_body_frame),
    }
    model["physics"] = {
        "source_density_kg_m3": SOURCE_DENSITY_KG_M3,
        "mass_basis": "AutoBio source inertia meshes with the 1000 kg/m^3 density declared in the source XML",
        "inertia_calculation": "LinkForge Core 1.6.0 Mirtich mesh integration, called from the installed Blender 5.3 extension source tree",
        "links": inertials,
        "collision_meshes": collisions,
        "collision_basis": "AutoBio body/lid source collision proxies; rotor collision is exported from the manually authored Blender mesh after a 1 um topology repair",
        "known_approximations": [
            "The source density is a model assumption, not a measured instrument mass.",
            "The OPEN button, keycaps and lid latch are reconstructed physical interaction geometry.",
            "The rotor collision mesh is manually authored and its bore dimensions are not automatically inferred from the target frames.",
            "The rotor collision mesh is welded within 1 um and degenerate faces are dissolved during asset generation; the editable Blender project and original STL remain unchanged.",
            "The AutoBio rotor visual has no UV coordinates or image texture; its original solid-color rotor material is retained.",
        ],
    }
    model["rotor_slots"] = {
        "coordinate_frame": "model/body frame in metres; frame matrices map slot-local coordinates into the model/body frame",
        "collision_slots": [0, 15],
        "source_replicate_count": 30,
        "source_replicate_angle_rad": float(
            source_rotor.find("frame/replicate").get("euler", "0 0 0").split()[2]
        ),
        "target_frames_model": slot_frames,
        "note": "Target poses use AutoBio replicate indices 0 and 15. The manually authored collision mesh is expected to align with these operational slot frames.",
    }
    model["asset_files"] = {
        "urdf": "centrifuge.urdf",
        "urdf_visual_directory": "urdf_visuals",
        "collision_directory": "collision",
        "rotor_visual_source": "ManuallyConstructed/RotorCollision.blend#rotor-visual-0.obj",
        "rotor_collision_source": "ManuallyConstructed/RotorCollision.blend#collision (1 um weld and degenerate cleanup)",
    }
    model["source_provenance"] = {
        "source_model_xml": str(source_xml),
        "source_assets_directory": str(source_assets),
        "source_model_xml_sha256": hashlib.sha256(source_xml.read_bytes()).hexdigest(),
        "source_asset_sha256": {
            path.name: hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(source_assets.iterdir())
            if path.is_file()
        },
        "manual_rotor_visual_project_sha256": hashlib.sha256(
            (ASSET_DIR / "ManuallyConstructed" / "RotorCollision.blend").read_bytes()
        ).hexdigest(),
        "manual_rotor_collision_sha256": hashlib.sha256(
            (ASSET_DIR / "ManuallyConstructed" / "RotorCollision.stl").read_bytes()
        ).hexdigest(),
        "rotor_collision_repair": {
            "script": "repair_rotor_collision.py",
            "weld_distance_m": 1e-6,
            "operations": ["weld_nearby_vertices", "dissolve_degenerate_faces"],
        },
    }
    write_urdf(inertials, collisions, model)
    model_path.write_text(json.dumps(model, indent=2) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-assets", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--source-xml", type=Path, default=DEFAULT_MODEL_XML)
    args = parser.parse_args()
    build(args.source_assets, args.source_xml)


if __name__ == "__main__":
    main()
