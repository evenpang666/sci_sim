"""Render the process model's phase on the upper face of the 25 mm glass.

The surface markers are not physics actors or process sensors. Their colours,
footprints and exaggerated thicknesses are illustrations, not material data.
"""

import numpy as np
import sapien

# Substrate origin is its lower face. Leave a narrow uncoated rim for visual identification.
GLASS_TOP_M = 0.002
FILM_HALF_SIZE_M = (0.0118, 0.0118, 0.00006)
_LAYERS = {
    "dosed": ((0.91, 0.32, 0.018, 1), 0.18),
    "wet": ((0.60, 0.18, 0.012, 1), 0.22),
    "dry": ((0.32, 0.095, 0.011, 1), 0.43),
    "annealed": ((0.043, 0.014, 0.008, 1), 0.34),
}


def _drop(material):
    """A shallow cap with a flat underside, fixed at the centre of the glass."""
    import trimesh

    radii = np.linspace(0.004, 0.0, 10)
    profile = np.column_stack((radii, 0.0013 * (1 - (radii / 0.004) ** 2)))
    mesh = trimesh.creation.revolve(np.vstack(([0, 0], profile)), sections=48)
    return sapien.render.RenderShapeTriangleMesh(
        mesh.vertices, mesh.faces, mesh.vertex_normals, np.zeros((len(mesh.vertices), 2)), material
    )


class FilmVisual:
    """Visual-only layers sharing the substrate entity, pose and segmentation ID."""

    def __init__(self, substrate):
        self.layers = {}
        self.phase = "bare"
        if not substrate.scene.can_render():
            return
        entity = substrate._objs[0]  # Sci-Sim uses one CPU physics scene.
        for phase, (color, roughness) in _LAYERS.items():
            mat = sapien.render.RenderMaterial(base_color=color, roughness=roughness, specular=0.28)
            if phase == "dosed":
                shape = _drop(mat)
                z = GLASS_TOP_M
            else:
                shape = sapien.render.RenderShapeBox(FILM_HALF_SIZE_M, mat)
                z = GLASS_TOP_M + FILM_HALF_SIZE_M[2]
            shape.local_pose = sapien.Pose([0, 0, z])
            layer = sapien.render.RenderBodyComponent()
            layer.name = f"film_{phase}"
            layer.attach(shape)
            layer.visibility = 0
            entity.add_component(layer)
            self.layers[phase] = layer

    def sync(self, phase):
        """Select exactly one layer, or none when bare. Call again after trace replay."""
        if phase != "bare" and phase not in _LAYERS:
            raise ValueError(f"Unknown film phase: {phase!r}")
        for name, layer in self.layers.items():
            layer.visibility = int(phase == name)
        self.phase = phase

    def reset(self):
        self.sync("bare")


def capture_film(scene, substrate, *, width=720, height=540):
    """Render a temporary inspection view, independent of the four policy cameras."""
    from mani_skill.utils.sapien_utils import look_at

    if not scene.can_render():
        raise RuntimeError("Film inspection needs a rendering backend")
    sub_scene = scene.sub_scenes[0]
    camera = sub_scene.add_camera("film_inspection", width, height, 0.60, 0.003, 2.0)
    lamp = sub_scene.add_point_light(
        (substrate.pose.sp * sapien.Pose([-0.027, 0.014, 0.054])).p, [0.004] * 3
    )
    try:
        view = look_at([0.008, -0.032, 0.058], [0, 0, GLASS_TOP_M])
        camera.local_pose = substrate.pose.sp * view.sp
        scene.update_render()
        camera.take_picture()
        rgb = camera.get_picture("Color")[..., :3]
        if np.issubdtype(rgb.dtype, np.floating):
            return np.clip(rgb * 255, 0, 255).astype(np.uint8)
        return rgb.copy()
    finally:
        sub_scene.remove_camera(camera)
        sub_scene.remove_light(lamp)
