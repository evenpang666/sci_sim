"""Runtime collision-volume visualization for the Xbox viewer.

The visualizer deliberately creates render-only entities from the collision
shapes already owned by SAPIEN PhysX components.  It never adds a second
collision channel and never changes the simulation geometry.  When enabled,
the normal render bodies are hidden and the debug entities follow their source
body/link poses each frame. The normal layer can be hidden, shown alongside
the collision layer, or shown by itself.
"""

from __future__ import annotations

import hashlib
import shutil
import tempfile
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any

import numpy as np
import sapien


def _pose(value) -> sapien.Pose:
    return sapien.Pose(np.asarray(value.p, dtype=np.float64), np.asarray(value.q, dtype=np.float64))


def _name(value: Any) -> str:
    entity = getattr(value, "entity", value)
    name = getattr(entity, "name", None)
    if name is None:
        getter = getattr(entity, "get_name", None)
        name = getter() if getter is not None else "body"
    return str(name)


@dataclass
class _BodyVisual:
    body: Any
    entity: sapien.Entity
    shape_count: int


class CollisionViewMode(str, Enum):
    """What the viewer draws while an Xbox session is running."""

    VISUAL = "visual"
    COLLISION = "collision"
    OVERLAY = "overlay"

    def next(self) -> CollisionViewMode:
        return {
            CollisionViewMode.VISUAL: CollisionViewMode.COLLISION,
            CollisionViewMode.COLLISION: CollisionViewMode.OVERLAY,
            CollisionViewMode.OVERLAY: CollisionViewMode.VISUAL,
        }[self]


class CollisionVolumeView:
    """Three-state view of collision shapes loaded into a SAPIEN scene."""

    def __init__(self, scene):
        # ManiSkill wraps the single underlying SAPIEN scene in ``sub_scenes``.
        # Accept both the wrapper and a raw SAPIEN scene for unit/smoke tests.
        self.scene = getattr(scene, "sub_scenes", [scene])[0]
        self.mode = CollisionViewMode.VISUAL
        self._built = False
        self._body_visuals: list[_BodyVisual] = []
        self._debug_entities: list[sapien.Entity] = []
        self._normal_components: list[sapien.render.RenderBodyComponent] = []
        self._saved_visibility: dict[Any, int] = {}
        self._mesh_dir = Path(tempfile.mkdtemp(prefix="sci_sim_collision_view_"))
        self._mesh_cache: dict[str, Path] = {}
        self.unsupported_shapes = 0

    @property
    def body_count(self) -> int:
        return len(self._body_visuals)

    @property
    def shape_count(self) -> int:
        return sum(item.shape_count for item in self._body_visuals)

    @property
    def enabled(self) -> bool:
        """Backward-compatible indication that a collision layer is visible."""
        return self.mode is not CollisionViewMode.VISUAL

    def status(self) -> str:
        state = self.mode.value
        if not self._built:
            return f"collision_view={state}"
        suffix = f" unsupported={self.unsupported_shapes}" if self.unsupported_shapes else ""
        return f"collision_view={state} bodies={self.body_count} shapes={self.shape_count}{suffix}"

    def toggle(self) -> CollisionViewMode:
        """Advance visual -> collision -> overlay -> visual."""
        return self.next_mode()

    def next_mode(self) -> CollisionViewMode:
        mode = self.mode.next()
        self.set_mode(mode)
        return mode

    def set_mode(self, mode: CollisionViewMode | str) -> None:
        mode = CollisionViewMode(mode)
        if mode is not CollisionViewMode.VISUAL and not self._built:
            self._build()
        if mode is self.mode:
            return

        if mode is CollisionViewMode.COLLISION:
            self._hide_visuals()
        else:
            self._restore_visuals()

        self._set_debug_visibility(mode is not CollisionViewMode.VISUAL)
        self.mode = mode

    def set_enabled(self, enabled: bool) -> None:
        """Compatibility shim for callers using the previous two-state API."""
        self.set_mode(CollisionViewMode.COLLISION if enabled else CollisionViewMode.VISUAL)

    def _set_debug_visibility(self, visible: bool) -> None:
        for item in self._debug_entities:
            component = item.find_component_by_type(sapien.render.RenderBodyComponent)
            if component is not None:
                component.visibility = int(visible)

    def update(self) -> None:
        """Follow source body/link poses after each physics step."""
        if not self._built:
            return
        for item in self._body_visuals:
            item.entity.set_pose(_pose(item.body.entity_pose))

    def close(self) -> None:
        self._restore_visuals()
        for entity in self._debug_entities:
            try:
                entity.remove_from_scene()
            except RuntimeError:
                pass
        self._debug_entities.clear()
        self._body_visuals.clear()
        self._normal_components.clear()
        shutil.rmtree(self._mesh_dir, ignore_errors=True)
        self._built = False
        self.mode = CollisionViewMode.VISUAL

    def _hide_visuals(self) -> None:
        for component in self._normal_components:
            if component not in self._saved_visibility:
                self._saved_visibility[component] = int(component.visibility)
            component.visibility = 0

    def _restore_visuals(self) -> None:
        for component, visibility in self._saved_visibility.items():
            try:
                component.visibility = visibility
            except RuntimeError:
                pass
        self._saved_visibility.clear()

    def _capture_normal_components(self) -> None:
        self._normal_components = [
            entity.find_component_by_type(sapien.render.RenderBodyComponent)
            for entity in self.scene.get_entities()
        ]
        self._normal_components = [component for component in self._normal_components if component is not None]

    def _iter_bodies(self):
        seen: set[int] = set()
        for entity in self.scene.get_all_actors():
            for component in entity.components:
                if not hasattr(component, "collision_shapes"):
                    continue
                if id(component) in seen:
                    continue
                seen.add(id(component))
                yield component
        for articulation in self.scene.get_all_articulations():
            for link in articulation.get_links():
                if not link.collision_shapes or id(link) in seen:
                    continue
                seen.add(id(link))
                yield link

    @staticmethod
    def _material(body):
        # For articulation links, ``link.entity.name`` is only the local URDF
        # link name.  ``link.name`` contains the full actor/articulation name,
        # which is what identifies Sci-Sim robot links reliably here.
        body_name = str(getattr(body, "name", ""))
        articulation = getattr(body, "articulation", None)
        articulation_name = str(getattr(articulation, "name", ""))
        is_robot = "scisim_" in body_name or "scisim_" in articulation_name
        if is_robot:
            color = [0.03, 0.25, 1.0, 0.55]
        elif "ground" in body_name or "floor" in body_name:
            color = [0.45, 0.48, 0.52, 0.25]
        else:
            color = [1.0, 0.28, 0.02, 0.40]
        return sapien.render.RenderMaterial(
            base_color=color,
            roughness=0.42,
            emission=[color[0] * 0.15, color[1] * 0.15, color[2] * 0.15, 1.0],
        )

    def _build(self) -> None:
        self._capture_normal_components()
        for body in self._iter_bodies():
            shapes = list(getattr(body, "collision_shapes", ()))
            if not shapes:
                continue
            builder = self.scene.create_actor_builder()
            material = self._material(body)
            added = 0
            for shape in shapes:
                if self._add_shape(builder, shape, material):
                    added += 1
            if not added:
                continue
            render_component = builder.build_render_component()
            entity = builder.build_entity()
            entity.set_name(f"collision_view_{getattr(body, 'name', _name(body))}")
            entity.add_component(render_component)
            entity.add_to_scene(self.scene)
            entity.set_pose(_pose(body.entity_pose))
            render_component.visibility = 0
            self._debug_entities.append(entity)
            self._body_visuals.append(_BodyVisual(body, entity, added))
        self._built = True

    def _add_shape(self, builder, shape, material) -> bool:
        pose = shape.local_pose
        kind = type(shape).__name__.lower()
        try:
            if "box" in kind:
                builder.add_box_visual(pose=pose, half_size=tuple(np.asarray(shape.half_size)), material=material)
            elif "sphere" in kind:
                builder.add_sphere_visual(pose=pose, radius=float(shape.radius), material=material)
            elif "cylinder" in kind:
                builder.add_cylinder_visual(
                    pose=pose, radius=float(shape.radius), half_length=float(shape.half_length), material=material
                )
            elif "capsule" in kind:
                builder.add_capsule_visual(
                    pose=pose, radius=float(shape.radius), half_length=float(shape.half_length), material=material
                )
            elif "plane" in kind:
                # SAPIEN planes are infinite.  A large render-only patch makes
                # the floor collision visible without pretending it is finite.
                builder.add_plane_visual(pose=pose, scale=(12.0, 12.0, 1.0), material=material)
            elif "convex" in kind or "mesh" in kind:
                path = self._mesh_file(shape)
                if path is None:
                    self.unsupported_shapes += 1
                    return False
                builder.add_visual_from_file(
                    str(path), pose=pose, scale=tuple(np.asarray(shape.scale)), material=material
                )
            else:
                self.unsupported_shapes += 1
                return False
        except (AttributeError, RuntimeError, TypeError, ValueError):
            self.unsupported_shapes += 1
            return False
        return True

    def _mesh_file(self, shape) -> Path | None:
        vertices = np.asarray(shape.vertices, dtype=np.float64)
        triangles = np.asarray(shape.triangles, dtype=np.int64)
        if vertices.ndim != 2 or vertices.shape[1] != 3 or triangles.ndim != 2 or triangles.shape[1] != 3:
            return None
        digest = hashlib.sha1(vertices.tobytes() + triangles.tobytes()).hexdigest()
        if digest in self._mesh_cache:
            return self._mesh_cache[digest]
        path = self._mesh_dir / f"convex_{digest}.obj"
        with path.open("w", encoding="utf-8") as stream:
            for vertex in vertices:
                stream.write(f"v {vertex[0]:.9g} {vertex[1]:.9g} {vertex[2]:.9g}\n")
            for triangle in triangles:
                stream.write(f"f {int(triangle[0]) + 1} {int(triangle[1]) + 1} {int(triangle[2]) + 1}\n")
        self._mesh_cache[digest] = path
        return path
