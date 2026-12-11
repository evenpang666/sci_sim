"""Animation mesh splitting for the instrument assets bundled with Sci-Sim."""

from hashlib import sha256
from pathlib import Path

import trimesh

from ....config import asset_root

MODELS = {
    "mix_transfer": "vortex_mixer_genie_2",
    "thermal_cycler": "thermal_cycler_biorad_c1000",
    "centrifuge": "centrifuge_eppendorf_5430",
}


def split_moving_visual(folder, part):
    """Split a named source component without changing the imported source GLB.

    Existing imports predate animation. Their GLB geometry names retain the
    original MJCF mesh names, allowing deterministic, transform-preserving
    migration without requiring access to the original AtomBridge checkout.
    """
    folder = Path(folder)
    source = folder / "body.glb"
    digest = sha256(source.read_bytes()).hexdigest()[:16]
    cache = asset_root() / "generated" / f"{folder.name}-{digest}"
    body, moving = cache / "housing.glb", cache / f"{part}.glb"
    if not (body.is_file() and moving.is_file()):
        scene = trimesh.load(source, force="scene", process=False)
        fixed, mobile = [], []
        for node in scene.graph.nodes_geometry:
            matrix, key = scene.graph[node]
            mesh = scene.geometry[key].copy()
            mesh.apply_transform(matrix)
            (mobile if key.startswith(part + "-visual") else fixed).append(mesh)
        if not mobile or not fixed:
            raise ValueError(f"{source}: missing named {part} visual for animation")
        cache.mkdir(parents=True, exist_ok=True)
        trimesh.Scene(fixed).export(body)
        trimesh.Scene(mobile).export(moving)
    return body, moving
