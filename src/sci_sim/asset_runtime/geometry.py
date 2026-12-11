"""Small cached manufacturing details; contact geometry remains conservative."""

from functools import lru_cache
from hashlib import sha256
from itertools import product

import numpy as np
import trimesh

from ..config import asset_root


@lru_cache(maxsize=256)
def chamfered_box(half):
    """A closed 24-vertex bevelled shell with flat faces, in metre units."""
    half = np.asarray(half, dtype=float)
    bevel = min(0.0025, float(half.min()) * 0.18)
    vertices = []
    for signs in product((-1, 1), repeat=3):
        for axis in range(3):
            corner = half - bevel
            corner[axis] = half[axis]
            vertices.append(corner * np.asarray(signs))
    mesh = trimesh.convex.convex_hull(np.asarray(vertices))
    key = sha256(half.tobytes()).hexdigest()[:16]
    path = asset_root() / "generated" / f"bevel-v1-{key}.obj"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        mesh.export(path)
    return str(path)
