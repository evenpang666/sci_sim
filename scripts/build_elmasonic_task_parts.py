"""Extract independently handled ChemLab parts from the assembled Elmasonic GLB."""
from pathlib import Path

import trimesh


ASSET_DIR = (
    Path(__file__).resolve().parents[1]
    / "src/sci_sim/resources/bundled_assets/instruments/elmasonic_s60h"
)
PARTS = {
    "basket": "elma_elmasonics60h__basket",
    "cover": "elma_elmasonics60h__cover",
    "cover_handle": "elma_elmasonics60h__cover_handle",
}


def main():
    source = trimesh.load(ASSET_DIR / "model.glb", force="scene")
    output_dir = ASSET_DIR / "task_parts"
    output_dir.mkdir(parents=True, exist_ok=True)
    for part, node in PARTS.items():
        if node not in source.graph.nodes:
            raise ValueError(f"GLB is missing component node {node!r}")
        _, geometry_name = source.graph.get(node)
        mesh = source.geometry[geometry_name].copy()
        destination = output_dir / f"{part}.glb"
        destination.write_bytes(trimesh.exchange.gltf.export_glb(mesh))
        print(f"{destination.relative_to(ASSET_DIR)}: {len(mesh.vertices)} vertices, {len(mesh.faces)} faces")


if __name__ == "__main__":
    main()
