"""Prepare explicit SI geometry/physics contract from the aligned official CAD cache.

All non-measured physical values and omitted optional hardware are declared in
this output. This is build tooling; it is not needed to load the packaged task.
"""

from __future__ import annotations

import argparse
import gzip
import json
from itertools import pairwise
from pathlib import Path

import numpy as np
from PIL import Image


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--processed", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    (a.output / "textures").mkdir(exist_ok=True)
    with gzip.open(a.processed / "official_meshes.json.gz", "rt") as stream:
        cache = json.load(stream)
    features = json.loads((a.processed / "dxf_features.json").read_text())
    v = np.asarray(cache["parts"][0]["vertices_mm"])
    offset = np.array([-v[:, 0].min() - 42.5, -v[:, 1].min() - 28, 0.7])
    xf = np.eye(4)
    xf[:3, :3] *= 0.001
    xf[:3, 3] = offset * 0.001
    alignment = {
        "step_mm_to_board_m": xf.tolist(),
        "pcb_part_index": 0,
        "exclude_part_indices": [20, 24, 25],
        "excluded_parts": "Optional WiFi module and inserted microSD/SIM cards absent from the standard bare board task",
        "package_labels": [],
    }
    (a.processed / "alignment.json").write_text(json.dumps(alignment, indent=2))
    for side in ["top", "bottom"]:
        mask = Image.open(a.processed / f"{side}_silk.png").convert("RGBA")
        base = Image.new("RGBA", mask.size, (18, 23, 30, 255))
        ink = Image.new("RGBA", mask.size, (211, 215, 205, 255))
        base.paste(ink, (0, 0), mask.getchannel("A"))
        pins = Image.open(a.processed / f"{side}_pin.png").convert("RGBA")
        base.paste(Image.new("RGBA", mask.size, (154, 158, 153, 255)), (0, 0), pins.getchannel("A"))
        base.convert("RGB").save(a.output / "textures" / f"pcb_{side}.png")
        orm = np.zeros((4096, 4096, 3), dtype=np.uint8)
        orm[:] = [255, 112, 16]
        pm = np.asarray(pins.getchannel("A")) > 80
        sm = np.asarray(mask.getchannel("A")) > 80
        orm[pm] = [255, 70, 224]
        orm[sm & ~pm] = [255, 155, 0]
        Image.fromarray(orm).save(a.output / "textures" / f"pcb_{side}_orm.png")
    board = []

    def box(name, center, size, owner=board, source="Official STEP bounding envelope, simplified"):
        owner.append(
            {
                "name": name,
                "shape": "box",
                "position_m": np.round(center, 9).tolist(),
                "size_m": np.round(size, 9).tolist(),
                "quaternion_wxyz": [1, 0, 0, 0],
                "basis": source,
            }
        )

    # Rectangular strips keep square approximations to all four mounting bores
    # open. They also leave the top left notch open in the PCB silhouette.
    xs = sorted(
        set(
            [-0.0425, 0.0425]
            + [(x - 42.5 + d) / 1000 for x in [23.50008, 81.499964] for d in [-1.3, 1.3]]
        )
    )
    ys = sorted(
        set(
            [-0.028, 0.028]
            + [(y - 28 + d) / 1000 for y in [3.50012, 52.500022] for d in [-1.3, 1.3]]
        )
    )
    holes = [
        ((x - 42.5) / 1000, (y - 28) / 1000)
        for x in [23.50008, 81.499964]
        for y in [3.50012, 52.500022]
    ]
    for x0, x1 in pairwise(xs):
        for y0, y1 in pairwise(ys):
            x = (x0 + x1) / 2
            y = (y0 + y1) / 2
            if any(abs(x - hx) < 0.0013 and abs(y - hy) < 0.0013 for hx, hy in holes):
                continue
            box(
                "PCB strip",
                [x, y, 0],
                [x1 - x0, y1 - y0, 0.0016],
                source="85x56x1.6mm PCB; rounded corners/notch approximated by strips, bores remain open as 2.6mm squares",
            )
    for i, part in enumerate(cache["parts"]):
        if i == 0 or i in alignment["exclude_part_indices"] or i in [4, 5, 26, 27, 28]:
            continue
        vertices = np.array(part["vertices_mm"]) * 0.001 + offset * 0.001
        lo = vertices.min(0)
        hi = vertices.max(0)
        box(f"CAD {i} {part['name']}", (lo + hi) / 2, hi - lo)
    # Main packages integral to the board STEP, with explicit height estimates.
    for comp in features["sides"]["TOP"]["main_component_boxes"]:
        if not comp["reference"].startswith("U"):
            continue
        lo = np.asarray(comp["bounds"]["min_mm"])
        hi = np.asarray(comp["bounds"]["max_mm"])
        h = 0.0008 if comp["reference"] != "U9" else 0.0012
        box(
            comp["reference"],
            [(lo[0] + hi[0]) / 2000 - 0.0425, (lo[1] + hi[1]) / 2000 - 0.028, 0.0008 + h / 2],
            [(hi[0] - lo[0]) / 1000, (hi[1] - lo[1]) / 1000, h],
            source="Exact DXF XY footprint; main package height from STEP .8mm, SoC 1.2mm; U13 .8mm estimated",
        )
    interfaces = {}
    for key, idx, y in [("power", 4, 11.4290855), ("usb", 5, 40.399970)]:
        vertices = np.asarray(cache["parts"][idx]["vertices_mm"]) * 0.001 + offset * 0.001
        lo = vertices.min(0)
        hi = vertices.max(0)
        mouth = hi[0]
        yc = (y - 28) / 1000
        zc = (0.1 + 3.31) / 2000 + 0.0007
        interfaces[key] = {
            "position_m": [float(mouth), yc, zc],
            "quaternion_wxyz": [1, 0, 0, 0],
            "outward_axis_local": [1, 0, 0],
            "up_axis_local": [0, 0, 1],
            "insertion_depth_m": 0.006,
            "socket_clearance_m": [0.00016, 0.00011],
            "lateral_tolerance_m": 0.0003,
            "axial_tolerance_m": 0.00065,
            "basis": "Official STEP mouth outer surface and DXF centreline. Interior shell primitive approximation; tongue omitted from collision to preserve entry.",
        }
        depth = hi[0] - lo[0]
        xc = (hi[0] + lo[0]) / 2
        for sign in [-1, 1]:
            box(
                key + " shell side",
                [xc, yc + sign * (0.00447 - 0.000125), zc],
                [depth, 0.00025, 0.00321],
            )
            box(
                key + " shell roof/floor",
                [xc, yc, zc + sign * (0.001605 - 0.000125)],
                [depth, 0.00844, 0.00025],
            )
        box(key + " back stop", [lo[0] + 0.00015, yc, zc], [0.00030, 0.00894, 0.00321])
    for i, y in [(26, 20.320), (27, 26.543), (28, 32.766)]:
        center = [0.031414, (y - 28) / 1000, 0.0013]
        box("SW base", center, [0.0029, 0.0048, 0.001])
        box("SW actuator", [center[0], center[1], 0.00255], [0.0017, 0.0032, 0.0004])
    interfaces["mr"] = {
        "position_m": [0.031414, -0.00768, 0.00255],
        "size_m": [0.0017, 0.0032, 0.0004],
        "normal_local": [0, 0, 1],
        "basis": "SW1 XY from exact DXF; top height .00275m from STEP. Fixed contact proxy, no tactile travel/spring model",
    }
    interfaces["leds"] = [
        {
            "id": "pwr",
            "position_m": [-0.005309958, 0.026886, 0.0014],
            "colour": [0.9, 0.035, 0.015, 1],
        },
        {
            "id": "sys",
            "position_m": [-0.000716958, 0.026886, 0.0014],
            "colour": [0.08, 0.9, 0.13, 1],
        },
    ]
    plugs = {}
    collision = {
        "board": {
            "primitives": board,
            "approximation": "Independent boxes; all socket entry paths open. Small passives omitted from collision. Mounting bores square. Optional WiFi/card parts omitted.",
        }
    }
    physics = {
        "board": {
            "mass_kg": 0.055,
            "center_of_mass_m": [-0.010, 0.001, 0.0008],
            "inertia_kg_m2": [1.8e-5, 3.8e-5, 5.2e-5],
            "friction": {"static": 0.6, "dynamic": 0.45, "restitution": 0},
            "basis": "Engineering estimates for bare 85x56mm board incl connectors; not weighed or CAD-density inferred. Principal-axis approximation in board frame.",
        }
    }
    for key in ["power", "usb"]:
        parts = []
        box(
            "Molded grip",
            [0.012, 0, 0],
            [0.020, 0.0115, 0.0065],
            parts,
            "Original proxy grip dimensions matching generated prop",
        )
        box("Strain relief", [0.025, 0, 0], [0.007, 0.006, 0.0048], parts, "Original prop")
        # Solid slender tip is a deliberate convex proxy; the socket tongue
        # does not collide. Do not claim USB spring-contact mechanics.
        box(
            "Mating shell centre",
            [-0.0015, 0, 0],
            [0.007, 0.00568, 0.00260],
            parts,
            "USB-C rounded shell proxy; solid centre and semicircular ends, internal tongue omitted",
        )
        for sign in [-1, 1]:
            parts.append(
                {
                    "name": "Mating shell rounded end",
                    "shape": "cylinder",
                    "position_m": [-0.0015, sign * 0.00284, 0],
                    "quaternion_wxyz": [1, 0, 0, 0],
                    "radius_m": 0.00130,
                    "length_m": 0.007,
                    "basis": "X-axis cylinder combined with centre box to retain exact 8.28x2.60mm rounded envelope",
                }
            )
        collision[key + "_plug"] = {"primitives": parts}
        physics[key + "_plug"] = {
            "mass_kg": 0.009,
            "center_of_mass_m": [0.010, 0, 0],
            "inertia_kg_m2": [1.5e-7, 6.5e-7, 7.0e-7],
            "friction": {"static": 0.7, "dynamic": 0.55, "restitution": 0},
            "basis": "Estimated 9g molded cable end; no cable mass/tension included",
        }
        plugs[key] = {
            "mating_tip_m": [-0.005, 0, 0],
            "insertion_axis_local": [-1, 0, 0],
            "up_axis_local": [0, 0, 1],
            "grip_center_m": [0.012, 0, 0],
            "grip_width_m": 0.0115,
            "closing_axis_local": [0, 1, 0],
            "probe_pad_size_m": [0.010, 0.002, 0.006],
            "rest_quaternion_wxyz": [1, 0, 0, 0],
            "cable_anchor_m": [0.0285, 0, 0],
        }
    contract = {
        "schema_version": 1,
        "asset": "LubanCat-4",
        "hardware_revision": "EBF410116V1R2_20251107 reference; see documented inherited CAD/silk discrepancies",
        "coordinate_system": {
            "unit": "m",
            "up": "+Z",
            "x": "+X along 85mm length toward USB-C edge",
            "y": "+Y along 56mm width toward camera edge",
            "origin": "PCB plane centre; PCB spans Z -0.0008..+0.0008m",
            "quaternion": "wxyz",
        },
        "geometry": {
            "pcb_size_m": [0.085, 0.056, 0.0016],
            "step_mm_to_board_m": xf.tolist(),
            "holes_m": [[x, y, 0] for x, y in holes],
        },
        "artifacts": {
            "board_visual": "board.glb",
            "power_plug_visual": "power_plug.glb",
            "usb_plug_visual": "usb_plug.glb",
            "source_blend": "lubancat4.blend",
            "collision_file": "collision.json",
        },
        "export": {
            "format": "GLB embedded buffers and images",
            "blender_version": "5.3.0",
            "export_yup": False,
            "runtime_visual_transform": {"position_m": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]},
            "note": "Numeric Z-up retained deliberately; consumer must use contract transform rather than assume conventional glTF Y-up",
        },
        "physics": physics,
        "collision": collision,
        "interfaces": interfaces,
        "plugs": plugs,
        "grasp_regions": [
            {
                "name": "free_edges_near_com",
                "center_m": [-0.020, 0, 0],
                "closing_axis_local": [0, 1, 0],
                "approach_axis_local": [0, 0, 1],
                "grip_width_m": 0.056,
                "probe_pad_size_m": [0.003, 0.002, 0.0014],
                "size_m": [0.003, 0.056, 0.0016],
                "basis": "Clear PCB edges checked against official STEP; 3x2x1.4mm local physical pads lifted 24.937mm and released. UR gripper access not yet validated",
            }
        ],
        "limitations": [
            "Official archive STEP is a 2023 mechanical template reused under V1R2; exact per-component V1R2 fidelity unverified",
            "Supplied bottom DXF literally labels V1R1/20241026; preserved provenance, not relabelled as verified V1R2",
            "Small package heights/materials approximated from drawings and reference photographs; no calibrated photo textures",
            "Mass, COM, inertia and friction estimated; no measured electrical, insertion-retention or flexible cable model",
            "CAD-derived asset redistribution license unresolved; local review only until rights clarified",
        ],
        "validation": {
            "visual": "pending review; regeneration requires fresh evidence matching the new artifact hashes",
            "contact": "pending actual physics actions; see validation/README.md for validation commands",
            "expert": "not executed; no expert policy or automatic collection",
        },
    }
    (a.output / "asset_contract.json").write_text(json.dumps(contract, indent=2))
    (a.output / "collision.json").write_text(json.dumps(collision, indent=2))
    print("contract written", len(board), "board collision primitives")


if __name__ == "__main__":
    main()
