#!/usr/bin/env python3
"""Build white RGBA silk masks and geometry evidence from the official LubanCat-4 DXFs.

Inputs are kept outside version control. This does not grant redistribution rights.
Example using the local optional ezdxf installation, without changing project deps::

    PYTHONPATH=.agents/references/lubancat4/python-deps .venv/bin/python \
        scripts/prepare_lubancat4_textures.py

Install ezdxf==1.4.5, matplotlib and Pillow in an isolated environment if needed.
The DXFs declare unitless coordinates; millimetres are established by the official
85 x 56 mm dimension drawing. Both sides retain the source XY coordinates. No
bottom-face mirror is applied. Text uses ezdxf's available font substitution for
DXF style STANDARD/font txt; the font is not a recovered manufacturer's artwork.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import tempfile
import zipfile
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
ARCHIVE_SHA256 = "bb6a686954c02bfec711f0ddada7e73e8881f079f4000f668485b5b007460c13"
DXF_SHA256 = {
    "TOP": "9b310727df6d6bd1775b8d8dc1ab9d1ba6bcb88eaa9e444350dff1fa87ee7e5b",
    "BOT": "00af448e5e590da168fa8cd23deb464ea90b1e17074e0cc6e5622271ca00f948",
}
WIDTH_MM, HEIGHT_MM = 85.0, 56.0
REVISION_CAUTION = (
    "Archive folder names V1R2_20251107, but its independent BOT DXF contains "
    "EBF410116V1R1 and 20241026. Exact V1R2 silk fidelity is unverified. The larger "
    "archive's V1R2 TOP and BOT files are byte-identical and are not used here."
)


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def rounded(values):
    return [round(float(x), 9) for x in values]


def entity_bounds(entity):
    from ezdxf import bbox

    box = bbox.extents([entity], fast=False)
    if not box.has_data:
        return None
    return {"min_mm": rounded(box.extmin), "max_mm": rounded(box.extmax)}


def polyline_vertices(entity):
    """Retain CAD bulges; straight vertex chords do not describe the rounded board."""
    if entity.dxftype() == "POLYLINE":
        return [
            {"xy_mm": rounded(tuple(v.dxf.location)[:2]), "bulge": float(v.dxf.bulge)}
            for v in entity.vertices
        ]
    if entity.dxftype() == "LWPOLYLINE":
        return [{"xy_mm": rounded(v[:2]), "bulge": float(v[4])} for v in entity.get_points("xyseb")]
    return []


def extract_features(document, side):
    from ezdxf import bbox

    modelspace = document.modelspace()
    outlines, texts, holes, package_graphics, component_boxes = [], [], [], [], []
    for e in modelspace:
        kind, layer = e.dxftype(), e.dxf.layer
        if layer == "BG_OUTLINE":
            outlines.append(
                {
                    "handle": e.dxf.handle,
                    "bounds": entity_bounds(e),
                    "closed": bool(e.is_closed),
                    "vertices": polyline_vertices(e),
                }
            )
        if kind in {"TEXT", "MTEXT"}:
            item = {
                "handle": e.dxf.handle,
                "layer": layer,
                "text": e.dxf.text if kind == "TEXT" else e.plain_text(),
                "insert_mm": rounded(e.dxf.insert),
                "rotation_deg": float(e.dxf.get("rotation", 0)),
                "height_mm": float(e.dxf.height if kind == "TEXT" else e.dxf.char_height),
                "bounds": entity_bounds(e),
            }
            if kind == "TEXT":
                item["width_factor"] = float(e.dxf.width)
                item["generation_flags"] = int(e.dxf.text_generation_flag)
                item["halign"] = int(e.dxf.halign)
                item["valign"] = int(e.dxf.valign)
                if e.dxf.hasattr("align_point"):
                    item["align_point_mm"] = rounded(e.dxf.align_point)
            texts.append(item)
        if kind == "CIRCLE" and layer.startswith("PIN_") and abs(e.dxf.radius - 1.3) < 0.002:
            holes.append(
                {
                    "handle": e.dxf.handle,
                    "center_mm": rounded(e.dxf.center),
                    "radius_mm": round(float(e.dxf.radius), 9),
                    "interpretation": "mounting hole; nominal diameter 2.6 mm",
                }
            )
        if layer.startswith("PG_SILKSCREEN_") and kind in {
            "POLYLINE",
            "LWPOLYLINE",
            "CIRCLE",
            "LINE",
            "ARC",
        }:
            bounds = entity_bounds(e)
            if bounds is None:
                continue
            extent = [bounds["max_mm"][i] - bounds["min_mm"][i] for i in range(2)]
            record = {
                "handle": e.dxf.handle,
                "type": kind,
                "bounds": bounds,
                "extent_xy_mm": rounded(extent),
                "center_xy_mm": rounded(
                    [(bounds["min_mm"][i] + bounds["max_mm"][i]) / 2 for i in range(2)]
                ),
            }
            if kind in {"POLYLINE", "LWPOLYLINE"}:
                record["closed"] = bool(e.is_closed)
                record["vertices"] = polyline_vertices(e)
            package_graphics.append(record)
            if min(extent) >= 2.0:
                component_boxes.append(
                    {
                        "handle": e.dxf.handle,
                        "bounds": bounds,
                        "center_mm": rounded(
                            [(bounds["min_mm"][i] + bounds["max_mm"][i]) * 0.5 for i in range(3)]
                        ),
                        "note": "Individual package drawing primitive; not a guaranteed complete component envelope.",
                    }
                )
    reference_texts = [
        t
        for t in texts
        if re.fullmatch(r"(?:R|C|U|L|D|Q|Y|J|SW|P|FB|F)\d+", t["text"])
        and t["layer"].startswith("RD_")
    ]
    for graphic in package_graphics:
        x, y = graphic["center_xy_mm"]
        nearest = sorted(
            reference_texts, key=lambda t: math.hypot(t["insert_mm"][0] - x, t["insert_mm"][1] - y)
        )[:3]
        graphic["nearest_reference_candidates"] = [
            {
                "reference": t["text"],
                "text_handle": t["handle"],
                "distance_mm": round(math.hypot(t["insert_mm"][0] - x, t["insert_mm"][1] - y), 9),
                "insert_xy_mm": t["insert_mm"][:2],
            }
            for t in nearest
        ]
        graphic["nearest_reference"] = nearest[0]["text"] if nearest else None
        graphic["reference_match_caution"] = (
            "Nearest 2D reference-text insertion to primitive bounds center; heuristic alignment evidence only. This does not prove component identity, installed population, or physical body dimensions."
        )
    small_package_graphics = [g for g in package_graphics if max(g["extent_xy_mm"]) < 2.0]
    controls = {}
    grouped_components = []
    if side == "TOP":
        for reference, handles in [
            ("J1", ["1A7C", "1A81", "1A86", "1A8B"]),
            ("J3", ["25D3", "25D8", "25DD", "25E2", "25E7", "25EC", "25F1", "25F6"]),
            ("J12", ["24E3", "24EA", "24EF", "24F4", "24F9"]),
            ("J2", ["1D4A"]),
            ("J4", ["1AAB", "1ABA", "1AC9", "1AFB"]),
            ("J5", ["2272", "2277", "227C", "2281"]),
            ("J9", ["50"]),
            ("J17", ["26EE"]),
            ("P1", ["1E22"]),
            ("U9", ["3176", "317C"]),
            ("U10", ["49BD", "49C2", "49C7", "49CC"]),
            ("U11", ["4AB3", "4AB8", "4ABD", "4AC2"]),
            ("U12", ["2AF0"]),
            ("U13", ["2830"]),
            ("SW1", ["1EBB", "1EC2"]),
            ("SW2", ["1E92", "1E99"]),
            ("SW3", ["1E69", "1E70"]),
        ]:
            box = bbox.extents([document.entitydb[h] for h in handles])
            grouped_components.append(
                {
                    "reference": reference,
                    "source_handles": handles,
                    "bounds": {"min_mm": rounded(box.extmin), "max_mm": rounded(box.extmax)},
                    "center_mm": rounded((box.extmin + box.extmax) / 2),
                    "note": "Union of reviewed package-graphic primitives; drawing stroke width is included, and gaps may remain. Not a physical collision envelope.",
                }
            )
        for name, reference, handles in [
            ("maskrom", "SW1", ["1EBB", "1EC2"]),
            ("recovery", "SW2", ["1E92", "1E99"]),
            ("on_off", "SW3", ["1E69", "1E70"]),
        ]:
            box = bbox.extents([document.entitydb[h] for h in handles])
            controls[name] = {
                "reference": reference,
                "source_handles": handles,
                "package_center_xy_mm": rounded(
                    [(box.extmin.x + box.extmax.x) / 2, (box.extmin.y + box.extmax.y) / 2]
                ),
                "package_bounds": {"min_mm": rounded(box.extmin), "max_mm": rounded(box.extmax)},
                "z_mm": None,
                "confidence": "XY symmetry center of official package graphics; press face height and normal require STEP or measurement.",
            }
        for name, handle in [("power_usb_c", "1A86"), ("otg_usb_c", "25E7")]:
            box = bbox.extents([document.entitydb[handle]])
            controls[name] = {
                "source_handles": [handle],
                "mouth_graphic_center_xy_mm": rounded(
                    [(box.extmin.x + box.extmax.x) / 2, (box.extmin.y + box.extmax.y) / 2]
                ),
                "mouth_graphic_bounds": {
                    "min_mm": rounded(box.extmin),
                    "max_mm": rounded(box.extmax),
                },
                "outward_axis_xy": [1, 0],
                "z_mm": None,
                "confidence": "Centerline of rightmost shell end in package silkscreen; a 2D alignment reference, not a measured physical socket pose.",
            }
    return {
        "declared_dxf_units": int(document.units),
        "coordinate_units": "mm, interpreted from official dimension drawing",
        "entity_counts_by_layer": dict(sorted(Counter(e.dxf.layer for e in modelspace).items())),
        "outlines": outlines,
        "mounting_holes": sorted(holes, key=lambda h: h["center_mm"][:2]),
        "texts": texts,
        "main_component_boxes": grouped_components,
        "individual_package_primitive_boxes": component_boxes,
        "package_graphics": package_graphics,
        "small_package_graphics": small_package_graphics,
        "package_graphic_policy": "All PG geometry is retained, regardless of size or closure. Many real small-package drawings are open multi-segment polylines.",
        "interaction_features": controls,
        "font_styles": [s.dxf.all_existing_dxf_attribs() for s in document.styles],
    }


def render_silk(document, side, output: Path, size: int):
    import matplotlib

    matplotlib.use("Agg")
    from ezdxf.addons.drawing import Frontend, RenderContext, config
    from ezdxf.addons.drawing.matplotlib import MatplotlibBackend
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from PIL import Image

    suffix = "TOP" if side == "TOP" else "BOTTOM"
    layers = {f"{prefix}_SILKSCREEN_{suffix}" for prefix in ["BG", "PG"]}
    entities = [e for e in document.modelspace() if e.dxf.layer in layers]
    figure = Figure(figsize=(size / 128, size / 128), dpi=128)
    FigureCanvasAgg(figure)
    axes = figure.add_axes([0, 0, 1, 1])
    axes.set_axis_off()
    backend = MatplotlibBackend(axes, adjust_figure=False)
    options = config.Configuration(
        color_policy=config.ColorPolicy.WHITE,
        background_policy=config.BackgroundPolicy.OFF,
        max_flattening_distance=0.005,
    )
    frontend = Frontend(RenderContext(document), backend, config=options)
    frontend.draw_entities(entities)
    backend.finalize()
    # Square storage is intentional: inverse physical board aspect is in UV mapping.
    # Pixel row zero is high y; UV v=0 samples the bottom of the saved image.
    axes.set_aspect("auto")
    axes.set_xlim(0, WIDTH_MM)
    axes.set_ylim(0, HEIGHT_MM)
    axes.set_position([0, 0, 1, 1])
    axes.patch.set_alpha(0)
    figure.patch.set_alpha(0)
    figure.savefig(output, dpi=128, transparent=True, pad_inches=0)
    image = Image.open(output).convert("RGBA")
    if image.size != (size, size):
        raise RuntimeError(f"Unexpected raster size: {image.size}")
    alpha = image.getchannel("A")
    # White RGB under zero alpha avoids black fringes during texture filtering.
    white = Image.new("RGBA", image.size, (255, 255, 255, 0))
    white.putalpha(alpha)
    white.save(output, optimize=True)
    histogram = alpha.histogram()
    if not histogram[0] or sum(histogram[1:]) == 0:
        raise RuntimeError("Expected both transparent background and nonempty silk")
    return {
        "file": output.name,
        "sha256": sha256(output.read_bytes()),
        "size_px": [size, size],
        "mode": "RGBA",
        "foreground_rgb": [255, 255, 255],
        "nonzero_alpha_pixels": sum(histogram[1:]),
        "alpha_bbox_pixels": list(alpha.getbbox()),
        "layers": sorted(layers),
        "rendered_entity_count": len(entities),
        "excluded": ["RD reference-designator layers", "PIN layers", "BG_OUTLINE"],
        "layer_caution": "BG and PG are the source drawing's board/package silk layers. RD is an assembly reference-designator overlay and is excluded from the visual texture.",
    }


def render_pin_mask(document, side, output: Path, size: int):
    """Rasterize source PIN footprints; never invent a drill map from a circle."""
    from ezdxf.path import make_path
    from PIL import Image, ImageDraw

    suffix = "TOP" if side == "TOP" else "BOTTOM"
    layer = f"PIN_{suffix}"
    entities = [e for e in document.modelspace() if e.dxf.layer == layer]
    supersample = 2
    pixels = size * supersample
    alpha = Image.new("L", (pixels, pixels), 0)
    draw = ImageDraw.Draw(alpha)

    def point(x, y):
        return (x / WIDTH_MM * pixels, (1 - y / HEIGHT_MM) * pixels)

    counts = Counter()
    holes = []
    primitives = []
    for entity in entities:
        kind = entity.dxftype()
        item = {"handle": entity.dxf.handle, "type": kind, "bounds": entity_bounds(entity)}
        if kind == "CIRCLE":
            x, y, _ = entity.dxf.center
            radius = float(entity.dxf.radius)
            item.update({"center_mm": rounded(entity.dxf.center), "radius_mm": radius})
            box = [point(x - radius, y + radius), point(x + radius, y - radius)]
            if abs(radius - 1.3) < 0.002:
                holes.append((x, y, radius))
                counts["mounting_holes_excluded"] += 1
                item["mask_policy"] = "excluded mounting hole"
            elif radius >= 1.0:
                # These circles overlap mechanical connector legs. Their copper
                # status is not supplied by this mechanical DXF.
                counts["large_mechanical_circles_excluded"] += 1
                item["mask_policy"] = "excluded unresolved mechanical/hole circle"
            elif radius <= 0.2:
                draw.ellipse(box, fill=255)
                counts["small_circular_pads_filled"] += 1
                item["mask_policy"] = "small circular pad filled"
            else:
                # The drawing gives an outer contour but no inner drill radius.
                # Render only that contour and keep the center transparent.
                draw.ellipse(box, outline=255, width=supersample)
                counts["larger_circle_boundaries_only"] += 1
                item["mask_policy"] = "source boundary only; transparent unresolved interior"
        elif kind in {"POLYLINE", "LWPOLYLINE"}:
            item["closed"] = bool(entity.is_closed)
            item["vertices"] = polyline_vertices(entity)
            points = [point(v.x, v.y) for v in make_path(entity).flattening(distance=0.005)]
            if entity.is_closed and len(points) >= 3:
                draw.polygon(points, fill=255)
                counts["closed_pad_polygons_filled"] += 1
                item["mask_policy"] = "closed source polygon filled"
            elif len(points) >= 2:
                draw.line(points, fill=255, width=supersample)
                counts["open_pad_boundaries_only"] += 1
                item["mask_policy"] = "open source boundary only"
        else:
            counts["unsupported_pin_primitives_excluded"] += 1
            item["mask_policy"] = "unsupported source primitive excluded"
        primitives.append(item)
    # Explicitly clear the full measured mounting hole, including any overlapping
    # graphics. The parent geometry exporter also opens these bores in the mesh.
    for x, y, radius in holes:
        draw.ellipse([point(x - radius, y + radius), point(x + radius, y - radius)], fill=0)
    alpha = alpha.resize((size, size), Image.Resampling.LANCZOS)
    image = Image.new("RGBA", (size, size), (255, 255, 255, 0))
    image.putalpha(alpha)
    image.save(output, optimize=True)
    histogram = alpha.histogram()
    return {
        "file": output.name,
        "sha256": sha256(output.read_bytes()),
        "size_px": [size, size],
        "mode": "RGBA",
        "foreground_rgb": [255, 255, 255],
        "nonzero_alpha_pixels": sum(histogram[1:]),
        "layers": [layer],
        "source_entity_count": len(entities),
        "policy_counts": dict(counts),
        "coordinate_mapping": "same u=x/85; v=y/56 mapping as silk masks; no extra bottom mirror",
        "caution": "Mechanical PIN-layer display mask, not copper Gerber or drill artwork. Small circles <=0.2 mm radius and closed polygons filled; larger circles <1 mm retain only the source boundary (one pixel), >=1 mm mechanical circles excluded. Hole interiors remain transparent without inventing their inner diameters. Unpopulated pads are possible.",
    }, primitives


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--archive", type=Path, default=REPO / ".agents/references/lubancat4/board_v1r2.zip"
    )
    parser.add_argument(
        "--output-dir", type=Path, default=REPO / ".agents/references/lubancat4/processed"
    )
    parser.add_argument("--size", type=int, default=4096)
    args = parser.parse_args()
    if not (256 <= args.size <= 16384):
        parser.error("--size must be between 256 and 16384")
    if not args.archive.is_file():
        parser.error(
            f"Missing local official archive: {args.archive}; see fixture/lubancat4/sources.json"
        )
    if sha256(args.archive.read_bytes()) != ARCHIVE_SHA256:
        parser.error(
            "Input archive hash differs from the reviewed source; do not silently substitute another revision"
        )
    try:
        import ezdxf
        import matplotlib
        import PIL
    except ImportError as exc:
        parser.error(f"Missing optional texture tool: {exc}; see script docstring for setup")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    result = {
        "schema_version": 1,
        "asset": "LubanCat-4",
        "target_revision": "EBF410116V1R2_20251107",
        "source_archive_sha256": ARCHIVE_SHA256,
        "revision_caution": REVISION_CAUTION,
        "redistribution_license": "Unresolved. No explicit CAD/derived-artwork redistribution permission established.",
        "coordinates": {
            "source": "Official DXF XY in mm, board-frame lower-left origin",
            "board_nominal_mm": [WIDTH_MM, HEIGHT_MM],
            "uv": "u=x/85; v=y/56",
            "pixel": "column=u*size; row=(1-v)*size",
            "bottom_transform": "identity; source coordinates retained without mirror or rotation",
            "bottom_readability": "TEXT generation flags retained by the DXF renderer. Validate from the physical underside before final UV assignment.",
            "frame_conversion": "For a centered board, subtract (42.5, 28) mm then multiply by 0.001 to metres; no Z datum is inferred here.",
        },
        "generator": {
            "script": "scripts/prepare_lubancat4_textures.py",
            "ezdxf": ezdxf.__version__,
            "matplotlib": matplotlib.__version__,
            "Pillow": PIL.__version__,
            "font_caution": "DXF STANDARD/txt style uses ezdxf font fallback; exact manufacturer typeface has not been recovered.",
        },
        "sides": {},
        "textures": {},
        "pin_masks": {},
    }
    with zipfile.ZipFile(args.archive) as archive, tempfile.TemporaryDirectory() as scratch:
        for side, filename in [("TOP", "top_silk.png"), ("BOT", "bottom_silk.png")]:
            name = f"LubanCat4_DXF_{side}.dxf"
            members = [
                m
                for m in archive.namelist()
                if m.replace("\\", "/").endswith("/" + name) or m == name
            ]
            if len(members) != 1:
                raise RuntimeError(f"Expected exactly one {name}: found {members}")
            data = archive.read(members[0])
            if sha256(data) != DXF_SHA256[side]:
                raise RuntimeError(f"Unexpected {side} DXF hash")
            local = Path(scratch) / name
            local.write_bytes(data)
            document = ezdxf.readfile(local)
            result["sides"][side] = extract_features(document, side)
            result["sides"][side]["source"] = {"archive_member": members[0], "sha256": sha256(data)}
            result["textures"][side] = render_silk(
                document, side, args.output_dir / filename, args.size
            )
            pin_filename = "top_pin.png" if side == "TOP" else "bottom_pin.png"
            result["pin_masks"][side], result["sides"][side]["pin_primitives"] = render_pin_mask(
                document, side, args.output_dir / pin_filename, args.size
            )
    output = args.output_dir / "dxf_features.json"
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                "output": str(output),
                "textures": result["textures"],
                "pin_masks": result["pin_masks"],
                "interaction_features": result["sides"]["TOP"]["interaction_features"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
