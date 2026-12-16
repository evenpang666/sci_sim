"""Convert the user-supplied official STEP into an editable Blender mesh cache.

Build dependency only: cadquery-ocp (tested 8.0.1.1.0) and matching vtk.
No official source is downloaded or redistributed by this script.
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import json
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--step", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--deflection-mm", type=float, default=0.04)
    args = p.parse_args()
    expected = "8f14c9132006c7136013e8ffd373dd4a31ad18f30ddf61867e4e0b7a09e347fc"
    if hashlib.sha256(args.step.read_bytes()).hexdigest() != expected:
        p.error(
            "STEP differs from the reviewed official source; audit its revision before rebuilding"
        )
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    if int(reader.ReadFile(str(args.step))) != 1 or not reader.Transfer(doc):
        raise RuntimeError("STEP import failed")
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    parts = []

    def name(label):
        attr = TDataStd_Name()
        return (
            attr.Get().ToExtString()
            if label.FindAttribute(TDataStd_Name.GetID_s(), attr)
            else "Unnamed"
        )

    def color(shape, label=None):
        c = Quantity_Color()
        for target in (shape, label):
            if target is None:
                continue
            for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
                try:
                    if ct.GetColor(target, kind, c):
                        return [c.Red(), c.Green(), c.Blue()]
                except TypeError:
                    pass
        return None

    def walk(label, parent_location=None, path=""):
        if parent_location is None:
            parent_location = TopLoc_Location()
        referred = TDF_Label()
        if st.GetReferredShape_s(label, referred):
            location = parent_location.Multiplied(st.GetLocation_s(label))
            return walk(referred, location, path + "/" + name(label))
        children = TDF_LabelSequence()
        st.GetComponents_s(label, children)
        if children.Length():
            for i in range(1, children.Length() + 1):
                walk(children.Value(i), parent_location, path + "/" + name(label))
            return
        shape = st.GetShape_s(label)
        if shape.IsNull():
            return
        BRepMesh_IncrementalMesh(shape, args.deflection_mm, False, 0.22, True)
        default = color(shape, label) or [0.35, 0.35, 0.35]
        verts, tris, colors = [], [], []
        ex = TopExp_Explorer(shape, TopAbs_FACE)
        while ex.More():
            face = TopoDS.Face(ex.Current())
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is not None:
                transform = parent_location.Multiplied(loc).Transformation()
                offset = len(verts)
                for i in range(1, tri.NbNodes() + 1):
                    v = tri.Node(i).Transformed(transform)
                    verts.append([v.X(), v.Y(), v.Z()])
                rgb = color(face) or default
                for i in range(1, tri.NbTriangles() + 1):
                    a, b, c = tri.Triangle(i).Get()
                    if face.Orientation() == TopAbs_REVERSED:
                        b, c = c, b
                    tris.append([offset + a - 1, offset + b - 1, offset + c - 1])
                    colors.append(rgb)
            ex.Next()
        if verts:
            item = {
                "name": name(label),
                "path": path,
                "vertices_mm": verts,
                "triangles": tris,
                "colors": colors,
            }
            parts.append(item)
            print(f"{len(parts):03d} {item['name']} {len(tris)} triangles", flush=True)

    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i))
    data = {
        "source_sha256": hashlib.sha256(args.step.read_bytes()).hexdigest(),
        "source_file": args.step.name,
        "deflection_mm": args.deflection_mm,
        "coordinate_system": "Unmodified official STEP millimetres; Blender build explicitly aligns to DXF",
        "parts": parts,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(args.output, "wt", encoding="utf8") as out:
        json.dump(data, out, ensure_ascii=False)
    print("TOTAL", len(parts), sum(len(item["triangles"]) for item in parts), flush=True)


if __name__ == "__main__":
    main()
