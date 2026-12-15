"""Build a self-contained inspection page from recorded GLBs, report and PNG fallback frames.

Run render_glass_line.py --models --stills first. All bytes on the page come
from the recorded local run, the PASCAL license and Trimesh's offline viewer.
"""

from __future__ import annotations

import argparse
import base64
import json
import zipfile
from html import escape
from importlib import resources
from pathlib import Path

from sci_sim.config import bundled_asset_root


def viewer_library():
    # Trimesh's offline Three.js distribution includes GLTFLoader and
    # TrackballControls in the same file as a separate example application.
    archive = resources.files("trimesh").joinpath("resources", "templates", "viewer.zip")
    with archive.open("rb") as stream, zipfile.ZipFile(stream) as z:
        page = z.read("viewer.html.template").decode("utf-8")
    head, sep, _ = page.partition("var camera,controls,scene,renderer,tracklight;")
    if not sep or "THREE.GLTFLoader=" not in head or "THREE.TrackballControls=" not in head:
        raise RuntimeError(
            "Unsupported Trimesh viewer layout. GLB files are still viewable individually."
        )
    script = head.split("<script>", 1)[1]
    if "</script>" in script:
        raise RuntimeError("Unexpected offline viewer structure")
    return script


def transfer_review(folder, report):
    """Pair each substep load series with its exact clip in the rendered movie."""
    import csv
    import math
    from itertools import chain

    data = folder / "edges.csv"
    movie = folder / "full_chain.json"
    if not (data.exists() and movie.exists() and (folder / "full_chain.mp4").exists()):
        return None
    index = json.loads(movie.read_text())
    steps = list(chain.from_iterable(shot["control_steps"] for shot in index["shots"]))
    if (
        len(steps) != index["frames"]
        or sorted(steps) != steps
        or steps[0] != 0
        or steps[-1] != sum(s["steps"] for s in report["stages"])
    ):
        raise ValueError("Video does not cover this run")
    labels = {
        "load_carrier": "原片盘 → 清洗篮",
        "retrieve_carrier": "清洗篮 → 共用盘",
        "load_dryer": "共用盘 → 烘箱",
        "unload_dryer": "烘箱 → 共用盘",
        "handover": "共用盘 → 交接座",
        "load_substrate": "交接座 → 旋涂仪",
        "transfer_to_plate": "旋涂仪 → 热台",
        "retrieve_substrate": "热台 → 成品盘",
    }
    clips = []
    with data.open(newline="") as f:
        records = csv.DictReader(f)
        for stage in report["stages"]:
            hz, pace = stage["physics_hz"], stage["control_hz"]
            ratio = hz // pace
            for op, grip in stage["handling"]["grips"].items():
                start = stage["initial_control_step"] + grip["first_step"]
                stop = stage["initial_control_step"] + grip["last_step"]
                left, right = [], []
                for i in range(start, stop + 1):
                    for j in range(1, ratio + 1):
                        row = next(records, None)
                        if not row or (
                            int(row["control_step"]),
                            int(row["substep"]),
                            row["operation"],
                        ) != (i, j, op):
                            raise ValueError(f"Missing or misaligned force sample at {op} {i}/{j}")
                        left.append(float(row["negative_x_edge_N"]))
                        right.append(float(row["positive_x_edge_N"]))
                weakest = min(min(left), min(right))
                if (
                    not math.isclose(weakest, grip["min_edge_force_n"])
                    or weakest <= 0.02
                    or len(left) != grip["two_edge_substeps"]
                    or not all(math.isfinite(x) for x in left + right)
                ):
                    raise ValueError(f"Grip evidence does not match the report for {op}")
                # The adjacent steps frame approach/release. The recorded grip is inclusive.
                first, last = steps.index(start), steps.index(stop)
                clips.append(
                    {
                        "label": labels[op],
                        "start": start,
                        "stop": stop,
                        "hz": hz,
                        "pace": pace,
                        "first": first,
                        "last": last,
                        "left": left,
                        "right": right,
                    }
                )
        if next(records, None) or len(clips) != len(labels):
            raise ValueError("Unexpected transfer list")
    review = {"fps": index["fps"], "clips": clips, "steps": steps}
    closeups = folder / "grip_closeups.json"
    if closeups.exists() and (folder / "grip_closeups.mp4").exists():
        index = json.loads(closeups.read_text())
        refs = []
        windows = []
        for clip, shot in zip(clips, index["shots"], strict=True):
            frames = shot["control_steps"]
            if (
                index["fps"] != clip["pace"]
                or frames != list(range(frames[0], frames[-1] + 1))
                or frames[0] > clip["start"]
                or frames[-1] < clip["stop"]
                or shot["first_frame"] != len(refs)
            ):
                raise ValueError("Close-up does not show all carried steps in real time")
            a = len(refs)
            refs.extend(frames)
            windows.append(
                {
                    "first": a + frames.index(clip["start"]),
                    "last": a + frames.index(clip["stop"]),
                    "inFrame": a,
                    "outFrame": len(refs) - 1,
                }
            )
        if len(refs) != index["frames"] or sorted(refs) != refs:
            raise ValueError("Invalid close-up timeline")
        review["detail"] = {"fps": index["fps"], "steps": refs, "windows": windows}
    return review


def make_page(folder: Path, report: dict):
    if not report["success"] or not report["connected"]:
        raise ValueError("This page is for completed, continuous runs")

    def read(key):
        return base64.b64encode((folder / key).read_bytes()).decode("ascii")

    wash, coat = report["stages"]
    first = wash["handling"]["grips"]["load_carrier"]["first_step"]

    def snapshot(key, step):
        return {"model": read(key + ".glb"), "fallback": read(key + ".png"), "step": step}

    payload = {
        "slot": report["stock_slot"],
        "review": transfer_review(folder, report),
        "steps": wash["steps"] + coat["steps"],
        "error": round(coat["output_xy_error_mm"], 3),
        "snapshots": [
            snapshot("stock", 0),
            snapshot("lift", first + 8),
            snapshot("finished", wash["steps"] + coat["steps"]),
        ],
    }
    template = Path(__file__).with_name("substrate_view.html").read_text(encoding="utf-8")
    license_text = (bundled_asset_root() / "labware/pascal/LICENSE").read_text()
    # The same MIT terms apply to the two different sets of authors.
    license_text = license_text.replace(
        "Copyright (c) 2020 rishi",
        "PASCAL finger: Copyright (c) 2020 rishi\nThree.js: Copyright 2010-2022 Three.js Authors",
    )
    output = template.replace("{{LICENSE}}", escape(license_text))
    output = output.replace("{{THREE}}", viewer_library())
    output = output.replace(
        "{{DATA}}", json.dumps(payload, separators=(",", ":")).replace("<", "\\u003c")
    )
    (folder / "inspect.html").write_text(output, encoding="utf-8")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    args = p.parse_args()
    make_page(args.folder, json.loads((args.folder / "report.json").read_text()))
