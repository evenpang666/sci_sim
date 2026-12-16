"""Render measured control steps of a completed or interrupted obstacle trial.

Only use trusted local --stride 1 runs. Step numbers refer to the continuous
20 Hz control clock across both benches. A video contains one frame per step.
"""

import argparse
import json
import pickle
from pathlib import Path

import imageio.v2 as iio
import numpy as np
from check_film_obstacles import check
from render_glass_line import Replay

VIEWS = {
    "feed": ([-1.253, -0.345, 1.105], [-0.905, -0.229, 0.965], 0.933),
    "panel": ([-1.085, -0.522, 1.05], [-1.417, -0.346, 0.870], 0.739),
    "bottle": ([-1.062, -0.702, 0.950], [-1.486, -0.408, 0.840], 0.543),
    "finger": ([-1.169, -0.187, 1.03], [-0.897, -0.238, 1.033], 0.635),
    "door": ([-0.076, -0.475, 1.194], [-0.368, -0.178, 0.926], 0.826),
    "dose": ([0.027, -0.753, 1.086], [0.201, -0.285, 0.904], 0.657),
    "wet": ([0.916, -0.179, 1.141], [0.368, -0.263, 0.993], 0.723),
    "wash_bench": ([-1.055, -1.062, 1.221], [-1.15, -0.215, 0.896], 0.63),
    "coating_bench": ([0.225, -0.881, 0.996], [0.214, -0.205, 0.868], 0.614),
    "door_pull": ([-0.266, -0.991, 0.884], [-0.277, -0.242, 0.95], 0.645),
    "door_stop": ([-0.596, -0.964, 1.273], [-0.212, -0.311, 0.97], 0.73),
    "wet_contact": ([0.369, -0.798, 1.077], [0.37, -0.304, 1.014], 0.5),
    "wet_side": ([0.636, 0.072, 1.081], [0.327, -0.184, 0.956], 0.857),
    "plate_edge": ([0.193, 0.141, 0.912], [0.298, 0.021, 0.864], 0.649),
    "tip_touch": ([0.109, -0.586, 0.927], [0.171, -0.291, 0.908], 0.419),
    "pipette_rack": ([0.015, -0.633, 0.931], [0.231, -0.306, 0.86], 0.596),
    "tray": ([0.622, -0.481, 0.927], [0.603, -0.346, 0.771], 0.556),
    "wet_stop": ([0.081, -0.35, 1.155], [0.332, -0.147, 1.058], 1.08),
    "wash_layout": ([-1.007, -0.984, 1.11], [-1.15, -0.213, 0.878], 0.654),
    "coating_layout": ([0.237, -0.962, 1.039], [0.222, -0.21, 0.888], 0.616),
}


def render(folder, out, view, steps, clip, size):
    result = check(folder)
    report = json.loads((folder / "report.json").read_text())
    with (folder / "trace.pkl").open("rb") as f:
        trace = pickle.load(f)
    if (
        trace.get("obstacles", "none") != result["profile"]
        or trace["seed"] != result["seed"]
        or trace["stock_slot"] != result["slot"]
    ):
        raise ValueError("Recording does not match report")
    for stage, block in zip(report["stages"], trace["stages"], strict=True):
        if [fr["step"] for fr in block["frames"]] != list(range(stage["steps"] + 1)):
            raise ValueError("Rendering needs a contiguous --stride 1 recording")
    if clip and not (0 <= clip[0] <= clip[1] <= result["steps"]):
        raise ValueError("Clip outside run")
    if not steps and not clip:
        steps = [result["first_contact_step"] or result["steps"]]
    if any(i < 0 or i > result["steps"] for i in steps):
        raise ValueError("Step outside run")
    replay = Replay(report, trace, width=size[0], height=size[1])
    out.mkdir(parents=True, exist_ok=True)

    def frame(i):
        idx = int(i > replay.origin)
        return replay.view(idx, i - idx * replay.origin, VIEWS[view])

    try:
        for step in steps:
            frame(step).save(out / f"{view}_{step:05}.png")
        if clip:
            with iio.get_writer(
                out / f"{view}_{clip[0]:05}_{clip[1]:05}.mp4",
                fps=20,
                codec="libx264",
                macro_block_size=2,
                quality=None,
                output_params=["-crf", "16", "-threads", "2", "-movflags", "+faststart"],
            ) as writer:
                for i in range(clip[0], clip[1] + 1):
                    writer.append_data(np.asarray(frame(i)))
        print(
            json.dumps(
                {"trial": result, "camera": VIEWS[view], "size": size, "steps": steps, "clip": clip}
            )
        )
    finally:
        replay.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--view", choices=tuple(VIEWS), required=True)
    p.add_argument("--steps", type=int, nargs="+", default=[])
    p.add_argument("--clip", type=int, nargs=2, metavar=("FIRST", "LAST"))
    p.add_argument("--size", type=int, nargs=2, default=[1280, 800], metavar=("WIDTH", "HEIGHT"))
    args = p.parse_args()
    render(
        args.folder, args.out or args.folder / "frames", args.view, args.steps, args.clip, args.size
    )
