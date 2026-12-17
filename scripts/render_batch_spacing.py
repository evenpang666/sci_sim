"""Film two complete five-glass trials differing only in the groove positions.

Each action is synchronized to its own minimum neighbour clearance. These
windows must never be interpreted as continuations of the main episode.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from batch_review import Clip
from check_film_batch import require
from render_batch_contacts import (
    ACCENT,
    BG,
    H,
    MUTED,
    ORANGE,
    PIC_W,
    TOP,
    W,
    WHITE,
    Detail,
    Encoder,
    text,
)
from render_film_batch import VIEWS


def check_pair(a, b):
    r, s = a.report, b.report
    require(r["success"] and s["success"], "Both layouts must have completed the batch")
    for field in (
        "seed",
        "geometry",
        "finger_boxes_mm",
        "layout_m",
        "inventory",
        "controllers",
        "control",
    ):
        require(r[field] == s[field], field)
    for setup, expected in ((r, [2, 3, 4, 5, 6]), (s, [2, 4, 6, 8, 10])):
        require(
            [row["groove"] for row in setup["samples"]] == expected,
            "Need five adjacent and five spaced grooves",
        )
    for u, v in zip(r["samples"], s["samples"], strict=True):
        require(all(v[k] == u[k] for k in u if k != "groove"), "Change only the occupied grooves")
    for trial in (a, b):
        with np.load(trial.path / "trace.npz", allow_pickle=False) as trace:
            initial = trace["state"][0]
            if trial is a:
                reference = initial
            else:
                require(np.array_equal(reference, initial), "Physical initial state mismatch")


def transfer(clip, stage):
    return next(x for x in clip.rows if x["stage"] == stage and x["sample"] == 0)


def layout(clip):
    return "、".join(str(x["groove"]) for x in clip.report["samples"])


def panel(clip, stage, row, before, after, letter):
    data = clip.inspect(row, "", radius=12 * (before + after + 4))
    critical = int(row["pad_rack"]["step"])
    begin = critical - before
    end = critical + after
    left = letter == "A"
    tint = "#a4caff" if left else ACCENT
    header = Image.new("RGB", (922, 910), BG)
    d = ImageDraw.Draw(header)
    text(d, (8, 34), letter, 28, tint, bold=True)
    text(d, (55, 35), "相邻放置" if left else "隔槽放置", 32, WHITE, bold=True)
    text(d, (316, 35), "第 " + layout(clip) + " 槽", 24, MUTED)
    d.rectangle((0, 66, 921, 70), fill=tint)
    detail = Detail(clip.path)
    frames = []
    observations = []
    try:
        for t in range(begin, end + 1):
            chosen = t == critical
            k0 = (t - 1) * 12 + 1 - data["offset"]
            v = data["gaps"][k0 : k0 + 12]
            require(k0 >= 0 and len(v) == 12, "Substep data incomplete")
            gap = min(v)
            sample = header.copy()
            d = ImageDraw.Draw(sample)
            text(d, (910, 35), f"第 {t:,} 步", 21, MUTED, anchor="rm")
            frame = detail.cam.view(t, "packing")
            sample.paste(frame, (12, 75))
            guide = Image.new("RGB", (W, H), BG)
            detail.side(guide, t * 12, row, False, all_slots=True)
            crop = guide.crop((PIC_W + 17, TOP + 60, PIC_W + 492, TOP + 463))
            sample.paste(crop.resize((337, 286), Image.Resampling.LANCZOS), (12, 622))
            text(d, (376, 662), "本控制步内指垫与邻片的最小间隙", 21, MUTED)
            text(d, (374, 716), f"{gap:.3f} mm", 40, tint if chosen else WHITE, bold=True)
            text(
                d, (376, 790), f"本次动作最近   {row['pad_rack']['mm']:.3f} mm", 25, tint, bold=True
            )
            text(d, (376, 847), f"移动玻片与邻片最近   {row['glass_rack']['mm']:.3f} mm", 21, MUTED)
            observations.append(dict(step=t, gap_mm=gap))
            frames.append(sample)
    finally:
        detail.close()
    require(
        abs(min(k["gap_mm"] for k in observations) - row["pad_rack"]["mm"]) < 1e-6,
        "Incomplete approach",
    )
    return frames, dict(
        run=clip.path.name, first=begin, event=critical, last=end, readings=observations
    )


def encode(a, b, output):
    both = Clip(a), Clip(b)
    check_pair(*both)
    control = both[0].report["control"]
    stock = both[0].report["samples"][0]["stock"]
    VIEWS["packing"] = ((-0.910, -0.352, 0.787), (0.148, -0.028, 0.057), 0.347)
    timeline = []
    encoder = Encoder(output, 1920, 1080)
    try:
        for stage in ["insert", "pick"]:
            pair = [transfer(x, stage) for x in both]
            before = min(46, *(r["pad_rack"]["step"] - r["first"] for r in pair))
            after = min(38, *(r["last"] - r["pad_rack"]["step"] for r in pair))
            require(
                before >= 12 and after >= 12, "Insufficient control steps around nearest approach"
            )
            left, x = panel(both[0], stage, pair[0], before, after, "A")
            right, y = panel(both[1], stage, pair[1], before, after, "B")
            title = ("放入第 5 片" if stage == "insert" else "取出第 1 片") + "  ·  " + stock
            meta = dict(
                title=title,
                frame=encoder.count,
                first=x["first"],
                last=x["last"],
                mode=stage,
                hold_frames=42,
                shots_per_step=2,
                A=x,
                B=y,
            )
            timeline.append(meta)
            master = Image.new("RGB", (1920, 1080), BG)
            d = ImageDraw.Draw(master)
            text(d, (32, 46), title, 37, WHITE, bold=True)
            txt = f"五片同架    /    装架腕角 {control['insertion_tilt_deg']:g}°    /    带载上限 {control['carry_scale'] * 100:.0f}%    /    仅改变槽位"
            text(d, (534, 49), txt, 25, MUTED)
            text(d, (1889, 49), "仿真对照    0.5×", 24, ACCENT, anchor="rm")
            d.line((30, 93, 1890, 93), fill="#36516a", width=1)
            d.line((960, 114, 960, 993), fill="#36516a", width=1)
            for k, (c, label) in enumerate(
                [(ORANGE, "目标片"), (ACCENT, "邻片"), ("#a4caff", "指垫")]
            ):
                xp = 32 + k * 138
                d.rounded_rectangle((xp, 1033, xp + 14, 1048), radius=3, fill=c)
                text(d, (xp + 28, 1041), label, 21, MUTED)
            text(
                d,
                (1887, 1041),
                "两次独立运行，按指垫最靠近邻片的控制步对齐。两组均完成整批制膜。",
                22,
                MUTED,
                anchor="rm",
            )
            for i, (l, r) in enumerate(zip(left, right, strict=True)):
                img = master.copy()
                img.paste(l, (25, 98))
                img.paste(r, (974, 98))
                encoder.add(img, 2)
                if i == before:
                    img.save(output.with_name(stage + "_comparison.jpg"), quality=96)
            d = ImageDraw.Draw(img)
            d.rectangle((1580, 12, 1918, 85), fill=BG)
            text(d, (1889, 49), "停帧对照", 24, ACCENT, anchor="rm")
            encoder.add(img, 42)
            print(stage, before, after, x["event"], y["event"], encoder.count)
            del left, right
    finally:
        encoder.close()
    output.with_suffix(".json").write_text(
        json.dumps(timeline, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    for k in ("adjacent", "spaced", "output"):
        ap.add_argument("--" + k, type=Path, required=True)
    opts = ap.parse_args()
    encode(opts.adjacent, opts.spaced, opts.output)
