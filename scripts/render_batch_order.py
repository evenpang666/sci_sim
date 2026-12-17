"""Compare real five-slide loading and extraction outcomes without executing rejected poses.

Each chapter uses the same control-step clock on both sides. The left panel
holds the final measured state after a planning stop or physical contact.
The projection is based on the recorded collision bodies. The caption and
the metadata distinguish rejected paths from forces measured by PhysX.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from batch_review import Clip
from check_film_batch import Run, require
from render_batch_contacts import (
    ACCENT,
    BG,
    H,
    MUTED,
    ORANGE,
    PIC_W,
    RED,
    TOP,
    W,
    WHITE,
    Detail,
    Encoder,
    text,
)

WIDTH, HEIGHT = 1920, 1080
PAUSE = 42


def operation(run, mode):
    record = Clip(run.path)
    if mode == "insert":
        row = next(p for p in record.rows if p["stage"] == "insert" and p["sample"] == 0)
    else:
        row = next(p for p in record.rows if p["stage"] == "pick")
    return record, row


def initial(a, b, mode):
    """Check the common part before changing either of the two decisions."""
    require(
        a.n == b.n == 5 and b.r["success"] and not a.r["success"],
        "Need matched five-slide outcomes",
    )
    for k in ("inventory", "layout_m", "seed", "finger_boxes_mm", "geometry", "slices"):
        require(a.r[k] == b.r[k], k)
    m, n = a.r["samples"], b.r["samples"]
    for i, j in zip(m, n, strict=True):
        for k in ("stock", "actor", "output", "entity"):
            require(i[k] == j[k], k)
    for k in ("carry_scale", "rack_drive", "insertion_tilt_deg", "insertion_setback_mm"):
        require(a.r["control"][k] == b.r["control"][k], k)
    require([x["groove"] for x in n] == [2, 3, 4, 5, 6], "Use the consecutive front five grooves")
    if mode == "insert":
        require(
            a.r["control"].get("gap_probe") and [x["groove"] for x in m] == [3, 2, 4, 5, 6],
            "Wrong placement contrast",
        )
        k = a.idx("insert", 1)[0]
        require(k == b.idx("insert", 1)[0], "The first three placements must match")
    else:
        require(a.r["control"]["middle_probe"] and m == n, "Wrong extraction contrast")
        k = a.idx("pick", 2)[0]
        require(k == b.idx("pick", 0)[0], "The shared bath and oven history must match")
    require(np.array_equal(a.state[: k + 1], b.state[: k + 1]), "World states differ")
    with (
        np.load(a.path / "commands.npz", allow_pickle=False) as x,
        np.load(b.path / "commands.npz", allow_pickle=False) as y,
    ):
        require(np.array_equal(x["action"][:k], y["action"][:k]), "Common commands differ")
    return int(k)


def panel(run, left, mode, start, end):
    clip, row = operation(run, mode)
    geo = clip.inspect(row, "", radius=12 * (end - start + 4))
    hit = max(run.r["incidents"], key=lambda x: x["load_n"], default=None)
    rejected = left and not hit
    if rejected:
        require(
            mode == "insert"
            and "Cartesian collision" in run.r["error"]
            and run.r["inventory"]["C1"] in run.r["error"],
            "Expected real planner rejection",
        )
    if hit:
        require(
            hit["kind"] == "robot_other_glass" and hit["step"] == run.t,
            "Expected a measured pad strike",
        )
    critical = run.t if left else geo["eventStep"]
    require(
        start <= critical <= end and row["first"] <= start and (left or end <= row["last"]),
        "Frame range crosses operation",
    )
    actor = row["stock"]
    groove = run.r["samples"][row["sample"]]["groove"]
    if mode == "insert":
        title = "留空再补入" if left else "从内向外连续装架"
    else:
        title = "先取中间片" if left else "从外侧依次取出"
    tint = RED if hit else ORANGE if rejected else ACCENT
    leader = Image.new("RGB", (922, 912), BG)
    d = ImageDraw.Draw(leader)
    text(d, (5, 34), "A" if left else "B", 27, tint, bold=True)
    text(d, (56, 34), title, 31, WHITE, bold=True)
    text(d, (451, 34), f"{actor}    /    第 {groove} 槽", 22, MUTED)
    d.rectangle((0, 67, 921, 70), fill=tint)
    view = "five" if mode == "insert" else "side"
    frames, measured = [], []
    low = np.inf
    cap = Detail(run.path, allow_gap_stop=rejected)
    try:
        for t in range(start, min(end, run.t) + 1):
            k0 = (t - 1) * 12 + 1 - geo["offset"]
            vals = geo["gaps"][k0 : k0 + 12]
            require(k0 >= 0 and len(vals) == 12, "Need twelve physics samples")
            low = min(low, min(vals))
            stopped = left and t == critical
            label = "规划拦停" if rejected else "碰撞停帧"
            frame = leader.copy()
            d = ImageDraw.Draw(frame)
            text(
                d,
                (915, 35),
                ((label + "  ·  ") if stopped else "") + f"第 {t:,} 步",
                21,
                tint if stopped else MUTED,
                bold=stopped,
                anchor="rm",
            )
            frame.paste(cap.cam.view(t, view), (12, 74))
            diagram = Image.new("RGB", (W, H), BG)
            cap.side(
                diagram, hit["tick"] if hit and stopped else t * 12, row, bool(hit and stopped)
            )
            crop = diagram.crop((PIC_W + 14, TOP + 60, PIC_W + 380, TOP + 462))
            frame.paste(crop.resize((262, 288), Image.Resampling.LANCZOS), (12, 621))
            metric = "本段已执行动作中，指垫到邻片的最小间隙"
            number = f"{low:.3f} mm"
            if stopped and rejected:
                metric = "最后一段下降尚未执行"
                number = "规划器拒绝下降"
                title1 = "预测右指垫会碰到第 2 槽的 C1"
                title2 = f"实测间隙仍有 {low:.3f} mm，未测到邻片接触。"
            elif stopped and hit:
                metric = "单条接触记录峰值"
                number = f"{hit['load_n'] * 1000:.2f} mN"
                names = " 和 ".join(sorted({e["glass"] for e in run.r["incidents"]}))
                title1 = f"指垫碰到 {names}，任务停止"
                title2 = f"峰值记录来自 {hit['glass']}。中间片尚未取出。"
            elif mode == "insert":
                title1 = (
                    "第 2、4 槽有玻片，向第 3 槽补片"
                    if left
                    else "第 3 槽已装片，外侧第 2 槽仍空着"
                )
                title2 = (
                    "接近架子，检查最后一段下降路径。"
                    if left
                    else "从提杆一侧向外，按 6、5、4、3、2 装片。"
                )
                if not left and t >= critical:
                    title1 = "已进入外侧槽，与 C1 保持分离"
                    title2 = "五片使用同一玻片架清洗和烘干。"
            else:
                title1 = "中间的 C2 两侧都有玻片" if left else "B3 外侧没有玻片遮挡"
                title2 = "夹爪从靠近 C1 的一侧下探。" if left else "夹爪从空侧接近，夹住 B3 两边。"
                if not left and t >= critical:
                    title1 = "夹起外侧 B3，未触及其余四片"
                    title2 = "此轮继续到五片分别涂膜并冷却归位。"
            text(d, (285, 661), metric, 20, MUTED)
            text(d, (283, 724), number, 42, tint if t >= critical else WHITE, bold=True)
            text(d, (285, 797), title1, 26, tint if t >= critical else WHITE, bold=True, limit=624)
            text(d, (285, 852), title2, 22, MUTED, limit=624)
            frames.append(frame)
            measured.append(dict(step=t, gap_mm=min(vals), low_mm=low))
        require(abs(low - row["pad_rack"]["mm"]) < 1e-6, "Missing nearest approach")
    finally:
        cap.close()
    record = dict(
        run=run.path.name,
        first=start,
        last=min(run.t, end),
        target=actor,
        groove=groove,
        event=critical,
        view=view,
        halted=left,
        planner_rejection=rejected,
        contact=hit,
        readings=measured,
    )
    return frames, record


def encode(main, gap, middle, path):
    b = Run(main)
    records = []
    encoder = Encoder(path, WIDTH, HEIGHT)
    try:
        for case, (mode, p, title) in enumerate(
            [("insert", gap, "装片顺序"), ("pick", middle, "取片顺序")], 1
        ):
            a = Run(p)
            prefix = initial(a, b, mode)
            _, row = operation(b, mode)
            good = int(row["pad_rack"]["step"])
            start = min(a.t, good) - 45
            end = min(row["last"], max(a.t, good) + 36)
            left, x = panel(a, True, mode, start, end)
            right, y = panel(b, False, mode, start, end)
            require(
                len(right) == end - start + 1 and len(left) <= len(right), "Unsynchronized inputs"
            )
            caption = f"{title}    /    五片相邻槽对照"
            records.append(
                dict(
                    title=caption,
                    frame=encoder.count,
                    first=start,
                    last=end,
                    mode=mode,
                    hold_frames=PAUSE,
                    shots_per_step=2,
                    common_steps=prefix,
                    A=x,
                    B=y,
                )
            )
            master = Image.new("RGB", (WIDTH, HEIGHT), BG)
            d = ImageDraw.Draw(master)
            text(d, (29, 48), f"0{case}", 27, ACCENT, bold=True)
            text(d, (100, 46), caption, 36, WHITE, bold=True)
            text(
                d,
                (716, 49),
                f"槽距 3.8 mm    /    前 {prefix:,} 步场景状态和关节指令一致",
                24,
                MUTED,
            )
            text(d, (1887, 48), "仿真回放    0.5×", 24, ACCENT, anchor="rm")
            d.line((28, 94, 1890, 94), fill="#36516a", width=1)
            d.line((960, 114, 960, 997), fill="#36516a", width=1)
            for k, (color, label) in enumerate(
                [(ORANGE, "目标片"), (ACCENT, "邻片"), ("#a4caff", "指垫"), (RED, "触碰")]
            ):
                x0 = 32 + k * 137
                d.rounded_rectangle((x0, 1033, x0 + 15, 1048), radius=3, fill=color)
                text(d, (x0 + 27, 1041), label, 21, MUTED)
            text(
                d,
                (1887, 1041),
                "侧视投影来自实测位姿。左侧停止后保留最后一帧，右侧继续。",
                22,
                MUTED,
                anchor="rm",
            )
            for j, r in enumerate(right):
                frame = master.copy()
                frame.paste(left[min(j, len(left) - 1)], (25, 97))
                frame.paste(r, (974, 97))
                encoder.add(frame, 2)
                if start + j == max(x["event"], y["event"]):
                    frame.save(path.with_name(mode + "_pair.jpg"), quality=95)
            dd = ImageDraw.Draw(frame)
            dd.rectangle((1580, 12, 1915, 84), fill=BG)
            text(dd, (1887, 48), "停帧对照", 24, ACCENT, anchor="rm")
            encoder.add(frame, PAUSE)
            print(mode, prefix, start, end, x["event"], y["event"], encoder.count, flush=True)
            del left, right
    finally:
        encoder.close()
    path.with_suffix(".json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    for name in ("main", "gap", "middle", "output"):
        ap.add_argument("--" + name, type=Path, required=True)
    opt = ap.parse_args()
    encode(opt.main, opt.gap, opt.middle, opt.output)
