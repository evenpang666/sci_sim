"""Near-field video for a rack batch and optional controlled counterexamples.

The large view is the recorded room. The side view is an orthographic
projection of the collision boxes, computed from the logged pose of each
independent actor at the same control step. Projected overlaps do not prove
contact. The text reports 3-D distances and PhysX readings separately.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from batch_clearance import CORNERS, GLASS, obb, one
from check_film_batch import Run, require
from render_film_batch import ACCENT, BG, H, HZ, MUTED, ORANGE, RED, W, WHITE, Camera, Encoder, text

PIC_W, PIC_H, TOP = 898, 540, 90
DARK = "#101e2d"
CHART = "#172c40"
SKY = "#a4caff"


def tint(rgb, weight=0.3):
    return tuple(
        round(weight * int(rgb[k : k + 2], 16) + (1 - weight) * base)
        for k, base in zip((1, 3, 5), (23, 44, 64), strict=True)
    )


class Detail:
    def __init__(self, folder, *, allow_gap_stop=False):
        self.u = Run(folder)
        u = self.u
        self.r = u.r
        audit = Path(folder) / "audit.json"
        if u.r["success"]:
            report = json.loads(audit.read_text())
            require(report["success"] and report["steps"] == u.t, "incomplete audit")
            self.rows = report["clearances"]
        else:
            rejected = (
                allow_gap_stop
                and u.r["control"].get("gap_probe")
                and "Cartesian collision" in u.r["error"]
                and not u.r["incidents"]
            )
            require(
                u.r["incidents"] or rejected, "need a physical incident or verified gap rejection"
            )
            self.rows = json.loads((Path(folder) / "clearance.json").read_text())
        self.cam = Camera(u, PIC_W, PIC_H)
        with np.load(u.path / "geometry.npz", allow_pickle=False) as g:
            self.steps = g["steps"]
            self.poses = g["poses"]
        self.locations = {x["stock"]: x["groove"] for x in self.r["samples"]}

    def close(self):
        self.cam.close()

    def side(self, frame, tick, row, collision, *, all_slots=False):
        # World pose of the collision geometry transformed to the physical rack.
        # The horizontal coordinate is the local groove axis Y, the vertical Z.
        step = (tick - 1) // self.u.ratio + 1
        ix = np.searchsorted(self.steps, step)
        require(self.steps[ix] == step, "side view pose not recorded")
        matrix = self.poses[ix, (tick - 1) % self.u.ratio]
        lookup = {k: matrix[j : j + 1] for j, k in enumerate(self.r["geometry"])}
        datum = lookup["rack"][0, :3].astype(float) * 1000
        axes = Rotation.from_quat(lookup["rack"][0, 3:], scalar_first=True).as_matrix()
        # Fit the entire section when the back grooves are in
        # use. Keep the original millimetre scale for the ordinary queue.
        last_slot = max(self.locations.values())
        wide = all_slots or last_slot > 9
        scale = 7.45 if wide else 10.9
        left, base = PIC_W + 74, TOP + 422
        d = ImageDraw.Draw(frame)
        d.rectangle((PIC_W, TOP, W, TOP + PIC_H), fill=CHART)

        def px(y):
            return left + scale * (y + 31.5)

        for h in (0, 10, 20, 30):
            yy = base - round(scale * h)
            d.line((left, yy, W - 32, yy), fill="#2a4359", width=1)
            text(d, (left - 10, yy), str(h), 15, MUTED, anchor="rm")
        text(d, (left - 10, base - 353), "mm", 15, MUTED, anchor="rm")

        def box(name, spec):
            cen, ax, half = one(obb(lookup[name], spec), 0)
            local = (cen - datum + (CORNERS * half) @ ax) @ axes
            xy = local[:, 1:3]
            return [(px(y), base - z * scale) for y, z in xy[ConvexHull(xy).vertices]]

        d.rectangle((px(-31.5), base - scale * 2.8, W - 33, base), fill="#546a80")
        for number in range(1, 14 if wide else 10):
            y = (number - 8) * 3.8
            x = px(y)
            text(d, (x, base + 20), f"{number}", 15, MUTED, anchor="mm")
            x1, x2 = px(y - 1.4), px(y + 1.4)
            d.rectangle((x2, base - scale * 11.5, x2 + scale, base - scale * 2.8), fill="#546a80")
            if number == 1:
                d.rectangle(
                    (px(-31.5), base - 11.5 * scale, x1, base - 2.8 * scale), fill="#546a80"
                )
        text(d, (left - 10, base + 20), "槽", 15, MUTED, anchor="rm")
        shared = row["stage"] == "treat"
        names = list(self.locations) if shared else [*row["peers"], row["stock"]]
        touched = {
            z
            for event in self.r["incidents"]
            if collision and event["tick"] == tick
            for z in (event["glass"], event["partner"])
        }
        for name in names:
            color = ORANGE if name == row["stock"] else ACCENT
            if name in touched:
                color = RED
            outline = box(name, GLASS)
            d.polygon(outline, fill=tint(color, 0.36), outline=color, width=2)
            tx = px((self.locations[name] - 8) * 3.8)
            if max(y for x, y in outline) > TOP + 66:
                cy = max(TOP + 72, min(base - 145, sum(y for x, y in outline) / len(outline)))
                text(d, (tx, cy), name, 14, color, anchor="mm", bold=True)
        if not shared:
            # The views overlap in projection, so draw both pad outlines.
            for i in [1, 0]:
                for name, size, offset in self.r["finger_boxes_mm"]:
                    outline = box(f"pad{i}", (size, offset))
                    top = TOP + 60
                    if min(y for x, y in outline) > top:
                        d.line(outline + outline[:1], fill=SKY, width=2)
                    else:
                        for (xa, ya), (xb, yb) in zip(
                            outline, outline[1:] + outline[:1], strict=True
                        ):
                            if max(ya, yb) < top:
                                continue
                            if ya < top:
                                xa += (xb - xa) * (top - ya) / (yb - ya)
                                ya = top
                            if yb < top:
                                xb += (xa - xb) * (top - yb) / (ya - yb)
                                yb = top
                            d.line((xa, ya, xb, yb), fill=SKY, width=2)
        # A lifting blank can leave the projected field. Clip geometry
        # to the plot, keeping the heading and the rendered room unobscured.
        d.rectangle((PIC_W, 0, W - 1, TOP - 1), fill=BG)
        d.rectangle((PIC_W, TOP, W - 1, TOP + 58), fill=CHART)
        text(d, (PIC_W + 33, TOP + 35), "沿槽方向观察", 24, bold=True)
        text(d, (W - 32, TOP + 35), "碰撞体侧投影", 19, MUTED, anchor="rm")
        yy = base + 72
        for dx, color, name in (
            [(35, ACCENT, "同架玻片"), (210, RED, "碰撞片对")]
            if shared
            else [
                (35, ORANGE, "目标片"),
                (177, ACCENT, "邻片"),
                (298, SKY, "指垫"),
                (414, RED, "触碰"),
            ]
        ):
            d.rounded_rectangle((PIC_W + dx, yy - 6, PIC_W + dx + 12, yy + 6), radius=3, fill=color)
            text(d, (PIC_W + dx + 21, yy), name, 17, MUTED)

    def card(self, step, row, title, subtitle, *, view="side", hold=False, order=""):
        shared = row["stage"] == "treat"
        contact = bool(self.r["incidents"]) and step >= self.r["incidents"][0]["step"]
        tick = step * self.u.ratio
        if contact:
            peak = max(self.r["incidents"], key=lambda x: x["load_n"])
            require(peak["step"] == step, "unexpected additional contact")
            tick = peak["tick"]
        color = RED if contact else ACCENT
        frame = Image.new("RGB", (W, H), BG)
        self.side(frame, tick, row, contact)
        frame.paste(self.cam.view(step, view), (0, TOP))
        d = ImageDraw.Draw(frame)
        text(d, (30, 42), order, 22, color, bold=True)
        text(d, (177, 42), title, 31, bold=True, limit=880)
        text(d, (W - 30, 43), f"{self.u.n} 片    /    第 {step:05d} 步", 23, MUTED, anchor="rm")
        d.rectangle((0, TOP - 4, W - 1, TOP - 1), fill=color)
        val = row["glass_rack" if shared else "pad_rack"]
        metric = "最小片间距" if shared else "指垫到邻片的最小间隙"
        if val is None:
            value, metric = "无邻片", "当前圆架"
        elif contact:
            metric = "单条接触记录峰值"
            value = f"{peak['load_n'] * 1e3:.2f} mN"
        elif not self.r["success"]:
            value = "监测中"
            metric = "接触状态"
        else:
            value = f"{val['mm']:.3f} mm"
        text(d, (30, TOP + PIC_H + 50), subtitle, 26, WHITE, bold=True, limit=915)
        text(
            d,
            (30, TOP + PIC_H + 99),
            "左图为仿真回放，右图按位姿投影。接触由物理引擎判定，间隙按三维碰撞体计算。",
            18,
            MUTED,
            limit=920,
        )
        note = f"控制 20 Hz    /    接触检测 240 Hz    /    {'定格' if hold else '1× 仿真速度'}"
        if self.r["success"] and val is not None:
            note += f"    /    本动作最小值出现在第 {val['step']} 步"
        text(d, (30, H - 35), note, 18, MUTED)
        d.line((970, TOP + PIC_H + 30, 970, H - 26), fill="#36516a", width=2)
        text(d, (1000, TOP + PIC_H + 53), metric, 21, MUTED)
        text(d, (1000, H - 63), value, 38, color, bold=True)
        return frame


def clips(data, mode):
    r = data.r
    rows = data.rows
    run = data.u
    if mode in ("middle", "outside"):
        row = next(x for x in rows if x["stage"] == "pick")
        if mode == "middle":
            require(
                not r["success"]
                and r["incidents"][0]["kind"] == "robot_other_glass"
                and r["control"]["middle_probe"],
                "incorrect middle counterexample",
            )
            i = row["last"]
            c = r["incidents"][0]
            title = f"先取中间片 {row['stock']}"
            yield (
                row,
                i - 49,
                i,
                title,
                "前后两边都有玻片，沿原夹取角度下探",
                "side",
                f"指垫碰到前方的 {c['glass']}，该次任务停在取片动作",
            )
        else:
            require(r["success"], "need a successful edge-first run")
            at = int(row["pad_rack"]["step"])
            yield (
                row,
                at - 55,
                at + 32,
                f"先取外侧片 {row['stock']}",
                "从空侧接近，夹住边缘后向上提起",
                "side",
                "邻片留在原槽内，没有检测到指垫碰撞",
            )
    elif mode in ("fast", "slow"):
        row = next(x for x in rows if x["operation"] == "return_beaker")
        pct = r["control"]["carry_scale"] * 100
        title = f"整杯移出清洗机    /    搬运上限 {pct:.0f}%"
        if mode == "fast":
            require(
                not r["success"] and r["incidents"][0]["kind"] == "glass_glass",
                "incorrect transport event",
            )
            ev = r["incidents"][0]
            yield (
                row,
                row["last"] - 79,
                row["last"],
                title,
                "夹爪抓住杯壁，玻片自由放在槽内",
                "entry",
                f"{ev['glass']} 和 {ev['partner']} 出现接触，任务中止",
            )
        else:
            require(r["success"], "need a successful carrying comparison")
            loc = row["glass_rack"]
            yield (
                row,
                max(row["first"], loc["step"] - 68),
                min(row["last"], loc["step"] + 26),
                title,
                "降低带载关节速度和加速度，比较玻片相对运动",
                "vessel",
                "同一次整杯转移中，玻片保持分离",
            )
    elif mode in ("insert", "pick", "spaced"):
        require(r["success"], "need a successful batch to illustrate transfers")
        for row in rows:
            stage = row["stage"]
            if stage != ("insert" if mode == "spaced" else mode):
                continue
            if mode == "spaced" and row["sample"] != 0:
                continue
            slot = row["stock"]
            i = data.locations[slot]
            a, b = row["first"], row["last"]
            steps = np.arange(a, b + 1)
            grip = steps[run.d["carrying"][a - 1 : b] == 1]
            peers = len(row["peers"])
            side = "side" if i < 5 else "onedge"
            if stage == "insert":
                first, last = int(grip[-1]) - 41, int(grip[-1]) + 32
                msg = f"放入 {slot}    /    圆架第 {i} 槽"
                detail = f"从靠近提杆的一侧向外装片，放下后共 {peers + 1} 片"
                if mode == "spaced":
                    msg = "隔槽对照    /    第 2、4、6 槽"
                    detail = "三片玻片，每两片之间保留一个空槽"
                yield row, first, last, msg, detail, "fiver" if i % 2 == 0 else "five", detail
            else:
                first, last = int(grip[0]) - 43, int(grip[0]) + 41
                detail = f"夹持玻片边缘，提离后圆架剩余 {peers} 片"
                yield row, first, last, f"提取 {slot}    /    圆架第 {i} 槽", detail, side, detail
    else:
        raise ValueError(mode)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--main", type=Path, required=True, help="Completed adjacent rack")
    ap.add_argument("--middle", type=Path, help="Failed middle-first example")
    ap.add_argument("--outside", type=Path, help="Matched edge-first success")
    ap.add_argument("--fast", type=Path, help="Failed transport at full limits")
    ap.add_argument("--spaced", type=Path)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    tasks = []
    if args.middle or args.outside:
        if not (args.middle and args.outside):
            ap.error("Supply both matched middle/outer trials")
        s, t = Run(args.middle), Run(args.outside)
        stop = s.idx("pick", s.n // 2)[0] + 1
        require(
            s.r["samples"] == t.r["samples"] and np.array_equal(s.state[:stop], t.state[:stop]),
            "middle/outer trials do not share the same physical prefix",
        )
        tasks += [("middle", args.middle, "取法 A"), ("outside", args.outside, "取法 B")]
    if args.fast:
        tasks += [("fast", args.fast, "搬运 A"), ("slow", args.main, "搬运 B")]
    if args.spaced:
        tasks.append(("spaced", args.spaced, "隔槽"))
    tasks += [("insert", args.main, "整批装架"), ("pick", args.main, "逐片出架")]
    writer = Encoder(args.output)
    shots = []
    try:
        for mode, path, order in tasks:
            data = Detail(path)
            try:
                for row, first, last, title, detail, view, end in clips(data, mode):
                    require(row["first"] <= first <= last <= row["last"], "wrong clip range")
                    shots.append(
                        dict(
                            folder=path.name,
                            title=title,
                            mode=mode,
                            frame=writer.count,
                            seconds=writer.count / HZ,
                            first=int(first),
                            last=int(last),
                            view=view,
                        )
                    )
                    print(mode, first, last, title, writer.count, flush=True)
                    for step in range(first, last + 1):
                        caption = end if data.r["incidents"] and step == last else detail
                        writer.add(data.card(step, row, title, caption, view=view, order=order))
                    hold = 8 if mode in ("insert", "pick") else 44
                    writer.add(
                        data.card(last, row, title, end, view=view, order=order, hold=True), hold
                    )
                    shots[-1]["hold_frames"] = hold
            finally:
                data.close()
    finally:
        writer.close()
    args.output.with_suffix(".json").write_text(
        json.dumps(shots, ensure_ascii=False, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
