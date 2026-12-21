"""Build a self-contained 3-D collision inspector and a local video chapter index.

The displayed frames are real 240 Hz samples. The coordinate frame moves with
the rack. The HTML embeds numeric data, no external script or server required.
"""

from __future__ import annotations

import argparse
import base64
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from batch_clearance import GLASS, CORNERS, closest, exact, minimum, obb, one, projection
from check_film_batch import require


def read(path):
    return json.loads(path.read_text())


def encode(array):
    return base64.b64encode(np.ascontiguousarray(array, dtype="<f4").tobytes()).decode("ascii")


class Clip:
    def __init__(self, path):
        self.path = Path(path)
        self.report = read(self.path / "report.json")
        r = self.report
        require(r["physics_hz"] == 240 and r["control_hz"] == 20, "clock mismatch")
        with np.load(self.path / "geometry.npz", allow_pickle=False) as f:
            self.poses, self.steps = f["poses"], f["steps"]
        self.rows = (
            read(self.path / "audit.json")["clearances"]
            if r["success"]
            else read(self.path / "clearance.json")
        )

    def inspect(self, row, label, *, shared=False, radius=132):
        r = self.report
        if shared:
            metric = "glass_rack"
            active = [s["stock"] for s in r["samples"]]
        else:
            metric = "pad_rack"
            active = [row["stock"], *row["peers"]]
        hit = max(r["incidents"], key=lambda x: x["load_n"], default=None)
        best = row[metric]
        require(best is not None, "no neighboring slide for this view")
        tick = hit["tick"] if hit else best["tick"]
        lo = max((row["first"] - 1) * 12 + 1, tick - radius)
        hi = min(row["last"] * 12, tick + radius)
        ticks = np.arange(lo, hi + 1)
        indices = np.searchsorted(self.steps, (ticks - 1) // 12 + 1)
        require(np.array_equal(self.steps[indices], (ticks - 1) // 12 + 1), "unlogged substeps")
        poses = self.poses[indices, (ticks - 1) % 12]

        def pose(k):
            return poses[:, r["geometry"].index(k), :]

        origin = pose("rack")[:, :3].astype(float) * 1000.0
        rack_axes = Rotation.from_quat(pose("rack")[:, 3:], scalar_first=True).as_matrix()
        boxes = {name: obb(pose(name), GLASS) for name in active}
        if shared:
            pairs = [(a, b) for j, a in enumerate(active) for b in active[j + 1 :]]
        else:
            pads = {
                f"pad{k}_{part}": obb(pose(f"pad{k}"), (size, offset))
                for k in (0, 1)
                for part, size, offset in r["finger_boxes_mm"]
            }
            boxes.update(pads)
            pairs = [(p, b) for p in pads for b in row["peers"]]
        vertices = []
        for c, axes, half in boxes.values():
            world = c[:, None, :] + (CORNERS * half) @ axes
            vertices.append((world - origin[:, None, :]) @ rack_axes)
        lower = np.stack([projection(boxes[a], boxes[b]) for a, b in pairs], axis=1)
        gaps = []
        line = []
        closest_pair = []
        for j in range(len(ticks)):
            gap = np.inf
            for k in np.argsort(lower[j]):
                if lower[j, k] >= gap - 1.0e-10:
                    break
                a, b = pairs[k]
                left = one(boxes[a], j)
                right = one(boxes[b], j)
                sep = exact(left, right)
                if sep < gap:
                    gap = sep
                    candidate = (a, b, left, right)
            a, b, left, right = candidate
            xyz = closest(left, right)
            require(abs(np.linalg.norm(xyz[0] - xyz[1]) - gap) < 1.0e-6, "independent gap mismatch")
            line.append((xyz - origin[j]) @ rack_axes[j])
            gaps.append(gap)
            closest_pair.append([a, b])
        require(abs(min(gaps) - best["mm"]) < 1.0e-6, "critical interval not covered")
        event = tick - lo
        return dict(
            label=label,
            source=self.path.name,
            names=list(boxes),
            active=active,
            paired=closest_pair,
            shared=shared,
            focus=None if shared else row["stock"],
            offset=int(lo),
            event=int(event),
            eventStep=(tick - 1) // 12 + 1,
            minMm=best["mm"],
            gaps=np.round(gaps, 7).tolist(),
            eventN=hit["load_n"] if hit else None,
            eventPair=[hit["glass"], hit["partner"]] if hit else None,
            eventObjects=sorted(
                {
                    p
                    for e in r["incidents"]
                    if e["tick"] == tick
                    for p in (e["glass"], e["partner"])
                    if p in active
                }
            ),
            touched=sorted({e["glass"] for e in r["incidents"]}),
            vertices=encode(np.stack(vertices, axis=1)),
            witness=encode(np.asarray(line)),
        )


def cases(main, *, outer=None, middle=None, fast=None, spaced=None, gap=None, buried=None):
    batch = Clip(main)
    rows = batch.rows

    def hand(x, stage):
        return [p for p in x.rows if p["stage"] == stage and p["pad_rack"] is not None]

    if buried:
        probe5 = Clip(buried)
        require(
            probe5.report["control"]["middle_probe"] and probe5.report["incidents"],
            "No measured middle contact",
        )
        yield probe5.inspect(hand(probe5, "pick")[0], "五片 · 先取中间片")
    if gap:
        gap5 = Clip(gap)
        require(
            gap5.report["control"].get("gap_probe")
            and not gap5.report["incidents"]
            and "Cartesian collision" in gap5.report["error"],
            "No recorded planning stop",
        )
        row = hand(gap5, "insert")[-1]
        case = gap5.inspect(row, "五片 · 向中间补片")
        case["plannedStop"] = True
        yield case
    if middle:
        probe = Clip(middle)
        yield probe.inspect(hand(probe, "pick")[0], "碰撞 · 先取中间片")
    if outer:
        control = Clip(outer)
        yield control.inspect(hand(control, "pick")[0], "对照 · 先取最外片")
    if fast:
        fast_case = Clip(fast)
        row = next(x for x in fast_case.rows if x["operation"] == "return_beaker")
        yield fast_case.inspect(row, "碰撞 · 整杯移出", shared=True)
    row = min((x for x in rows if x["stage"] == "treat"), key=lambda x: x["glass_rack"]["mm"])
    yield batch.inspect(row, "整批 · 最小片间距", shared=True)
    for stage, title in (("insert", "装架"), ("pick", "出架")):
        for rec in hand(batch, stage):
            q = batch.report["samples"][rec["sample"]]
            yield batch.inspect(rec, f"{title} · {q['stock']} · 第 {q['groove']} 槽")
    if spaced:
        other = Clip(spaced)
        row = next(x for x in hand(other, "insert") if x["sample"] == 0)
        yield other.inspect(row, f"隔槽 · 放入 {row['stock']}")


def offset_profile(path, offsets):
    """Calculate geometry-only pad shifts at measured poses, never new contacts."""
    clip = Clip(path)
    require(clip.report["success"], "Only complete placements can be compared")
    result = dict(
        name=clip.path.name,
        grooves=[x["groove"] for x in clip.report["samples"]],
        scale=clip.report["control"]["carry_scale"],
        wrist=clip.report["control"]["insertion_tilt_deg"],
        points=[],
    )
    names = clip.report["geometry"]
    for row in clip.rows:
        if not row.get("pad_rack"):
            continue
        flag = (clip.steps >= row["first"]) & (clip.steps <= row["last"])
        p = clip.poses[flag].reshape(-1, len(names), 7)
        ticks = ((clip.steps[flag, None] - 1) * 12 + np.arange(1, 13)).reshape(-1)
        axis = Rotation.from_quat(p[:, names.index("rack"), 3:], scalar_first=True).as_matrix()[
            :, :, 1
        ]
        peers = {k: obb(p[:, names.index(k)], GLASS) for k in row["peers"]}
        pads = {
            f"pad{j}_{part}": obb(p[:, names.index(f"pad{j}")], (size, loc))
            for j in (0, 1)
            for part, size, loc in clip.report["finger_boxes_mm"]
        }
        values = []
        for dy in offsets:
            shifted = {k: (c + dy * axis, rot, size) for k, (c, rot, size) in pads.items()}
            gap = minimum(shifted, peers, ticks, 12)
            if dy == 0:
                require(
                    abs(gap["mm"] - row["pad_rack"]["mm"]) < 1e-7,
                    "Nominal clearance does not match unmodified geometry",
                )
            values.append(gap["mm"])
        result["points"].append(dict(stage=row["stage"], stock=row["stock"], mm=values))
    return result


def spacing_data(main, outer, spaced, tilted=None, wide=None):
    dy = [0, 0.25, 0.50, 0.55, 0.60, 0.75, 1.0]
    rows = [
        offset_profile(p, dy)
        for p in dict.fromkeys([main, tilted, wide, outer, spaced])
        if p is not None
    ]
    return dict(offsets_mm=dy, rows=rows)


def summarize(folder):
    audit = read(folder / "audit.json")
    rows = audit["clearances"]
    groups = [
        ("insert", "pad_stock"),
        ("insert", "pad_rack"),
        ("insert", "glass_rack"),
        ("treat", "glass_rack"),
        ("pick", "pad_rack"),
        ("pick", "glass_rack"),
    ]
    minima = {}
    for s, k in groups:
        best = min((x for x in rows if x["stage"] == s and x.get(k)), key=lambda x: x[k]["mm"])
        minima[f"{s}_{k}"] = {**best[k], "stock": best["stock"], "operation": best["operation"]}
    return dict(
        n=len(audit["cycles"]),
        steps=audit["steps"],
        seed=audit["seed"],
        minima=minima,
        pieces=audit["cycles"],
        ticks=audit["physics_ticks"],
        contact=audit["contact"],
    )


def chain_chapters(main):
    out = []
    keys = set()
    for row in main:
        key = row["title"], row["sample"]
        if key in keys:
            continue
        keys.add(key)
        title = row["title"]
        if row["stage"] == "insert" and row["start"] > 1:
            continue
        if row["stage"] == "pick":
            title = f"第 {row['sample'] + 1} 片 · 取片"
        if row["stage"] == "coat":
            if title not in ("紫外臭氧处理", "旋涂", "成品归位"):
                continue
            title = f"第 {row['sample'] + 1} 片 · {title}"
        out.append([title, row["seconds"], row["start"] / 20 if row["start"] > 1 else 0])
    return out


def chapter_list(folder):
    out = chain_chapters(read(folder / "full_chain.json"))
    clips = read(folder / "collision_review.json")
    videos = [
        dict(label="整线回放", url="full_chain.mp4", chapters=[[x[0], x[1]] for x in out]),
        dict(
            label="邻片检查",
            url="collision_review.mp4",
            chapters=[[x["title"], x["seconds"]] for x in clips],
        ),
    ]
    if (folder / "pick_compare.mp4").exists() and (folder / "pick_compare.json").exists():
        rec = read(folder / "pick_compare.json")

        def sec(name):
            return (rec[name]["peak_step"] - rec["first"]) * rec["frames_per_step"] / 20

        videos.append(
            dict(
                label="同步对照",
                url="pick_compare.mp4",
                chapters=[
                    ["取片前", 0],
                    ["中间片取法触碰邻片", sec("A")],
                    ["外侧取片最小间隙", sec("B")],
                ],
            )
        )
    if (folder / "order_review.mp4").exists() and (folder / "order_review.json").exists():
        chapters = []
        for r in read(folder / "order_review.json"):
            label = "装片" if r["mode"] == "insert" else "取片"
            chapters.append([label + " · 两种顺序", r["frame"] / 20])
            a = r["A"]
            name = "规划器拦停" if a["planner_rejection"] else "指垫碰到邻片"
            chapters.append(
                [
                    label + " · " + name,
                    (r["frame"] + (a["event"] - r["first"]) * r["shots_per_step"]) / 20,
                ]
            )
        videos.insert(1, dict(label="五片取放对照", url="order_review.mp4", chapters=chapters))
        for c in videos:
            if c["url"] == "pick_compare.mp4":
                c["label"] = "三片取片对照"
    if (folder / "spacing_review.mp4").exists() and (folder / "spacing_review.json").exists():
        labels = []
        for entry in read(folder / "spacing_review.json"):
            labels.append([entry["title"], entry["frame"] / 20])
            event = entry["frame"] + entry["shots_per_step"] * (
                entry["A"]["event"] - entry["A"]["first"]
            )
            labels.append(["本次指垫最靠近邻片", event / 20])
        videos.insert(2, dict(label="五片槽位对照", url="spacing_review.mp4", chapters=labels))
    if (folder / "spaced_chain.mp4").is_file() and (folder / "spaced_chain.json").is_file():
        wide = chain_chapters(read(folder / "spaced_chain.json"))
        videos[0]["label"] = "相邻槽整线"
        videos.insert(
            1, dict(label="隔槽整线", url="spaced_chain.mp4", chapters=[[x[0], x[1]] for x in wide])
        )
    if (folder / "realtime.mp4").exists():
        videos.append(
            dict(
                label="相邻槽原速" if videos[0]["label"] == "相邻槽整线" else "逐帧原速",
                url="realtime.mp4",
                chapters=[[x[0], x[2]] for x in out],
            )
        )
    for video in videos:
        poster = folder / (Path(video["url"]).stem + ".jpg")
        if poster.is_file():
            video["poster"] = poster.name
    return videos


def associate_clips(items, scenes):
    """Link substep windows to the same control steps in the close-up film."""
    for item in items:
        event, source = item["eventStep"], item["source"]
        for row in scenes:
            if source == row["folder"] and row["first"] <= event <= row["last"]:
                item["movie"] = {k: row[k] for k in ("first", "last", "frame")}
                break


def associate_order(items, scenes):
    for item in items:
        if "movie" in item:
            continue
        for row in scenes:
            a = row["A"]
            if item["source"] == a["run"] and a["first"] <= item["eventStep"] <= a["last"]:
                item["movie"] = dict(
                    url="order_review.mp4",
                    frame=row["frame"],
                    stride=row["shots_per_step"],
                    first=a["first"],
                    last=a["last"],
                )
                break


def comparison_windows(source, scenes, side):
    """Associate each measured closest approach with its own panel in the comparison."""
    clip = Clip(source)
    for chapter in scenes:
        state = chapter[side]
        require(state["run"] == clip.path.name, "Incorrect spacing trial")
        row = next(x for x in clip.rows if x["stage"] == chapter["mode"] and x["sample"] == 0)
        method = "相邻" if side == "A" else "隔槽"
        op = "放入" if row["stage"] == "insert" else "取出"
        pitch = clip.report["control"]["insertion_tilt_deg"]
        item = clip.inspect(row, f"{pitch:g}° 装架 · {method} · {op} {row['stock']}")
        require(item["eventStep"] == state["event"], "Spacing minimum does not match film")
        item["movie"] = dict(
            url="spacing_review.mp4",
            frame=chapter["frame"],
            stride=chapter["shots_per_step"],
            first=state["first"],
            last=state["last"],
            side=side,
        )
        yield item


def compile_review(
    root, main, outer, middle, fast, spaced, gap=None, buried=None, tilted=None, wide=None
):
    summary = summarize(main)
    payload = dict(
        summary=summary,
        clips=chapter_list(root),
        spacing=spacing_data(main, outer, spaced, tilted, wide),
        cases=list(
            cases(
                main, outer=outer, middle=middle, fast=fast, spaced=spaced, gap=gap, buried=buried
            )
        ),
    )
    if any(c["url"] == "spaced_chain.mp4" for c in payload["clips"]):
        require(wide is not None, "Supply --wide for the additional spaced chain")
        payload["spacedSummary"] = summarize(wide)
        timeline = read(root / "spaced_chain.json")
        require(timeline[-1]["end"] == payload["spacedSummary"]["steps"], "Wrong spaced film")
        slots = [p["groove"] for p in payload["spacedSummary"]["pieces"]]
        require(slots == [2, 4, 6, 8, 10], "Expect the five alternating slots")
        (root / "spaced_summary.json").write_text(
            json.dumps(payload["spacedSummary"], indent=2) + "\n"
        )
    if (root / "middle_access.jpg").is_file():
        payload["accessImage"] = "middle_access.jpg"
    associate_clips(payload["cases"], read(root / "collision_review.json"))
    if (root / "order_review.mp4").exists() and (root / "order_review.json").exists():
        associate_order(payload["cases"], read(root / "order_review.json"))
    if (root / "spacing_review.mp4").exists() and (root / "spacing_review.json").exists():
        scenes = read(root / "spacing_review.json")
        for source, side in [(tilted, "A"), (wide, "B")]:
            if source:
                payload["cases"].extend(comparison_windows(source, scenes, side))
    body = Path(__file__).with_suffix(".html").read_text()
    doc = body.replace(
        "/*__PAYLOAD__*/null",
        json.dumps(payload, ensure_ascii=False, allow_nan=False).replace("</", "<\\/"),
    )
    (root / "review.html").write_text(doc)
    with (root / "clearances.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "case",
                "stage",
                "step_start",
                "step_end",
                "operation",
                "source",
                "metric",
                "gap_mm",
                "physics_tick",
                "step",
                "part",
                "neighbor",
                "successful_episode",
            ]
        )
        for source in (main, outer, spaced, fast, middle, gap, buried, tilted, wide):
            if source is None:
                continue
            record = Clip(source)
            for x in record.rows:
                for key in ("pad_stock", "glass_stock", "pad_rack", "glass_rack"):
                    if not x.get(key):
                        continue
                    v = x[key]
                    writer.writerow(
                        [
                            source.name,
                            x["stage"],
                            x["first"],
                            x["last"],
                            x["operation"],
                            x.get("stock"),
                            key,
                            format(v["mm"], ".9f"),
                            v["tick"],
                            v["step"],
                            v["part"],
                            v["neighbor"],
                            record.report["success"],
                        ]
                    )
    (root / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    for field in ("main", "outer", "middle", "fast", "spaced", "gap", "buried", "tilted", "wide"):
        parser.add_argument("--" + field, type=Path, required=field == "main")
    ns = parser.parse_args()
    compile_review(**vars(ns))
