"""Render a single, continuous rack batch from recorded world poses.

Commands and contacts are validated separately. The camera never modifies
physics during rollout. Time-compressed footage samples original control
steps without interpolating bodies, reusing other episodes or hiding failures.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess

import imageio_ffmpeg
import numpy as np
import torch
from mani_skill.utils import sapien_utils
from PIL import Image, ImageDraw

from sci_sim.env import array
from sci_sim.film import make_line
from sci_sim.film_batch import Batch, Sample
from check_film_batch import Run
from render_rack_uv import VIEWS, font

W, H, TOP, VIEW = 1440, 810, 78, 630
HZ = 20
BG = (15, 27, 42)
WHITE = "#f6f9ff"
MUTED = "#b1c4d6"
ACCENT = "#63efd5"
ORANGE = "#ffc475"
RED = "#ff907d"
VIEWS = {
    **VIEWS,
    "water": ((-1.075, -0.358, 0.795), (-0.113, -0.062, 0.168), 0.398),
    "seat_detail": ((-1.775, 0.074, 0.942), (0.147, -0.24, 0.072), 0.353),
    "doors": ((-1.721, -0.128, 1.005), (-0.278, -0.582, 0.188), 0.804),
    "doorb": ((-1.75, -0.138, 0.998), (0.334, -0.739, 0.222), 0.66),
    "doorc": ((-1.795, -0.081, 1.052), (-0.133, -0.51, 0.604), 0.70),
    "slot_in": ((-1.775, -0.108, 0.966), (0.017, -0.431, 0.037), 0.461),
    "slot_l": ((-1.774, -0.116, 0.966), (-0.128, -0.39, 0.013), 0.438),
    "slot_r": ((-1.774, -0.103, 0.968), (0.198, -0.409, 0.066), 0.497),
    "outbox": ((0.60245, -0.347, 0.783), (-0.001, -0.212, 0.091), 0.395),
    "output": ((0.60245, -0.347, 0.784), (-0.041, -0.178, 0.142), 0.412),
    "armtip": ("substrate", (0.06, -0.114, 0.024), 0.60, 0.018),
    "racks": ((-0.888, -0.343, 0.824), (0.087, -0.228, 0.176), 0.62),
    "onedge": ((-0.91, -0.36, 0.786), (-0.134, -0.012, 0.023), 0.338),
    "side": ((-0.91, -0.36, 0.786), (0.146, -0.024, 0.045), 0.307),
    "comb": ((-0.789, -0.347, 0.789), (0.102, -0.102, 0.094), 0.498),
    "five": ((-0.91, -0.360, 0.78), (0.125, -0.060, 0.068), 0.35),
    "fiver": ((-0.91, -0.360, 0.78), (-0.115, -0.054, 0.058), 0.38),
    "palm": ((-0.91, -0.360, 0.797), (0.132, -0.033, 0.050), 0.52),
    "end": ((-0.91, -0.360, 0.782), (0.147, 0.001, 0.026), 0.316),
    "ends": ((-0.91, -0.360, 0.782), (-0.136, -0.008, 0.033), 0.303),
    "fivefront": ((-0.91, -0.360, 0.784), (0.064, -0.124, 0.047), 0.367),
    "up": ((-0.91, -0.360, 0.787), (0.060, -0.04, 0.111), 0.435),
    "row": ((0.60245, -0.347, 0.777), (0.016, -0.138, 0.218), 0.344),
    "rowtop": ((0.60245, -0.347, 0.777), (0.0, -0.062, 0.222), 0.345),
    "route": ((-0.86, -0.339, 0.803), (0.039, -0.194, 0.162), 0.561),
    "drycrop": ("dip_carrier", (0.113, -0.177, 0.099), 0.365, 0.02),
    "last": ("substrate", (0.018, -0.053, 0.063), 0.48, 0.002),
}


class Camera:
    def __init__(self, data, w=W, h=VIEW):
        self.run = data
        r = data.r
        self.env = make_line(
            batch_size=data.n,
            render_backend="cpu",
            render_mode="rgb_array",
            human_render_camera_configs={"overview": {"width": w, "height": h}},
        )
        self.env.reset(seed=r["seed"], options={"stock_slot": r["stock_slot"]})
        self.base = self.env.unwrapped
        samples = [Sample(a["stock"], a["groove"], a["output"]) for a in r["samples"]]
        self.batch = Batch(self.base, samples)
        self.uv = self.base.stations[1].chem["uv"]
        self.cam = self.base.scene.human_render_cameras["overview"].camera
        self.keys = {k.removeprefix("station0_").removeprefix("station1_"): k for k in data.actors}
        self.last = None
        self.shapes = r["slices"]
        self.phase = r["film_phases"]

    def view(self, step, view):
        b = self.run
        if not 0 <= step <= b.t:
            raise ValueError(f"Unknown step {step}")
        i = max(0, step - 1)
        if step != self.last:
            row = torch.from_numpy(b.state[step : step + 1].copy())
            self.base.set_state_dict(
                {
                    k: {name: row[:, lo:hi] for name, (lo, hi) in items.items()}
                    for k, items in self.shapes.items()
                }
            )
            for j, vis in enumerate(self.batch.visuals):
                vis.sync(self.phase[b.d["film"][i, j]] if step else "bare")
            self.uv["lights"].sync(
                bool(b.flags["uv_power"][i]),
                int(b.values["uv_minutes"][i]),
                bool(b.flags["state.uv_running"][i]),
            )
            self.last = step
        centre, delta, fov, *z = VIEWS[view] if isinstance(view, str) else view
        if centre == "substrate":
            centre = b.glass[b.d["sample"][i]][step, :3]
        elif isinstance(centre, str):
            centre = b.actors[self.keys[centre]][step, :3]
        target = np.array(centre, dtype=float, copy=True)
        if z:
            target[2] += z[0]
        self.cam.set_local_pose(sapien_utils.look_at(target + delta, target).sp)
        self.cam.set_fovy(fov)
        return Image.fromarray(array(self.env.render())[0])

    def close(self):
        self.env.close()


def rack_caption(items):
    """Describe the occupied grooves, independent of the spacing of the comb."""
    grooves = [item["groove"] for item in items]
    gaps = {b - a for a, b in zip(grooves[:-1], grooves[1:], strict=True)}
    if gaps == {1}:
        return f"{len(items)} 片分别插在相邻槽中，槽距 3.8 mm，玻片可独立移动"
    slots = "、".join(str(k) for k in grooves)
    if gaps == {2}:
        return f"{len(items)} 片隔槽插放在第 {slots} 槽，公称片中心距 7.6 mm"
    return f"{len(items)} 片分别放入第 {slots} 槽，玻片可独立移动"


def schedule(run, audit, *, partial_preview=False):
    """Camera cuts and integer strides. Cover the whole trajectory in order."""
    if not partial_preview and (
        not run.r["success"] or run.t != audit["steps"] or not audit["success"]
    ):
        raise ValueError("Main footage needs a completed, audited run")
    n = run.n
    segments = {(s["stage"], s["sample"], s["operation"]): s for s in run.segments}
    records = []
    at = 0
    stage, i = "insert", n - 1
    title = "逐片装架"

    def edge(op, u=0.0):
        a = segments[(stage, i, op)]
        return round(a["first"] - 1 + u * (a["last"] - a["first"] + 1))

    def cut(end, view, rate, caption):
        nonlocal at
        if end <= at or end > run.t:
            raise ValueError((stage, i, title, caption, at, end))
        # Keep even brief moves readable; use only captured control samples.
        # A 24-step release lasts 1.2 seconds at its native rate.
        target_frames = min(54, max(26, round(8 + 1.25 * len(caption))))
        rate = min(rate, max(1, (end - at) // target_frames))
        records.append(
            dict(
                start=at + 1,
                end=end,
                view=view,
                rate=rate,
                caption=caption,
                title=title,
                stage=stage,
                sample=i,
            )
        )
        at = end

    # Distinguish sparse jobs as soon as playback begins.
    grooves = [item["groove"] for item in run.r["samples"]]
    grouped = all(a + 1 == b for a, b in zip(grooves, grooves[1:]))
    introduction = f"两张实验台，四只机械臂。取 {n} 片竖放的玻片，共用一次清洗和烘干"
    if not grouped:
        slots = "、".join(str(k) for k in grooves)
        introduction = f"{n} 片共用一次清洗和烘干    ·    依次从第 {slots} 槽取出"

    cuts = {x["stock"]: x for x in audit["clearances"] if x["operation"] == "load_carrier"}
    for i in reversed(range(n)):
        item = run.r["samples"][i]
        slot, idx = item["stock"], item["groove"]
        a, b = edge("load_carrier"), edge("load_carrier", 1)
        hold = np.flatnonzero(run.d["carrying"][a:b] == 1) + a + 1
        if i == n - 1:
            cut(
                int(hold[0]) - 38,
                "birds",
                4,
                introduction,
            )
        cut(
            int(hold[0]) + 19,
            "stock",
            3 if i == n - 1 else 8,
            f"从储片架取出 {slot}，夹爪只夹玻片两侧",
        )
        cut(
            int(hold[-1]) - 32,
            "armtip",
            5 if i == n - 1 else 8,
            f"{slot}   /   25 × 25 × 2 mm，沿竖直方向离开储片架",
        )
        stop = min(b, int(hold[-1]) + 28)
        gap = cuts[slot]["pad_rack"]
        cut(
            stop,
            "fivefront" if i == n - 1 else "fiver",
            3,
            f"放入圆架第 {idx} 槽"
            + (
                f"    ·    本次入槽时，指垫与架上邻片最小间隙 {gap['mm']:.2f} mm"
                if gap
                else "    ·    从靠近提杆的一端开始装片"
            ),
        )
        if i:
            cut(b, "route", 6, f"松开夹爪，圆架已装 {n - i} / {n} 片")
    stage, i = "treat", 0
    cut(edge("load_beaker", 0.17), "five", 4, rack_caption(run.r["samples"]))
    title = "整架入杯"
    cut(edge("load_beaker", 0.63), "lift", 8, "夹住提杆，整架提过烧杯口")
    cut(edge("load_beaker", 0.875), "lower", 5, "将装有玻片的圆架放入 500 mL 高型烧杯")
    depth = audit["pre_treatment"]["min_depth_mm"]
    cut(
        edge("load_cleaner", 0.11),
        "water",
        6,
        f"杯内预装 300 mL 去离子水。按静态液面计算，玻片顶端浸没至少 {depth:.1f} mm",
    )
    title = "整杯超声清洗"
    cut(edge("load_cleaner", 0.40), "vessel", 6, "松开提杆，改夹烧杯外壁")
    cut(edge("start_cleaning"), "entry", 10, "将整只烧杯放入 Elmasonic S60H 的网篮")
    start = int(np.flatnonzero(run.flags["state.running"] & (run.d["stage"] == "treat"))[0]) + 1
    cut(start - 65, "nest", 9, "烧杯坐稳。杯内是去离子水，杯外是耦合水浴")
    cut(start + 8, "push", 3, "按下清洗机启动键")
    cut(edge("return_beaker", 0.12), "seated", 11, "整批共用一次超声循环，声场和清洗效果未建模")
    title = "取出烧杯和玻片架"
    cut(edge("return_beaker", 0.68), "entry", 9, "先把整只烧杯提出水浴，玻片架留在杯中")
    cut(edge("remove_rack", 0.15), "vessel", 8, "将烧杯放稳在台面上，松开杯壁")
    cut(edge("remove_rack", 0.60), "lower", 6, "重新夹持提杆，从烧杯中提出整架玻片")
    cut(edge("clear_wash"), "hand", 7, "提起后转移到交接位")
    cut(edge("stage_rack", 0.5), "transit", 15, "切换到烘箱侧机械臂，接手同一个玻片架")
    cut(edge("open_dryer"), "hand", 9, "将整架移到箱门侧面")
    title = "整架烘干"
    cut(edge("open_dryer", 0.54), "doorc", 10, "机械臂夹住 BINDER FD 56 的把手，沿铰链开门")
    cut(edge("load_dryer"), "washroom", 15, "绕开打开的门扇，接近提杆")
    cut(edge("load_dryer", 0.46), "hand", 7, "夹住提杆，抬高至搁架高度")
    cut(edge("load_dryer", 0.68), "slot_l", 4, "整架送入箱内")
    cut(edge("close_dryer", 0.1), "seat_detail", 7, "圆盘落在固定搁架上，机械臂松爪退出")
    cut(edge("close_dryer", 0.66), "heat", 14, "玻片保持直立，烧杯留在清洗区")
    cut(edge("dry_substrate"), "doorc", 7, "机械臂合上箱门")
    cut(edge("reopen_dryer"), "oven", 4, "整批计时烘干，设定 60 °C，保温时间按仿真时钟压缩")
    title = "整架出箱"
    cut(edge("reopen_dryer", 0.55), "doorc", 9, "保温完成后，抓住把手再次开门")
    cut(edge("unload_dryer", 0.40), "shelf", 12, "从下层搁架上提起玻片架")
    cut(edge("unload_dryer", 0.63), "slot_l", 4, "整架退出烘箱")
    cut(edge("park_dryer", 0.1), "hand", 7, "在箱外放稳整架")
    cut(edge("park_dryer", 0.66), "washroom", 16, "机械臂绕开玻片架，再次接近门把手")
    cut(edge("return_dry_rack"), "doorc", 7, "合上空烘箱的门")
    cut(edge("return_dry_rack", 0.8), "hand", 13, "抓住提杆，整架送回交接位")
    cut(edge("present_dry_rack", 0.76), "lift", 14, "换臂夹持，将玻片架放回取片位")
    cut(edge("present_dry_rack", 1), "drycrop", 5, f"{n} 片已一起烘干，接下来从外侧逐片处理")

    pickrows = {a["stock"]: a for a in audit["clearances"] if a["stage"] == "pick"}
    for i, cycle in enumerate(audit["cycles"]):
        stage = "pick"
        slot = cycle["stock"]
        title = "从外侧逐片取出"
        if i:
            cut(
                edge("retrieve_carrier"),
                "rackfull",
                14,
                f"第 {i + 1} 片    /    圆架还剩 {n - i} 片，回到取片位",
            )
        a, b = edge("retrieve_carrier"), edge("retrieve_carrier", 1)
        grab = int(np.flatnonzero(run.d["carrying"][a:b] == 1)[0]) + a + 1
        lift = grab + 39
        cut(
            grab - 46,
            "five" if i % 2 == 0 else "fiver",
            6 if i == 0 else 10,
            f"对准第 {cycle['groove']} 槽的 {slot}。从已腾空的一侧接近",
        )
        gap = pickrows[slot]["pad_rack"]
        cut(
            lift,
            "onedge" if i % 2 == 0 else "side",
            2,
            f"提取 {slot}"
            + (
                f"    ·    指垫到架上邻片 {gap['neighbor']} 的最小间隙 {gap['mm']:.2f} mm"
                if gap
                else "    ·    最后一片，架上已无邻片"
            ),
        )
        cut(
            edge("retrieve_carrier", 0.77),
            "turn",
            6 if not i else 13,
            "提离槽口，再翻转至待涂面朝上",
        )
        cut(
            edge("clear_cassette", 1),
            "seam",
            8 if not i else 16,
            f"将 {slot} 放在交接盘上，腾出装片通道",
        )
        stage = "coat"
        title = "紫外臭氧处理"
        ev = cycle["events"]
        if i == 0:
            cut(edge("load_uv", 0.12), "gate", 9, "握住 Novascan PSD-UV4 的把手，断电开盖")
            cut(edge("load_uv", 0.49), "seam", 5, "从交接盘夹取同一片玻璃")
            cut(edge("load_uv", 0.78), "transition", 5, "从上方送入打开的处理舱")
            cut(edge("close_uv", 0.2), "stage", 6, "平放在舱内样品台中央，退出夹爪")
            cut(edge("uv_power_on"), "gate", 6, "用把手合盖，确认联锁闭合")
            cut(edge("uv_power_on", 0.61), "over", 9, "绕到机背，接近电源开关")
            cut(edge("uv_time"), "power", 4, "拨动背面主电源")
            cut(edge("uv_time", 0.6), "gate", 8, "回到仪器正面，盖子保持关闭")
            cut(edge("uv_start"), "key", 4, "按 TIME 选择 15 分钟档")
            cut(edge("uv_expose"), "key", 3, "按下 START / STOP，运行灯点亮")
            cut(ev["uv_complete"], "panel", 8, "闭盖处理    ·    15 分钟档映射为 15 仿真秒")
            cut(ev["uv_standby"], "panel", 4, "运行灯熄灭，继续闭盖等待 5 仿真秒")
            cut(edge("uv_power_off", 0.48), "over", 10, "等待结束，返回机背")
            cut(edge("uv_power_off", 0.71), "power", 4, "切断主电源")
            cut(edge("handover"), "gate", 10, "确认断电后再打开上盖")
        else:
            cut(edge("load_uv", 0.33), "gate", 22, f"为 {slot} 单独打开臭氧仪上盖")
            cut(edge("load_uv", 0.72), "transition", 12, "从交接盘取片送入处理舱")
            cut(edge("close_uv", 0.15), "stage", 9, "放至样品台，撤出夹爪")
            cut(edge("uv_power_on", 0.6), "gate", 20, "合盖后转至机背")
            cut(edge("uv_time"), "power", 9, "拨动主电源")
            cut(edge("uv_start", 0.9), "key", 15, "设置计时并按下启动键")
            cut(ev["uv_standby"], "panel", 14, "闭盖处理并等待，计时已压缩")
            cut(edge("reopen_uv"), "over", 22, "处理结束后拨回主电源")
            cut(edge("handover"), "gate", 15, "打开上盖，准备取片")
        title = "转至旋涂仪"
        cut(edge("handover", 0.43), "stage", 6 if not i else 11, "从样品台取出处理后的玻片")
        cut(edge("handover", 0.73), "transition", 6 if not i else 11, "将玻片移向旋涂区")
        cut(edge("park_uv"), "buffer", 5 if not i else 9, "放在双臂交接位")
        lid = (
            "approach_open_chuck" if ("coat", i, "approach_open_chuck") in segments else "raise_lid"
        )
        cut(edge(lid), "gate", 10 if not i else 17, "机械臂合上空舱上盖")
        cut(
            edge("load_substrate", 0.18),
            "spin",
            8 if not i else 14,
            "旋涂仪在上一次取片后保持开盖"
            if lid != "raise_lid"
            else "夹住把手，抬起 Ossila 旋涂仪的透明盖",
        )
        cut(edge("load_substrate", 0.56), "buffer", 6 if not i else 12, "旋涂臂接手，侧边夹持玻片")
        cut(
            edge("load_substrate", 0.76),
            "transition",
            5 if not i else 10,
            "保持水平，越过旋涂腔边缘",
        )
        cut(
            edge("grasp_pipette"),
            "chuck",
            6 if not i else 10,
            "按照托座实际停止角放入玻片，松爪后检查位置",
        )
        title = "移液与加样"
        cut(
            edge("press_first_stop_in_air", 0.5),
            "dosage",
            9 if not i else 15,
            "握住手动移液器，移至前驱液上方",
        )
        cut(
            edge("immerse_pressed_tip"),
            "plunger",
            3 if not i else 6,
            "另一只机械臂将柱塞按到第一停点",
        )
        cut(
            edge("position_over_glass"),
            "liquid",
            3 if not i else 6,
            "吸头浸入液面后松开柱塞，吸取一份前驱液",
        )
        cut(edge("position_over_glass", 0.74), "spin", 6 if not i else 10, "移到玻片正上方")
        cut(
            edge("clear_dispense_area", 0.4),
            "tip",
            3 if not i else 5,
            "按下柱塞排液，橙色液滴表示已加样",
        )
        cut(edge("lower_lid"), "dosage", 10 if not i else 17, "抬高吸头，将移液器送回支架")
        title = "旋涂"
        cut(edge("start_spin"), "spin", 9 if not i else 16, "合上透明盖，检查盖合联锁")
        cut(ev["running"] + 1, "front", 5 if not i else 10, "机械臂按下旋涂仪启动键")
        cut(edge("reopen_lid"), "spinner", 1, "玻片跟随托座旋转，湿膜用颜色变化表示")
        cut(edge("transfer_to_plate"), "spin", 9 if not i else 16, "托座停稳后再次开盖")
        title = "薄膜干燥与退火"
        cut(
            edge("transfer_to_plate", 0.31),
            "wet",
            6 if not i else 10,
            "再次夹住两侧，避免触及涂布面",
        )
        cut(
            edge("transfer_to_plate", 0.75), "plate", 6 if not i else 12, "转移湿膜玻片到预热的热台"
        )
        cut(cycle["dry_at"], "anneal", 5 if not i else 10, "放稳后撤离夹爪，在热台上干燥")
        cut(
            edge("retrieve_substrate", 0.17),
            "plate",
            3 if not i else 5,
            "退火完成，深色表示模拟成膜状态",
        )
        title = "成品归位"
        cut(
            edge("retrieve_substrate", 0.61),
            "plate",
            6 if not i else 10,
            "夹起成膜玻片，膜面始终朝上",
        )
        cut(
            cycle["cool_first"] - 1,
            "outbox",
            5 if not i else 8,
            f"把 {slot} 放到成品盘 {cycle['output']} 位，单独冷却",
        )
        park = (stage, i, "park_coating") in segments
        cut(
            edge("park_coating") if park else cycle["last"],
            "rowtop",
            1 if i == n - 1 else 2,
            (
                f"{n} 片模拟钙钛矿薄膜分别留在玻璃基底上。颜色不代表实测膜质"
                if i == n - 1
                else f"{slot} 已退火，留在 {cycle['output']} 位冷却"
            ),
        )
        if park:
            cut(cycle["last"], "birds", 10, "旋涂区两臂先撤回，给下一片留出通道")
    if at != run.t:
        raise ValueError("incomplete footage")
    return records


def text(d, xy, string, size, fill=WHITE, *, anchor="lm", bold=False, limit=None):
    while limit is not None and d.textlength(string, font=font(size, bold)) > limit and size > 15:
        size -= 1
    d.text(xy, string, font=font(size, bold), fill=fill, anchor=anchor)


def clock_time(seconds):
    t = int(seconds)
    return f"{t // 60:02d}:{t % 60:02d}"


def label(run, step, shot, picture):
    """Labels use current identity and actual phase, with no future status painted in."""
    tile = Image.new("RGB", (W, H), BG)
    tile.paste(picture, (0, TOP))
    d = ImageDraw.Draw(tile)
    i = shot["sample"]
    item = run.r["samples"][i]
    stage = shot["stage"]
    if stage == "treat":
        eyebrow = f"整批    {run.n} 片"
    elif stage == "insert":
        eyebrow = f"装架    {run.n - i} / {run.n}"
    else:
        eyebrow = f"单片    {i + 1} / {run.n}"
    text(d, (30, 36), eyebrow, 25, ACCENT, bold=True)
    d.line((191, 21, 191, 53), fill="#466276", width=2)
    text(d, (223, 35), shot["title"], 31, bold=True)
    if stage != "treat":
        subtitle = f"储片 {item['stock']}    /    圆架 {item['groove']:02d} 槽    /    成品 {item['output']}"
    else:
        subtitle = "整架清洗    /    整架烘干"
    text(d, (W - 29, 35), subtitle, 23, MUTED, anchor="rm")
    d.rectangle((0, TOP - 4, W - 1, TOP - 1), fill="#315065")
    d.rectangle((0, TOP - 4, round((W - 1) * step / run.t), TOP - 1), fill=ACCENT)
    text(d, (30, TOP + VIEW + 29), shot["caption"], 26, limit=W - 60, bold=True)
    y = H - 29
    text(d, (30, y), "钙钛矿薄膜制备仿真", 19, MUTED, bold=True)
    text(d, (250, y), f"控制步  {step:05d} / {run.t:05d}", 19, MUTED)
    text(d, (507, y), f"仿真时间  {clock_time(step / HZ)}", 19, MUTED)
    text(d, (710, y), f"{shot['rate']}×" if shot["rate"] else "定格", 20, ORANGE, bold=True)
    start = W - 33 - 121 * run.n
    for j, loc in enumerate(run.r["samples"]):
        pos = start + 121 * j
        finished = step and (run.d["film"][step - 1, j] == 4)
        label = (
            loc["stock"]
            + "  "
            + (
                "成膜"
                if finished
                else (
                    "湿膜"
                    if step and run.d["film"][step - 1, j] == 2
                    else "干膜"
                    if step and run.d["film"][step - 1, j] == 3
                    else "加样"
                    if step and run.d["film"][step - 1, j] == 1
                    else "玻片"
                )
            )
        )
        color = ACCENT if finished else ORANGE if stage != "treat" and i == j else MUTED
        d.ellipse((pos, y - 4, pos + 9, y + 5), fill=color)
        text(d, (pos + 19, y), label, 18, color, bold=True)
    return tile


def samples(shot):
    """Keep the last sample of each shot, including the final physical state."""
    first = shot["end"] - ((shot["end"] - shot["start"]) // shot["rate"]) * shot["rate"]
    regular = range(first, shot["end"] + 1, shot["rate"])
    return [0, *regular] if shot["start"] == 1 else regular


class Encoder:
    def __init__(self, dest, w=W, h=H, rate=HZ):
        self.count = 0
        self.dest = Path(dest)
        if self.dest.exists():
            raise FileExistsError(dest)
        self.proc = subprocess.Popen(
            [
                imageio_ffmpeg.get_ffmpeg_exe(),
                "-nostdin",
                "-loglevel",
                "error",
                "-n",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                f"{w}x{h}",
                "-r",
                str(rate),
                "-i",
                "pipe:0",
                "-an",
                "-c:v",
                "libx264",
                "-crf",
                "16",
                "-preset",
                "fast",
                "-threads",
                "3",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(dest),
            ],
            stdin=subprocess.PIPE,
        )
        self.size = w, h
        self.rate = rate

    def add(self, pic, frames=1):
        if pic.size != self.size:
            raise ValueError("incorrect video frame shape")
        raw = (pic if pic.mode == "RGB" else pic.convert("RGB")).tobytes()
        for _ in range(frames):
            self.proc.stdin.write(raw)
            self.count += 1

    def close(self):
        self.proc.stdin.close()
        if self.proc.wait():
            raise RuntimeError(f"Encoding failed {self.dest}")
        print(
            f"{self.dest.name} {self.count} frames {self.count / self.rate:.2f} s at {self.rate} fps"
        )


def storyboard(shots):
    current = 0
    records = []
    for shot in shots:
        total = len(samples(shot))
        records.append(dict(**shot, frame=current, frames=total, seconds=current / HZ))
        current += total
    return records


def original_frame(run, step, item, picture):
    """A 960 x 540 proof frame. One source control sample per video frame."""
    tile = Image.new("RGB", (960, 540), BG)
    tile.paste(picture, (0, 50))
    d = ImageDraw.Draw(tile)
    i = item["sample"]
    slot = run.r["samples"][i]["stock"]
    key = (
        f"整批共 {run.n} 片"
        if item["stage"] == "treat"
        else f"装架  {slot}"
        if item["stage"] == "insert"
        else f"第 {i + 1} / {run.n} 片   {slot}"
    )
    text(d, (21, 23), key, 18, ACCENT, bold=True)
    text(d, (198, 23), item["title"], 21, WHITE, bold=True)
    if item["stage"] != "treat":
        route = run.r["samples"][i]
        text(
            d,
            (436, 24),
            f"圆架 {route['groove']:02d} 槽   /   成品 {route['output']}",
            16,
            MUTED,
        )
    text(d, (940, 23), f"第 {step:05d} / {run.t:05d} 步     1×", 17, MUTED, anchor="rm")
    d.rectangle((0, 47, round(959 * step / run.t), 49), fill=ACCENT)
    text(d, (21, 489), item["caption"], 17, WHITE, limit=912)
    text(
        d,
        (21, 520),
        "钙钛矿薄膜制备仿真     /     20 Hz 原始控制步     /     工艺计时已压缩",
        14,
        MUTED,
    )
    text(d, (940, 520), f"仿真时钟  {step / 20:.2f} s", 15, MUTED, anchor="rm")
    return tile


def encode(run, records, output, *, realtime=False):
    if realtime:
        camera = Camera(run, 960, 420)
        writer = Encoder(output, 960, 540)
    else:
        camera = Camera(run)
        writer = Encoder(output)
    try:
        for item in records:
            print(item["frame"], item["start"], item["view"], item["title"], flush=True)
            for step in samples(item):
                picture = camera.view(step, item["view"])
                if realtime:
                    writer.add(original_frame(run, step, item, picture))
                else:
                    writer.add(label(run, step, item, picture))
        if not realtime and records[-1]["end"] == run.t:
            # Hold the final recorded view for inspection, with the time base explicit.
            last = dict(records[-1], title="成品盘  ·  末帧停留", rate=0)
            writer.add(label(run, run.t, last, picture), HZ * 3)
    finally:
        writer.close()
        camera.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--timeline", type=Path)
    parser.add_argument(
        "--realtime", action="store_true", help="All source control samples at 20 Hz"
    )
    parser.add_argument(
        "--shots",
        type=int,
        nargs=2,
        metavar=("FIRST", "STOP"),
        help="Render only one range of shots for parallel processing (zero based)",
    )
    parser.add_argument("--frame", type=int, help="Render a particular recorded state only")
    parser.add_argument("--view", choices=sorted(VIEWS))
    parser.add_argument(
        "--raw", action="store_true", help="Do not add the caption to a requested still"
    )
    args = parser.parse_args()
    data = Run(args.folder)
    info = json.loads((args.folder / "audit.json").read_text())
    shots = schedule(data, info)
    if args.realtime:
        shots = [dict(shot, rate=1) for shot in shots]
    records = storyboard(shots)
    if args.timeline:
        args.timeline.write_text(json.dumps(records, ensure_ascii=False, indent=2) + "\n")
    if args.output and args.frame is not None:
        camera = Camera(data)
        try:
            ix = args.frame
            row = next(x for x in records if x["start"] <= max(1, ix) <= x["end"])
            pic = camera.view(ix, args.view or row["view"])
            if not args.raw:
                pic = label(data, ix, row, pic)
            pic.save(args.output)
        finally:
            camera.close()
    elif args.output:
        encode(
            data,
            records[slice(*args.shots)] if args.shots else records,
            args.output,
            realtime=args.realtime,
        )
    elif not args.timeline:
        parser.error("Specify --output and/or --timeline")


if __name__ == "__main__":
    main()
