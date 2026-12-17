"""Render a trusted, local, connected rack/UV film trace. No simulation re-stepping.

Only camera framing and captions are selected here. All rigid bodies, the
moving glass and the hinge, switch and key states come from the recorded run.
"""

from __future__ import annotations

import argparse
import json
import pickle
import subprocess
from pathlib import Path
from functools import lru_cache
from itertools import groupby

import imageio_ffmpeg
import numpy as np
from mani_skill.utils import sapien_utils
from PIL import Image, ImageDraw, ImageFont

from sci_sim.env import array
from sci_sim.film import make_line

W, H, TOP, VIEW = 1280, 720, 66, 586
HZ = 20
# Camera centres are world positions or actors. Only actor-relative close-ups move.
VIEWS = {
    "birds": ((-0.688, -0.14, 0.945), (0.01, -0.685, 2.33), 0.756),
    "groove": ((-0.91, -0.36, 0.782), (-0.058, -0.104, 0.066), 0.424),
    "lift": ("dip_carrier", (-0.095, -0.188, 0.113), 0.887, 0.075),
    "lower": ((-1.048, -0.353, 0.907), (-0.148, -0.288, 0.157), 0.872),
    "entry": ("di_beaker_500", (-0.134, -0.249, 0.177), 0.79, 0.080),
    "seated": ((-1.148, -0.092, 1.010), (0.108, -0.234, 0.187), 0.861),
    "seat_detail": ((-1.775, 0.075, 0.952), (0.041, -0.33, 0.078), 0.457),
    "exit_detail": ((-1.775, -0.14, 0.99), (-0.178, -0.356, 0.079), 0.739),
    "gate_detail": ((-0.287, -0.222, 0.946), (0.382, -0.427, 0.25), 0.79),
    "nest": ((-1.148, -0.092, 1.049), (0.105, -0.132, 0.346), 0.555),
    "transit": ((-1.33, -0.326, 0.941), (0.063, -0.249, 0.494), 0.625),
    "hand": ("dip_carrier", (0.113, -0.176, 0.104), 0.996, 0.096),
    "threshold": ((-1.762, -0.083, 0.987), (-0.184, -0.39, 0.104), 0.666),
    "heat": ((-1.726, -0.033, 0.988), (-0.223, -0.572, 0.268), 0.762),
    "washroom": ((-1.536, -0.18, 0.957), (-0.457, -0.421, 1.184), 0.718),
    "frontoven": ((-1.733, -0.125, 1.034), (0.011, -0.522, 0.319), 0.875),
    "transition": ("substrate", (0.085, -0.183, 0.093), 0.583),
    "gate": ((-0.278, -0.214, 0.946), (0.452, -0.397, 0.169), 0.919),
    "rackfull": ((-0.91, -0.356, 0.829), (0.022, -0.184, 0.168), 0.644),
    "tip": ((0.515, -0.11, 0.884), (0.074, -0.119, 0.055), 0.482),
    "liquid": ("precursor", (-0.065, -0.104, 0.091), 0.603, 0.037),
    "plunger": ((0.264, -0.269, 1.105), (0.125, 0.162, 0.043), 0.573),
    "finish": ((0.604, -0.348, 0.788), (0.107, -0.139, 0.123), 0.566),
    "stock": ((-0.789, -0.344, 0.782), (0.13, -0.115, 0.091), 0.37),
    "bare": ("substrate", (0.075, -0.129, 0.055), 0.50),
    "slot": ((-0.91, -0.359, 0.782), (0.049, -0.135, 0.101), 0.468),
    "water": ((-1.075, -0.353, 0.81), (0.056, -0.104, 0.271), 0.38),
    "vessel": ("di_beaker_500", (0.195, -0.253, 0.154), 0.704, 0.081),
    "push": ((-1.15, -0.195, 0.817), (0.224, -0.212, 0.042), 0.48),
    "oven": ((-1.682, -0.046, 0.993), (-0.581, -0.836, 0.441), 0.783),
    "shelf": ((-1.77, 0.048, 0.987), (-0.065, -0.426, 0.054), 0.580),
    "turn": ("substrate", (0.048, -0.121, 0.057), 0.629),
    "seam": ((-0.622, -0.322, 0.811), (0.115, -0.205, 0.157), 0.58),
    "panel": ((-0.367, -0.356, 0.814), (0.102, -0.196, 0.035), 0.402),
    "over": ((-0.287, -0.24, 0.962), (0.168, -0.036, 0.822), 0.642),
    "uv": ((-0.287, -0.224, 0.951), (-0.447, -0.537, 0.356), 0.725),
    "stage": ((-0.287, -0.206, 0.982), (-0.128, -0.227, 0.119), 0.535),
    "power": ((-0.169, -0.069, 0.851), (0.114, 0.184, 0.049), 0.378),
    "key": ((-0.374, -0.363, 0.813), (0.174, -0.151, 0.055), 0.44),
    "lights": ((-0.365, -0.356, 0.818), (0.022, -0.27, 0.187), 0.373),
    "buffer": ((0.12, -0.38, 0.784), (-0.114, -0.139, 0.109), 0.463),
    "spin": ((0.515, -0.105, 0.933), (0.446, -0.352, 0.277), 0.648),
    "chuck": ((0.515, -0.11, 0.858), (0.086, -0.123, 0.084), 0.551),
    "spinner": ((0.515, -0.11, 0.858), (0.036, -0.063, 0.239), 0.389),
    "front": ((0.515, -0.202, 0.873), (0.347, -0.291, 0.242), 0.511),
    "dosage": ((0.279, -0.309, 0.96), (0.379, -0.493, 0.159), 0.725),
    "wet": ("substrate", (0.018, -0.073, 0.042), 0.528, 0.003),
    "anneal": ((0.289, -0.023, 0.861), (-0.155, -0.17, 0.235), 0.504),
    "plate": ("substrate", (0.016, -0.072, 0.068), 0.497, 0.002),
    "done": ("substrate", (0.011, -0.052, 0.046), 0.536, 0.002),
}


class Run:
    def __init__(self, folder, w=W, h=VIEW):
        self.report = json.loads((folder / "report.json").read_text())
        if self.report.get("route") != "rack_uv" or not self.report["connected"]:
            raise ValueError("Expected a connected rack/UV run")
        with (folder / "trace.pkl").open("rb") as f:
            self.trace = pickle.load(f)
        self.env = make_line(
            render_backend="cpu",
            render_mode="rgb_array",
            film_obstacles=self.report.get("obstacles", {}).get("profile", "none"),
            human_render_camera_configs={"overview": {"width": w, "height": h}},
        )
        self.env.reset(seed=self.report["seed"], options={"stock_slot": self.report["stock_slot"]})
        self.base = self.env.unwrapped
        self.uv = self.base.stations[1].chem["uv"]
        self.cam = self.base.scene.human_render_cameras["overview"].camera
        self.actor_key = {
            k.removeprefix("station0_").removeprefix("station1_"): k
            for k in self.frames(0)[0]["state"]["actors"]
        }
        self.steps = [np.asarray([f["step"] for f in self.frames(i)]) for i in (0, 1)]
        self.total = int(sum(a[-1] for a in self.steps))
        self.last = None

    def frames(self, stage):
        return self.trace["stages"][stage]["frames"]

    def frame(self, stage, step):
        idx = int(np.searchsorted(self.steps[stage], step, side="right") - 1)
        return self.frames(stage)[max(idx, 0)]

    def pose(self, frame, key):
        return frame["state"]["actors"][self.actor_key[key]][0, :7].numpy().copy()

    def view(self, stage, step, view):
        frame = self.frame(stage, step)
        if self.last != (stage, frame["step"]):
            self.base.set_state_dict(frame["state"])
            self.base.stations[1].coating_visual.sync(frame["phase"])
            obs = frame.get("uv", {})
            self.uv["lights"].sync(
                "uv_power" in obs.get("signals", ()),
                obs.get("minutes", 0),
                "uv_running" in obs.get("events", ()),
            )
            self.last = (stage, frame["step"])
        centre, delta, fov, *z = VIEWS[view] if isinstance(view, str) else view
        target = (
            self.pose(frame, centre)[:3] if isinstance(centre, str) else np.asarray(centre)
        ).astype(float)
        if z:
            target[2] += z[0]
        self.cam.set_local_pose(sapien_utils.look_at(target + delta, target).sp)
        self.cam.set_fovy(fov)
        return Image.fromarray(array(self.env.render())[0])

    def close(self):
        self.env.close()


@lru_cache(None)
def font(size, strong=False):
    style = "Bold" if strong else "Regular"
    return ImageFont.truetype("NotoSansCJK-" + style + ".ttc", size, index=2)


CHAPTERS = (
    "立式装片",
    "整架入杯",
    "整杯超声清洗",
    "先取杯，再取架",
    "整架烘干",
    "出箱与取片",
    "装入紫外臭氧仪",
    "紫外臭氧处理",
    "转入旋涂仪",
    "双臂移液",
    "闭盖旋涂",
    "干燥、退火与回盘",
)
NAVY = "#0B1F30"
MINT = "#70E4CA"
SKY = "#B9D3DF"


def markers(stage):
    """Index the measured actions rather than assuming fixed keyframe numbers."""
    bounds = {}
    for op, group in groupby(stage["events"], lambda e: e["operation"]):
        if op in bounds:
            raise ValueError(f"Discontinuous operation {op}")
        bounds[op] = next(group)["step"]
    keys = list(bounds)
    bounds["end"] = stage["steps"] + 1

    def at(op, progress=0):
        if op.startswith("#"):
            return next(e["step"] for e in stage["events"] if e["phase"] == op[1:])
        if progress:
            i = keys.index(op)
            end = bounds[keys[i + 1]] if i + 1 < len(keys) else bounds["end"]
            return round(bounds[op] + progress * (end - bounds[op]))
        return bounds[op]

    return at


def storyboard(report):
    """Every frame belongs to a shot, including all non-grasping motions."""
    w, c = map(markers, report["stages"])
    slot = report["stock_slot"]
    start = 0
    shots = []

    def shot(section, stop, view, speed, caption):
        nonlocal start
        if stop <= start:
            raise ValueError(f"Invalid cut {view} {start} to {stop}")
        shots.append((section, start, stop, view, speed, caption))
        start = stop

    shot(
        1,
        w("load_carrier", 0.28),
        "birds",
        3,
        f"双台四臂连续仿真   ·   从 15 片立式玻片中取出 {slot}",
    )
    shot(1, w("load_carrier", 0.535), "stock", 2, "薄指片夹住玻片的两条侧边，向上提离梳槽")
    shot(1, w("load_carrier", 0.716), "bare", 2, "25 × 25 × 2 mm 玻片保持直立")
    shot(1, w("load_beaker", 0.05), "slot", 2, "将单片玻璃插入圆形玻片架，松开夹爪")
    shot(1, w("load_beaker", 0.26), "groove", 3, "圆盘有 13 道平行槽，本次装载 1 片")
    shot(2, w("load_beaker", 0.63), "lift", 5, "夹住偏置提杆，将整个玻片架提过杯沿")
    shot(2, w("load_beaker", 0.875), "lower", 3, "将玻片架降入 500 mL 高型烧杯")
    shot(2, w("load_cleaner", 0.10), "water", 3, "杯中预装 300 mL 去离子水，液面高于玻片上沿")
    shot(3, w("load_cleaner", 0.395), "vessel", 4, "松开提杆，改夹烧杯外壁")
    shot(3, w("start_cleaning"), "entry", 4, "连杯带架放进 Elmasonic S60H 槽内的网篮")
    shot(3, w("start_cleaning", 0.376), "nest", 8, "杯内为去离子水，杯外为耦合水浴。提杆伸出槽口")
    shot(3, w("#clean") + 17, "push", 3, "机械臂按下超声清洗机的启动键")
    shot(3, w("return_beaker", 0.09), "seated", 7, "计时清洗，网篮承托烧杯。声场与去污效果未建模")
    shot(4, w("return_beaker", 0.68), "entry", 4, "先从网篮中提起整只烧杯，架和玻片仍在杯内")
    shot(4, w("remove_rack", 0.12), "vessel", 4, "将烧杯放回台面，确认支撑后松爪")
    shot(4, w("remove_rack", 0.60), "lower", 4, "从杯口上方夹住提杆，单独提起玻片架")
    shot(4, w("clear_wash"), "hand", 4, "玻片保持竖立，烧杯留在原位")
    shot(4, w("stage_rack", 0.49), "transit", 10, "放稳玻片架，另一只机械臂接手")
    shot(4, w("open_dryer"), "hand", 5, "把整架移到烘箱前")
    shot(5, w("open_dryer", 0.51), "frontoven", 6, "夹住 BINDER FD 56 的门把手，沿铰链开门")
    shot(5, w("load_dryer"), "washroom", 12, "门保持打开，机械臂绕开门扇重新接近")
    shot(5, w("load_dryer", 0.47), "hand", 5, "横向夹住提杆，抬起带片的玻片架")
    shot(5, w("load_dryer", 0.63), "threshold", 2, "将整架送入箱内")
    shot(5, w("close_dryer", 0.17), "seat_detail", 5, "圆盘落在下层固定搁架上，松爪并退出")
    shot(5, w("close_dryer", 0.65), "heat", 10, "玻片在槽内直立，烧杯留在清洗区")
    shot(5, w("#dry_substrate"), "frontoven", 4, "夹爪带动箱门闭合")
    shot(
        5, w("reopen_dryer"), "frontoven", 5, "整架烘干   ·   预设 60 °C，升温和保温按仿真时钟计算"
    )
    shot(6, w("reopen_dryer", 0.51), "frontoven", 6, "烘干计时完成后重新开门")
    shot(6, w("unload_dryer", 0.12), "shelf", 11, "架仍在原搁架上，准备夹持提杆")
    shot(6, w("unload_dryer", 0.46), "shelf", 3, "抓稳玻片架，向上提离搁架")
    shot(6, w("unload_dryer", 0.59), "exit_detail", 3, "将带片的整架移出烘箱")
    shot(6, w("park_dryer", 0.16), "hand", 4, "在箱外放稳玻片架")
    shot(6, w("park_dryer", 0.66), "washroom", 12, "机械臂绕开玻片架，回到门把手处")
    shot(6, w("return_dry_rack"), "frontoven", 6, "合上空烘箱的门")
    shot(6, w("return_dry_rack", 0.72), "hand", 7, "抓住提杆，将整架送回交接区")
    shot(6, w("present_dry_rack", 0.15), "transit", 9, "放下玻片架，换臂继续转运")
    shot(6, w("retrieve_carrier"), "lift", 5, "把干燥后的整架送至取片位")
    shot(6, w("retrieve_carrier", 0.285), "rackfull", 5, "从上方对准圆架中的玻片")
    shot(6, w("retrieve_carrier", 0.50), "turn", 3, "夹住两侧，沿槽向上提取干燥玻片")
    shot(6, w("retrieve_carrier", 0.78), "turn", 3, "腕部转动约 90°，使待涂面朝上")
    shot(6, w("end"), "seam", 4, "放到两桌共用的交接盘上，清洗臂撤离")
    start = 0
    shot(7, c("open_uv", 0.37), "gate", 6, "Novascan PSD-UV4   ·   装片前主电源关闭")
    shot(7, c("load_uv", 0.19), "gate", 5, "夹住门把手，沿后侧铰链打开上盖")
    shot(7, c("load_uv", 0.55), "seam", 4, "从交接盘夹取同一片玻璃，未重置场景")
    shot(7, c("load_uv", 0.8), "transition", 3, "保持待涂面朝上，送至灯阵下方")
    shot(7, c("close_uv", 0.27), "stage", 4, "将玻片平放在预先调好的样品台中央，退出夹爪")
    shot(7, c("uv_power_on"), "gate", 5, "关上上盖，确认盖合联锁")
    shot(8, c("uv_power_on", 0.63), "over", 6, "绕至仪器后方，准备操作电源")
    shot(8, c("uv_time"), "power", 3, "拨动背面的主电源开关")
    shot(8, c("uv_time", 0.56), "gate", 8, "回到前面板，保持舱盖关闭")
    shot(8, c("uv_start"), "key", 3, "按 TIME 选择 15 分钟档位")
    shot(8, c("uv_expose"), "key", 2, "按 START / STOP 启动，运行灯点亮")
    shot(8, c("#uv_wait"), "panel", 5, "闭盖处理   ·   15 分钟档映射为 15 仿真秒")
    shot(8, c("#uv_power_off"), "panel", 3, "运行灯熄灭，继续闭盖等待 5 仿真秒")
    shot(8, c("uv_power_off", 0.49), "over", 9, "等待结束，机械臂再次绕至机背")
    shot(8, c("uv_power_off", 0.68), "power", 3, "将主电源拨回关闭位置")
    shot(8, c("reopen_uv"), "over", 7, "开关复位后，机械臂返回上盖把手")
    shot(8, c("handover"), "gate", 5, "确认断电后，打开处理舱")
    shot(9, c("handover", 0.47), "stage", 4, "夹住玻片两侧，提离臭氧仪样品台")
    shot(9, c("handover", 0.76), "transition", 3, "将已处理的玻片送往旋涂区")
    shot(9, c("park_uv"), "buffer", 3, "在双臂交接位放稳玻片")
    shot(9, c("raise_lid"), "gate", 8, "合上空的臭氧仪，留出移液操作空间")
    shot(9, c("load_substrate", 0.21), "spin", 6, "夹住 Ossila 旋涂仪把手，抬起透明盖")
    shot(9, c("load_substrate", 0.56), "buffer", 4, "另一只机械臂夹起处理后的玻片")
    shot(9, c("load_substrate", 0.79), "transition", 3, "保持水平，越过旋涂腔边缘")
    shot(9, c("grasp_pipette"), "chuck", 3, "玻片落入凹槽式托座，确认松爪后仍居中")
    shot(10, c("press_first_stop_in_air", 0.51), "dosage", 6, "握住手动移液器，移至前驱液烧杯上方")
    shot(10, c("immerse_pressed_tip"), "plunger", 2, "另一只机械臂将柱塞按至第一停点")
    shot(10, c("position_over_glass"), "liquid", 2, "浸入吸头，再释放柱塞吸取一份前驱液")
    shot(10, c("position_over_glass", 0.76), "spin", 3, "移至玻片中心上方")
    shot(10, c("clear_dispense_area", 0.30), "tip", 3, "按压柱塞并排液，橙色液滴标记已加样")
    shot(10, c("lower_lid"), "dosage", 7, "提起吸头，将移液器送回支架")
    shot(11, c("start_spin"), "spin", 6, "合上旋涂仪的透明盖")
    shot(11, c("#spin") + 6, "front", 3, "机械臂按下启动键，托座开始转动")
    shot(11, c("reopen_lid"), "spinner", 1, "玻片随托座转动，湿膜以状态变化表示")
    shot(11, c("transfer_to_plate"), "spin", 6, "托座停稳后，机械臂再次开盖")
    shot(11, c("transfer_to_plate", 0.31), "wet", 3, "湿膜覆盖玻片中央，边缘留有夹持区域")
    shot(12, c("transfer_to_plate", 0.75), "plate", 4, "从侧边夹持湿膜玻片，转到预热的热台上")
    shot(12, c("#anneal_film"), "anneal", 3, "放稳后撤离夹爪，热台接触干燥")
    shot(12, c("retrieve_substrate", 0.13), "plate", 2, "退火使膜层状态改变，颜色仅作示意")
    shot(12, c("retrieve_substrate", 0.60), "plate", 4, "从两侧夹起成膜玻片")
    shot(12, c("retrieve_substrate", 0.87), "finish", 3, "将玻片放入成品盘，膜层朝上")
    shot(12, c("end"), "done", 1, "冷却后得到玻片上的模拟钙钛矿薄膜   ·   未预测膜厚或器件性能")
    return shots


def frame_card(run, stage, tick, view, section, speed, caption):
    frame = run.frame(stage, tick)
    idx = frame["step"] + (run.steps[0][-1] if stage else 0)
    tile = Image.new("RGB", (W, H), NAVY)
    tile.paste(run.view(stage, tick, view), (0, TOP))
    d = ImageDraw.Draw(tile)
    d.text((30, 30), f"{section:02} / {len(CHAPTERS)}", font=font(23, True), fill=MINT, anchor="lm")
    d.text((154, 29), CHAPTERS[section - 1], font=font(31, True), fill="white", anchor="lm")
    d.text(
        (W - 30, 30),
        f"钙钛矿薄膜制备仿真    /    玻片 {run.report['stock_slot']}",
        font=font(22),
        fill=SKY,
        anchor="rm",
    )
    d.rectangle((0, TOP - 4, W, TOP - 1), fill="#29415A")
    d.rectangle((0, TOP - 4, round(W * idx / run.total), TOP - 1), fill=MINT)
    d.text((30, H - 37), caption, anchor="lm", font=font(24), fill="white")
    d.text(
        (W - 30, H - 37),
        f"仿真 {idx // 1200:02d}:{(idx // HZ) % 60:02d}    {speed}×",
        anchor="rm",
        font=font(21),
        fill=MINT,
    )
    return tile


def review(run, out, shots):
    # Montage for spotting occluded cameras at the beginning/middle/end of each shot.
    for base in range(0, len(shots), 12):
        rows = shots[base : base + 12]
        sheet = Image.new("RGB", (4 * 280, len(rows) * 154), NAVY)
        for row, (section, start, stop, view, _, _) in enumerate(rows):
            for col, at in enumerate((0.015, 0.34, 0.66, 0.975)):
                tick = int(start + at * (stop - start))
                pos = (280 * col, 154 * row)
                sheet.paste(run.view(int(section >= 7), tick, view), pos)
                ImageDraw.Draw(sheet).text(
                    (pos[0] + 5, pos[1] + 128),
                    f"{base + row + 1}   {view}   {tick}",
                    font=font(14),
                    fill="white",
                )
        sheet.save(out / f"review_{base // 12:02}.jpg", quality=93)


def stills(run, out):
    w, c = map(markers, run.report["stages"])
    cases = [
        (0, w("load_carrier", 0.5), "stock", "夹取立式玻片", "stock"),
        (0, w("load_beaker", 0.10), "slot", "单片直立插入圆架", "rack"),
        (0, w("load_cleaner", 0.02), "water", "整架浸入去离子水", "di_water"),
        (0, w("#clean"), "seated", "整杯放入超声清洗机", "beaker"),
        (0, w("return_beaker", 0.42), "entry", "清洗结束后取出整杯", "out"),
        (0, w("remove_rack", 0.521), "lower", "提起圆架，烧杯留在台面", "separate"),
        (0, w("close_dryer", 0.095), "seat_detail", "整架置于烘箱搁架", "oven"),
        (0, w("unload_dryer", 0.506), "exit_detail", "干燥后移出整架", "remove"),
        (0, w("retrieve_carrier", 0.52), "turn", "从干燥架提取单片", "dry_slide"),
        (1, c("open_uv", 0.89), "gate_detail", "机械臂打开臭氧仪", "uv_open"),
        (1, c("close_uv", 0.03), "stage", "玻片平放于样品台", "uv_stage"),
        (1, c("#uv_expose"), "key", "合盖通电后按键启动", "uv_start"),
        (1, c("#uv_wait") - 5, "panel", "运行灯与 15 分钟档", "uv_lamp"),
        (1, c("handover", 0.43), "stage", "等待、断电后取片", "uv_out"),
        (1, c("grasp_pipette", 0.02), "chuck", "放入旋涂仪托座", "chuck"),
        (1, c("clear_dispense_area", 0.10), "tip", "移液器完成滴液", "dose"),
        (1, c("transfer_to_plate", 0.06), "wet", "旋涂后的模拟湿膜", "wet"),
        (1, c("end") - 1, "done", "退火冷却后的模拟薄膜", "film"),
    ]
    shots = out / "stills"
    shots.mkdir(exist_ok=True)
    size = (560, 256)
    sheet = Image.new("RGB", (3 * size[0] + 64, 6 * 318 + 129), NAVY)
    draw = ImageDraw.Draw(sheet)
    draw.text(
        (18, 42),
        "钙钛矿薄膜制备    /    四臂连续仿真",
        font=font(35, True),
        fill="white",
        anchor="lm",
    )
    draw.text(
        (sheet.width - 22, 42),
        f"同一片玻璃   ·   {run.report['stock_slot']}   ·   25 × 25 mm",
        font=font(23),
        fill=MINT,
        anchor="rm",
    )
    for i, (stage, step, key, title, name) in enumerate(cases):
        pic = run.view(stage, step, key)
        pic.save(shots / f"{i + 1:02}_{name}.png")
        x = 16 + (i % 3) * (size[0] + 16)
        y = 88 + (i // 3) * 318
        sheet.paste(pic.resize(size, Image.Resampling.LANCZOS), (x, y))
        draw.text((x + 5, y + 277), f"{i + 1:02}", font=font(22, True), fill=MINT, anchor="lm")
        draw.text((x + 56, y + 277), title, font=font(23), fill="white", anchor="lm")
    draw.text(
        (18, sheet.height - 31),
        "ManiSkill / SAPIEN   ·   画面来自同一轮物理轨迹。水面和膜层外观为状态示意。",
        font=font(20),
        fill=SKY,
        anchor="lm",
    )
    sheet.save(out / "highlights.jpg", quality=94, subsampling=0)


def carrying_shots(report):
    """Seven uninterrupted edge carries. Include contact onset and release."""
    shots = []
    for stage, op, section, view, label in (
        (0, "load_carrier", 1, "turn", "从竖槽夹出一片，保持直立插入圆架"),
        (0, "retrieve_carrier", 6, "turn", "沿槽提出干玻片，转腕后放到交接盘"),
        (1, "load_uv", 7, "transition", "把干玻片放到紫外臭氧仪的样品台"),
        (1, "handover", 9, "transition", "从已断电的仪器取片，放入交接位"),
        (1, "load_substrate", 9, "transition", "将处理后的玻片放入旋涂仪托座"),
        (1, "transfer_to_plate", 12, "wet", "夹住两侧，转运湿膜"),
        (1, "retrieve_substrate", 12, "plate", "从热台取片，膜面朝上放入成品盘"),
    ):
        details = report["stages"][stage]
        record = details["handling"]["grips"][op]
        start = max(0, record["first_step"] - 18)
        stop = min(details["steps"] + 1, record["last_step"] + 19)
        shots.append((section, start, stop, view, 1, label))
    return shots


def movie(run, out, shots, realtime=False, stem=None):
    stem = stem or ("realtime" if realtime else "full_chain")
    partial = out / (stem + ".part.mp4")
    cmd = [
        imageio_ffmpeg.get_ffmpeg_exe(),
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-vcodec",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{W}x{H}",
        "-r",
        str(HZ),
        "-i",
        "-",
        "-an",
        "-vcodec",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-crf",
        "16",
        "-preset",
        "veryfast",
        "-threads",
        "3",
        "-movflags",
        "+faststart",
        str(partial),
    ]
    times = []
    count = 0
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as p:
        with p.stdin:
            for section, start, stop, view, speed, caption in shots:
                stage = int(section >= 7)
                if realtime:
                    speed = 1
                times.append(
                    dict(
                        video_s=count / HZ,
                        stage=stage,
                        step=start,
                        last=stop - 1,
                        speed=speed,
                        view=view,
                        chapter=CHAPTERS[section - 1],
                        caption=caption,
                    )
                )
                print(f"{count / HZ:7.2f}s  {stage}/{start:4d}  {view}   {caption}", flush=True)
                for t in range(start, stop, speed):
                    pic = frame_card(run, stage, t, view, section, speed, caption)
                    p.stdin.write(pic.tobytes())
                    count += 1
        if p.wait():
            raise RuntimeError("ffmpeg failed")
    partial.replace(out / (stem + ".mp4"))
    with (out / (stem + ".json")).open("w") as file:
        json.dump({"frames": count, "fps": HZ, "shots": times}, file, indent=2, ensure_ascii=False)
    print(f"{count} frames at {HZ} fps / {count / HZ:.2f} s")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, help="Trusted connected run with report.json and trace.pkl")
    p.add_argument("--output", type=Path)
    p.add_argument(
        "--movie", action="store_true", help="Continuous accelerated timeline with speed indicators"
    )
    p.add_argument(
        "--transfers", action="store_true", help="1x views of the seven bare-edge carries"
    )
    p.add_argument("--realtime", action="store_true", help="All control frames at 20 Hz")
    p.add_argument("--stills", action="store_true", help="Contact sheet and unannotated close-ups")
    p.add_argument("--review", action="store_true", help="Low-resolution camera previews")
    opts = p.parse_args()
    if not any((opts.stills, opts.review, opts.movie, opts.realtime, opts.transfers)):
        p.error("Choose --movie, --realtime, --transfers, --stills or --review")
    out = opts.output or opts.folder
    out.mkdir(parents=True, exist_ok=True)
    if opts.review and any((opts.stills, opts.movie, opts.realtime)):
        p.error("Run --review separately")
    run = Run(opts.folder, 280, 128) if opts.review else Run(opts.folder)
    try:
        from check_film import audit

        audit(run.report)
        if run.trace.get("route") != "rack_uv" or not run.trace.get("success"):
            raise ValueError("Incomplete or incompatible trace")
        shots = (
            carrying_shots(run.report) if opts.review and opts.transfers else storyboard(run.report)
        )
        if opts.review:
            review(run, out, shots)
            return
        from check_film_trace import inspect

        inspect(run.report, run.trace)
        if opts.stills:
            stills(run, out)
        if opts.movie:
            movie(run, out, shots)
        if opts.transfers:
            movie(run, out, carrying_shots(run.report), stem="grip_closeups")
        if opts.realtime:
            movie(run, out, shots, realtime=True)
    finally:
        run.close()


if __name__ == "__main__":
    main()
