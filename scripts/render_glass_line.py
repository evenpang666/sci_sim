"""Render an audited, local, stride-1 single-scene film run at 20 fps.

Uses the recorded rigid bodies, joint angles and process flags, without any
interpolation of the simulated state. Only the camera and captions are animated.
The input contains pickle data. Use only runs you have generated yourself.
"""

from __future__ import annotations

import argparse
import json
import math
import pickle
import subprocess
from dataclasses import dataclass
from functools import lru_cache
from itertools import groupby, pairwise
from pathlib import Path
from tempfile import TemporaryDirectory

import imageio_ffmpeg
import numpy as np
from check_film_trace import inspect
from mani_skill.utils import sapien_utils
from PIL import Image, ImageDraw, ImageFont

from sci_sim.env import array
from sci_sim.film import make_line
from sci_sim.film_visual import capture_film

W, H, TOP, VIEW_H = 1280, 720, 69, 590
FPS = 20
PARTS = ("wash", "oven", "load", "coat")
LABELS = ("清洗与交接", "箱内干燥", "上片与移液", "旋涂与热处理")
INK, TEAL, LIGHT = "#0a2130", "#77e4c5", "#cde1ea"
FILM = {"bare": "裸玻片", "dosed": "滴液", "wet": "湿膜", "dry": "干膜", "annealed": "退火膜"}
COATER = ([0.961, -0.457, 1.215], [0.515, -0.105, 0.944], 0.657)
PANEL = ([0.865, -0.502, 1.123], [0.515, -0.203, 0.87], 0.523)
OVEN = ([-0.683, -1.014, 1.529], [-0.332, -0.119, 1.003], 0.793)
SHELF = ([-0.362, -0.386, 1.031], [-0.356, 0.037, 0.933], 0.43)
SEAM = ([-0.688, 0.223, 1.621], [-0.689, -0.218, 0.936], 0.777)
BOTH = ([-0.577, 1.178, 3.128], [-0.7, -0.08, 0.957], 0.763)


@lru_cache(None)
def font(n, bold=False):
    name = "Bold" if bold else "Regular"
    return ImageFont.truetype(f"NotoSansCJK-{name}.ttc", n, index=2)


def label(image, x, y, text, n=21, color=LIGHT, bold=False, anchor="lm"):
    ImageDraw.Draw(image).text((x, y), text, font=font(n, bold), fill=color, anchor=anchor)


def wet_view(pose):
    # The custom gripper follows the actual stopping angle. Use that same
    # local frame for the close-up so that neither jaw obscures the other.
    delta = pose.to_transformation_matrix()[:3, :3] @ [0.019, -0.098, 0.074]
    return near(pose.p, delta, 0.454, 0.004)


def near(p, d, fov, z=0.0):
    point = np.asarray(p) + [0, 0, z]
    return (point + d, point, fov)


@dataclass
class Shot:
    part: str
    title: str
    note: str
    view: tuple | str
    speed: float
    steps: list[int]


def transfers(report):
    """All loaded steps in order, plus approach and release. No in-shot decimation."""
    names = (
        ("wash", "load_carrier", "原片盘 → 清洗篮"),
        ("wash", "retrieve_carrier", "清洗篮 → 共用盘"),
        ("oven", "load_dryer", "共用盘 → 箱内固定层架"),
        ("oven", "unload_dryer", "箱内固定层架 → 共用盘"),
        ("load", "handover", "共用盘 → 交接座"),
        ("load", "load_substrate", "交接座 → 旋涂托座"),
        ("coat", "transfer_to_plate", "湿膜取片 → 热台"),
        ("coat", "retrieve_substrate", "热台 → 成品盘"),
    )
    result = []
    for j, (part, operation, label_text) in enumerate(names, 1):
        stage = report["stages"][int(part != "wash")]
        grip = stage["handling"]["grips"][operation]
        a, b = grip["first_step"], grip["last_step"]
        steps = list(range(max(0, a - 26), min(stage["steps"], b + 32) + 1))
        result.append(Shot(part, f"{j:02d}    {label_text}", operation, "follow", 1, steps))
    return result


def sequence(part, st):
    """Cut on recorded events and grip windows. Every operation is covered."""
    out = []
    layout = st["layout_m"]
    events = st["events"]
    grips = st["handling"]["grips"]
    n = st["steps"] + 1
    # Preserve short sensor transitions and both ends of every grip even
    # when the adjacent travel is shown at higher speed.
    markers = {e["step"] for e in events}
    for grip_record in grips.values():
        markers.update([grip_record["first_step"], grip_record["last_step"]])

    def which(key, value, occurrence=0):
        indices = [
            e["step"]
            for j, e in enumerate(events)
            if e[key] == value and (not j or events[j - 1][key] != value)
        ]
        return indices[occurrence]

    def op(value, i=0):
        return which("operation", value, i)

    def phase(value):
        return which("phase", value)

    def grip(name):
        record = grips[name]
        return record["first_step"], record["last_step"]

    def hold(step, count, title, view, note):
        out.append(Shot(part, title, note, view, 0.0, [step] * count))

    def cut(end, speed, title, view, note):
        nonlocal start
        if start >= end or end > n:
            raise ValueError(f"Invalid shot {title!r} [{start}, {end})")
        ids = set(range(start, end, max(1, int(speed))))
        ids.update(i for i in markers if start <= i < end)
        ids.add(end - 1)
        ids = sorted(ids)
        if speed < 1:
            ids = [j for j in ids for _ in range(round(1 / speed))]
        out.append(Shot(part, title, note, view, speed, ids))
        start = end

    if part == "wash":
        start = 0
        org = np.asarray(st["origin_m"])

        def local(eye, target, angle):
            return (org + eye, org + target, angle)

        lid = local([-0.34, 0.66, 1.65], [-0.19, -0.17, 0.985], 0.67)
        bath = local([0.38, 0.59, 1.69], [0.22, -0.11, 1.00], 0.68)
        glass = local([0.617, 0.421, 1.465], [0.477, -0.231, 0.887], 0.609)
        ctl = local([0.253, -0.511, 0.986], [0, -0.24, 0.836], 0.601)
        first = grips["load_carrier"]
        tray = near(layout["source_rack"], [0.046, -0.178, 0.258], 0.458, 0.011)
        pinch = near(first["start_m"], [0.037, -0.08, 0.064], 0.422, 0.007)
        lift = near(first["start_m"], [0.034, -0.12, 0.042], 0.433, 0.015)
        basket = near(first["end_m"], [0.063, -0.116, 0.111], 0.592, 0.022)
        a, b = grip("load_carrier")
        c, d = grip("retrieve_carrier")
        slot = st["handling"]["input_slot"]
        hold(
            0,
            45,
            "钙钛矿薄膜制备    /    从裸玻片到带膜样品",
            BOTH,
            "两张实验台共用一处交接盘，全程跟踪同一块玻片",
        )
        hold(
            0,
            43,
            f"15 槽满盘    /    选取 {slot} 位",
            tray,
            "25 × 25 × 2 mm 方形玻片    ·    其余 14 片均为独立刚体",
        )
        cut(
            op("load_carrier"),
            7,
            "左臂提起清洗槽盖，移至左侧",
            lid,
            "Elmasonic S60H    /    槽内已备液，已预选清洗时间",
        )
        cut(a - 35, 5, "右臂对准原片盘", glass, "槽位由框架上的字母和数字标识，玻片上没有附加件")
        cut(
            a + 1,
            1,
            f"薄指片伸入 {slot} 两侧，夹住玻璃侧边",
            pinch,
            "PASCAL 公开指片模型    /    1 mm 厚，装在夹爪端",
        )
        cut(a + 9, 0.5, "垂直起片，避开周围玻片", lift, "双侧夹持，玻片上表面保持空闲")
        hold(
            a + 8,
            28,
            "指片随夹爪运动，裸玻片离开槽底",
            lift,
            "槽壁两侧留有进指缺口，中央区域用于沉积",
        )
        cut(b - 40, 3, "将玻片移至清洗篮", glass, "夹持力为物理仿真值")
        cut(b + 25, 2, "放上篮内支座，逐步松开夹爪", basket, "挡边和支座固定在篮筐内")
        cut(
            op("replace_cover"),
            7,
            "夹住篮筐，整篮放入清洗槽",
            bath,
            "篮内支座承托玻片，玻片没有绑定在篮筐上",
        )
        cut(op("start_cleaning"), 7, "放回槽盖", lid, "实际接触盖把手与槽口")
        cut(
            phase("clean") - 55,
            8,
            "左臂绕开槽沿，移到控制面板",
            local([0.315, -0.583, 1.194], [0.0, -0.231, 0.922], 0.885),
            "清洗计时需要盖合、篮筐入槽和按键接触",
        )
        cut(
            phase("clean") + 40,
            2,
            "按下启动键，完成模拟清洗计时",
            ctl,
            "未模拟声场、液流和去污程度",
        )
        cut(
            op("park_cover", 1),
            9,
            "清洗臂退出面板区域",
            local([0.315, -0.583, 1.194], [0.0, -0.231, 0.922], 0.885),
            "确认清洗周期结束",
        )
        cut(op("return_basket"), 7, "再次取下并停放槽盖", lid, "槽盖独立运动")
        cut(op("retrieve_carrier"), 6, "取回清洗篮，放回台面", bath, "玻片仍由篮内支座承托")
        cut(c + 13, 4, "从清洗篮夹起同一块玻片", basket, "根据清洗篮实际停车位置定位")
        cut(
            d - 36,
            3,
            "送往两张实验台之间的共用托盘",
            ([-0.705, 0.300, 1.558], [-0.786, -0.217, 0.92], 0.683),
            "清洗臂负责放片，制膜臂负责取片",
        )
        cut(
            d + 28,
            2,
            "在共用托盘 C2 位放稳",
            near(layout["target_rack"], [0.096, -0.168, 0.162], 0.48, 0.027),
            "托盘实体承托，玻片与夹爪分离",
        )
        cut(n, 6, "清洗臂撤离，为烘箱操作留出空间", SEAM, "跨工位交接时保留全部刚体和关节状态")
    elif part == "oven":
        start = 0
        a, b = grip("load_dryer")
        c, d = grip("unload_dryer")
        passage = ([-0.842, -0.216, 1.378], [-0.508, -0.167, 0.886], 0.820)
        closeup = near(layout["source_rack"], [0.12, -0.13, 0.125], 0.479, 0.027)
        hold(0, 27, "换由制膜工位左臂接手", SEAM, "仿真连续，未重新初始化玻片或托盘")
        cut(op("load_dryer"), 10, "夹住把手，沿铰链拉开烘箱门", OVEN, "oven")
        cut(a + 15, 3, "从共用托盘取片", closeup, "oven")
        cut(b - 62, 3, "倾斜腕部，送到烘箱入口", passage, "oven")
        cut(op("close_dryer"), 3, "送入固定层架，松爪撤出", SHELF, "oven")
        cut(phase("dry_substrate"), 9, "机械臂关门，烘箱恢复加热", OVEN, "oven")
        cut(op("reopen_dryer"), 4, "玻片在层架上升温、保温", OVEN, "heat")
        cut(op("unload_dryer"), 9, "保温完成后重新拉开箱门", OVEN, "oven")
        cut(c + 37, 3, "伸入箱内，从原层架夹起干玻片", SHELF, "oven")
        cut(d - 27, 3, "将玻片从箱内取出", passage, "oven")
        cut(op("park_dryer"), 3, "放回托盘，腾出夹爪", closeup, "oven")
        cut(op("handover"), 9, "抓住门把手，关闭空箱", OVEN, "oven")
    elif part == "load":
        start = op("handover")
        a, b = grip("handover")
        c, d = grip("load_substrate")
        crossing = ([-0.247, 0.022, 1.575], [-0.23, -0.312, 0.988], 0.825)
        nest = near(layout["handover"], [0.101, -0.19, 0.108], 0.597, 0.038)
        seat = ([0.61, -0.22, 0.963], [0.515, -0.11, 0.869], 0.499)
        cut(a + 27, 6, "再次取起干玻片", SEAM, "共用盘仅存放玻片，不能替代箱内干燥")
        cut(
            b - 43, 4, "左臂跨过台面，送往单片交接座", "carry", "通过止挡定位，所有交接均有实体支撑"
        )
        cut(b + 38, 2, "将玻片置于中间座，释放两侧", nest, "交接座给右臂留出进指空间")
        cut(op("raise_lid"), 6, "左臂撤离，等待右臂接片", crossing, "玻片留在中间座上")
        cut(op("load_substrate"), 6, "右臂掀开旋涂仪上盖", COATER, "Ossila    /    无真空方片托座")
        cut(
            c - 64,
            6,
            "右臂移到交接座上方",
            ([0.54, 0.29, 1.465], [0.328, -0.217, 0.939], 0.794),
            "托座已停转，上盖打开",
        )
        cut(c + 24, 2, "右臂从交接座夹取干玻片", nest, "对准两个相对的侧边")
        cut(
            d - 71,
            3,
            "运到转盘上方",
            ([0.295, -0.045, 1.553], [0.353, -0.245, 0.902], 0.922),
            "避开移液器架，保持膜面朝上",
        )
        cut(
            d + 45,
            2,
            "低位复测，垂直落座后松爪",
            seat,
            "上片检查包含接触、中心偏差、支承高度和朝向",
        )
        fork = ([0.533, -0.869, 1.151], [0.254, -0.368, 0.954], 0.716)
        tool = ([0.59, -0.317, 1.073], [0.256, -0.267, 0.946], 1.08)
        cap = ([0.438, -0.387, 1.125], [0.257, -0.266, 1.073], 0.467)
        cut(
            op("approach_precursor"),
            4,
            "左臂夹握移液器，提起后退出叉架",
            fork,
            "单道手动移液器    /    已装吸头，预设体积",
        )
        cut(
            op("press_first_stop_in_air"),
            3,
            "将吸头移到烧杯上方",
            ([0.533, -0.83, 1.132], [0.231, -0.291, 0.957], 0.637),
            "25 mL 低型带嘴烧杯    /    已备前驱液",
        )
        cut(op("immerse_pressed_tip") - 24, 3, "右臂靠近柱塞", tool, "左臂握住枪身，右臂对准按钮")
        cut(op("immerse_pressed_tip") + 3, 0.5, "在空气中按到第一停点", cap, "pipette")
        cut(op("release_plunger_in_liquid"), 0.5, "保持按压，双臂同步浸入", tool, "pipette")
        cut(
            op("position_over_glass"),
            1,
            "吸头浸没后，释放柱塞吸液",
            ([0.346, -0.371, 0.855], [0.257, -0.27, 0.805], 0.609),
            "pipette",
        )
        cut(
            op("dispense_first_stop"),
            3,
            "将吸头提起，移到玻片中心上方",
            ([0.783, -0.427, 1.169], [0.4, -0.20, 1.009], 0.748),
            "用一份模拟剂量记录转移",
        )
        cut(
            op("dispense_blowout"),
            0.5,
            "按到第一停点",
            ([0.808, -0.36, 1.236], [0.5, -0.12, 1.039], 0.888),
            "stroke",
        )
        cut(
            op("clear_dispense_area"),
            0.5,
            "继续按到第二停点，完成排液",
            ([0.662, -0.219, 0.958], [0.515, -0.11, 0.871], 0.438),
            "stroke",
        )
        cut(
            op("return_pipette"),
            4,
            "松开柱塞，退出旋涂区域",
            ([0.894, -0.661, 1.232], [0.392, -0.2, 1.013], 0.695),
            "液滴标识剂量状态，未模拟液滴流动",
        )
        cut(op("lower_lid"), 4, "把移液器挂回叉架", fork, "支架托住握柄下缘，吸头悬空")
    else:
        start = op("lower_lid")
        a, b = grip("transfer_to_plate")
        c, d = grip("retrieve_substrate")
        chuck = "wet"
        plate = near([0.291, -0.023, 0.848], [0.022, -0.113, 0.11], 0.478, 0.009)
        output = near(layout["target_rack"], [0.099, -0.153, 0.153], 0.544, 0.024)
        cut(op("start_spin"), 6, "握住把手，沿铰链合盖", COATER, "Ossila    /    使用预选程序")
        cut(phase("spin"), 3, "按下启动键", PANEL, "玻片已落座，盖合且夹爪已撤离")
        cut(
            phase("reopen_lid") + 8,
            1,
            "转盘靠凹槽和接触带动玻片",
            ([0.555, -0.18, 1.145], [0.515, -0.11, 0.85], 0.454),
            "未使用吸附或姿态绑定，转速与时间已缩放",
        )
        cut(op("reopen_lid"), 2, "等待转盘停稳", COATER, "根据实际停转角选择取片方向")
        cut(op("transfer_to_plate"), 6, "重新打开旋涂仪上盖", COATER, "确认转盘停止，盖子已打开")
        cut(a - 47, 5, "按实测停转角调整手腕", COATER, "玻片保留真实停转方位")
        cut(a + 11, 2, "从两侧夹起湿膜玻片", chuck, "指片避开膜面和托座挡边")
        hold(a + 10, 20, "湿膜留在上表面，指片夹持侧壁", chuck, "双侧夹持")
        cut(
            b - 30,
            3,
            "将湿膜玻片送往预热的热台",
            ([0.818, -0.31, 1.162], [0.388, -0.07, 0.96], 0.786),
            "IKA RCT digital    /    放稳并撤手后开始计时",
        )
        cut(phase("dry_film"), 2, "在热台中心放下玻片", plate, "热台已预热，未模拟旋钮操作")
        cut(phase("anneal_film"), 1, "湿膜在热台上脱溶", plate, "保持热台接触，干燥时间已压缩")
        cut(
            phase("retrieve_substrate"),
            1,
            "继续保温，完成模拟退火",
            plate,
            "膜色表示工艺阶段，未计算结晶过程",
        )
        cut(c + 11, 2, "夹住玻璃侧壁，取回带膜样品", plate, "膜层位于玻片上表面")
        cut(
            d - 42,
            4,
            "将玻片移至成品盘",
            ([0.926, -0.493, 1.216], [0.463, -0.197, 0.946], 0.667),
            "输出盘与原片盘分开",
        )
        cut(phase("cool_film"), 2, "在成品盘 C2 位释放玻片", output, "仅有玻片和膜层留在槽内")
        cut(n, 1, "玻片在槽内稳定冷却", output, "成品盘承托、膜面向上、静止且夹爪已撤离")
        hold(
            n - 1,
            56,
            "制膜终点    /    玻片上的模拟钙钛矿薄膜",
            near(st["output_position_m"], [0.021, -0.058, 0.078], 0.464, 0.002),
            "25 × 25 mm 玻片    ·    膜层外观为工艺状态标记，未预测膜厚或性能",
        )
    return out


class Replay:
    def __init__(self, report, trace, *, width=W, height=VIEW_H):
        self.report, self.trace = report, trace
        self.env = make_line(
            rack_uv=report.get("route") == "rack_uv",
            film_obstacles=report.get("obstacles", {}).get("profile", "none"),
            render_backend="cpu",
            render_mode="rgb_array",
            human_render_camera_configs={"overview": {"width": width, "height": height}},
        )
        self.env.reset(seed=report["seed"], options={"stock_slot": report["stock_slot"]})
        self.base = self.env.unwrapped
        self.coat = self.base.stations[1]
        self.cam = self.base.scene.human_render_cameras["overview"].camera
        self.total = sum(st["steps"] for st in report["stages"])
        self.origin = report["stages"][0]["steps"]
        self.last = None

    def restore(self, stage, i):
        frame = self.trace["stages"][stage]["frames"][i]
        if self.last != (stage, i):
            self.base.set_state_dict(frame["state"])
            self.coat.coating_visual.sync(frame["phase"] if frame["phase"] in FILM else "bare")
            if self.coat.rack_uv:
                obs = frame.get("uv", {})
                self.coat.chem["uv"]["lights"].sync(
                    "uv_power" in obs.get("signals", ()),
                    obs.get("minutes", 0),
                    "uv_running" in obs.get("events", ()),
                )
            self.last = (stage, i)
        return frame

    def view(self, stage, i, view):
        self.restore(stage, i)
        if isinstance(view, str):
            pose = self.coat.objects["substrate"].pose.sp
            if view == "carry":
                view = near(pose.p, [0.063, 0.192, 0.104], 0.66, 0.026)
            elif view in ("follow", "reverse"):
                # Keep the two glass edges in frame, including the chuck's
                # actual stop angle. This only changes the replay camera.
                offset = [0.011, 0.067, 0.034] if view == "reverse" else [0.014, -0.067, 0.043]
                delta = pose.to_transformation_matrix()[:3, :3] @ offset
                view = near(pose.p, delta, 0.409, 0.005)
            elif view == "wet":
                view = wet_view(pose)
            else:
                raise ValueError(view)
        eye, target, angle = view
        self.cam.set_local_pose(sapien_utils.look_at(eye, target).sp)
        self.cam.set_fovy(angle)
        return Image.fromarray(array(self.env.render())[0])

    def reading(self, frame, shot):
        if frame.get("carrying") is not None and "edges_n" in frame:
            left, right = np.min(frame["edges_n"], axis=0)
            return f"两侧最小法向力    {left:.2f} N    /    {right:.2f} N      ·      每控制步 12 次物理采样"
        if shot.view == "follow":
            grip = self.report["stages"][int(shot.part != "wash")]["handling"]["grips"][shot.note]
            mode = "夹紧前" if frame["step"] < grip["first_step"] else "松爪与撤离"
            return f"{mode}     /     镜头跟随玻片     ·     受力值只在带载区间显示"
        if shot.note in ("oven", "heat") and "oven" in frame:
            o = frame["oven"]
            if shot.note == "heat":
                return f"模拟箱温   {o['temperature_c']:.1f} °C       保温   {o['dwell_s']:.2f} / {o['required_s']:.0f} s       时长已压缩"
            return f"箱门角度   {math.degrees(o['door_rad']):.1f}°       模拟箱温   {o['temperature_c']:.1f} °C       层架承托玻片   {'是' if o['supported'] else '否'}"
        if shot.note in ("pipette", "stroke"):
            from scipy.spatial.transform import Rotation

            from sci_sim.beaker_asset import PRECURSOR_LEVEL
            from sci_sim.pipette_asset import PIPETTE_TIP_LOCAL

            pos = self.coat.objects["pipette"].pose.sp
            tip = pos.p + Rotation.from_quat(pos.q, scalar_first=True).apply(PIPETTE_TIP_LOCAL)
            depth = 1000 * (
                self.report["stages"][1]["layout_m"]["precursor"][2] + PRECURSOR_LEVEL - tip[2]
            )
            plunger = 1000 * frame["plunger_m"]
            if shot.note == "stroke":
                return f"柱塞行程   {plunger:.2f} mm       玻片状态   {FILM[frame['phase']]}"
            return f"柱塞行程   {plunger:.2f} mm       吸头位于液面{'下' if depth > 0 else '上'}   {abs(depth):.1f} mm"
        return shot.note

    def page(self, shot, i):
        j = PARTS.index(shot.part)
        stage = int(j > 0)
        frame = self.restore(stage, i)
        step = frame["step"] + stage * self.origin
        # Look from the opposite side when the wrist is inclined into the oven.
        reverse = shot.view == "follow" and shot.part == "oven"
        pic = self.view(stage, i, "reverse" if reverse else shot.view)
        page = Image.new("RGB", (W, H), INK)
        page.paste(pic, (0, TOP))
        heading = "夹持近景    /    原速" if shot.view == "follow" else f"0{j + 1}    {LABELS[j]}"
        label(page, 27, 33, heading, 23, TEAL, True)
        label(page, 270, 33, shot.title, 27, "white", True)
        label(
            page,
            W - 27,
            33,
            f"ManiSkill     /     样品 {self.report['stock_slot']}",
            20,
            LIGHT,
            False,
            "rm",
        )
        draw = ImageDraw.Draw(page)
        draw.rectangle((0, TOP + VIEW_H, W, TOP + VIEW_H + 3), fill="#29485a")
        draw.rectangle((0, TOP + VIEW_H, round(step / self.total * W), TOP + VIEW_H + 3), fill=TEAL)
        note = self.reading(frame, shot)
        label(page, 27, H - 29, note)
        rate = f"{shot.speed:g}×" if shot.speed else "定格"
        if shot.speed > 1:
            rate = "约 " + rate
        label(page, W - 27, H - 29, f"第 {step:,} 步     /     {rate}", 20, TEAL, False, "rm")
        return page

    def close(self):
        self.env.close()


def contact_sheet(replay, shots, path):
    """Review start, midpoint and end of each view before encoding."""
    w, h = 320, 180
    sheet = Image.new("RGB", (3 * w, len(shots) * h), INK)
    for row, shot in enumerate(shots):
        for col, i in enumerate([shot.steps[0], shot.steps[len(shot.steps) // 2], shot.steps[-1]]):
            page = replay.page(shot, i)
            sheet.paste(page.resize((w, h), Image.Resampling.LANCZOS), (w * col, h * row))
    sheet.save(path, quality=92)


def movie(replay, shots, path):
    exe = imageio_ffmpeg.get_ffmpeg_exe()
    args = [
        exe,
        "-y",
        "-v",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{W}x{H}",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "2",
        "-preset",
        "fast",
        "-crf",
        "16",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(path),
    ]
    with TemporaryDirectory(dir=path.parent) as scratch:
        metadata = Path(scratch) / "chapters.ffmeta"
        lines = [";FFMETADATA1", "title=钙钛矿薄膜制备 · 裸玻片的转移与成膜"]
        current = 0

        def chapter(shot):
            return shot.title if shot.view == "follow" else LABELS[PARTS.index(shot.part)]

        for part, group in groupby(shots, key=chapter):
            end = current + sum(len(shot.steps) for shot in group)
            lines.extend(
                (
                    "[CHAPTER]",
                    f"TIMEBASE=1/{FPS}",
                    f"START={current}",
                    f"END={end}",
                    f"title={part}",
                )
            )
            current = end
        metadata.write_text("\n".join(lines) + "\n", encoding="utf-8")
        at = args.index("-an")
        args[at:at] = [
            "-f",
            "ffmetadata",
            "-i",
            str(metadata),
            "-map",
            "0:v",
            "-map_metadata",
            "1",
            "-map_chapters",
            "1",
        ]
        write_movie_frames(replay, shots, path, args)


def write_movie_frames(replay, shots, path, args):
    index = []
    total = 0
    with subprocess.Popen(args, stdin=subprocess.PIPE) as writer:
        last = -1
        for shot in shots:
            print(f"{total / FPS:6.1f}s  {shot.title}", flush=True)
            offset = int(shot.part != "wash") * replay.origin
            steps = [x + offset for x in shot.steps]
            if not (last <= steps[0] and all(a <= b for a, b in pairwise(steps))):
                raise ValueError("Playback would run backwards")
            last = steps[-1]
            index.append(
                {
                    "part": shot.part,
                    "title": shot.title,
                    "first_frame": total,
                    "frames": len(shot.steps),
                    "rate": shot.speed,
                    "control_steps": steps,
                }
            )
            prev = None
            for i in shot.steps:
                if prev != i:
                    data = replay.page(shot, i).tobytes()
                    prev = i
                writer.stdin.write(data)
                total += 1
        writer.stdin.close()
        if writer.wait() != 0:
            raise RuntimeError("Video encoding failed")
    path.with_suffix(".json").write_text(
        json.dumps({"fps": FPS, "frames": total, "shots": index}, indent=2, ensure_ascii=False)
        + "\n"
    )


def stills(replay, out):
    """Evidence stills and top-face progression from the audited trace."""
    wash, coat = replay.report["stages"]
    g = wash["handling"]["grips"]["load_carrier"]
    pick = g["first_step"]
    seat = wash["layout_m"]["source_rack"]
    raw = near(seat, [0.046, -0.178, 0.258], 0.458, 0.011)
    glass_name = wash["entity"]

    def location(stage, i):
        return replay.trace["stages"][stage]["frames"][i]["state"]["actors"][glass_name][
            0, :3
        ].numpy()

    lifted = next(
        j for j in range(pick, g["last_step"]) if location(0, j)[2] - g["start_m"][2] > 0.012
    )
    hand = coat["handling"]["grips"]["transfer_to_plate"]["first_step"]
    sample = next(
        j for j in range(hand, hand + 35) if location(1, j)[2] - location(1, hand)[2] > 0.015
    )
    end = coat["steps"]
    slot = replay.report["stock_slot"]
    scenes = [
        ("stock", "原片盘    /    15 片独立玻片", 0, 0, raw),
        (
            "pinch",
            f"{slot}    /    指片对准两侧",
            0,
            pick,
            near(g["start_m"], [0.037, -0.08, 0.064], 0.422, 0.007),
        ),
        (
            "lift",
            "起片    /    指片安装在夹爪上",
            0,
            lifted,
            near(location(0, lifted), [0.032, -0.1, 0.043], 0.406, 0.004),
        ),
        ("clear", f"原片盘    /    {slot} 空出，其余 14 片在位", 0, wash["steps"], raw),
        ("wet_pick", "湿膜    /    侧边夹持", 1, sample, "wet"),
        (
            "finished",
            "成品    /    退火后模拟膜层",
            1,
            end,
            near(location(1, end), [0.021, -0.058, 0.078], 0.464, 0.002),
        ),
    ]
    sw, sh = 570, 263
    board = Image.new("RGB", (3 * sw + 56, 2 * (sh + 64) + 96), INK)
    label(board, 20, 39, "同一片玻璃的转移与成膜", 30, "white", True)
    label(
        board,
        board.width - 20,
        39,
        "ManiSkill  /  单场景连续物理仿真    ·    25 × 25 × 2 mm",
        20,
        TEAL,
        False,
        "rm",
    )
    manifest = {}
    for k, (key, title, stage, i, v) in enumerate(scenes):
        photo = replay.view(stage, i, v)
        photo.save(out / (key + ".png"))
        x, y = 16 + (k % 3) * (sw + 12), 80 + (k // 3) * (sh + 64)
        board.paste(photo.resize((sw, sh), Image.Resampling.LANCZOS), (x, y))
        label(board, x + 10, y + sh + 27, f"0{k + 1}", 20, TEAL, True)
        label(board, x + 56, y + sh + 27, title, 20, "white")
        manifest[key] = i + stage * replay.origin
    board.save(out / "handling.png")
    film = Image.new("RGB", (5 * 382 + 36, 431), INK)
    label(film, 24, 39, "玻片上表面    /    工艺状态", 32, "white", True)
    label(film, film.width - 24, 39, "同一玻片    ·    颜色与膜厚仅作示意", 21, TEAL, False, "rm")
    frames = replay.trace["stages"][1]["frames"]
    for j, (state, title) in enumerate(FILM.items()):
        indices = [f["step"] for f in frames if f["phase"] == state]
        if state == "bare":
            i = coat["handling"]["grips"]["load_substrate"]["last_step"] + 44
        elif state == "dosed":
            i = next(f["step"] for f in frames if f["operation"] == "lower_lid")
        elif state == "wet":
            i = next(f["step"] for f in frames if f["task_phase"] == "dry_film")
        else:
            i = indices[-1]
        if frames[i]["phase"] != state:
            raise ValueError("Mismatched film stage")
        replay.restore(1, i)
        subject = replay.coat.objects["substrate"]
        img = Image.fromarray(capture_film(replay.base.scene, subject, width=752, height=564))
        img.save(out / ("phase_" + state + ".png"))
        x = 20 + j * 382
        film.paste(img.resize((376, 282), Image.Resampling.LANCZOS), (x, 80))
        label(film, x + 10, 393, title, 22, "white", True)
        label(film, x + 360, 393, f"第 {replay.origin + i:,} 步", 18, TEAL, False, "rm")
        manifest[state] = i + replay.origin
    film.save(out / "phases.png")
    (out / "inspections.json").write_text(json.dumps(manifest, indent=2) + "\n")


def export_models(replay, out):
    """Export recorded workpieces and local procedural fixtures, excluding third-party instruments."""
    import zipfile

    import sapien
    import trimesh

    from sci_sim.config import bundled_asset_root

    def parts(shape):
        if isinstance(shape, sapien.render.RenderShapeBox):
            yield trimesh.creation.box(extents=shape.half_size * 2), shape.material
        elif isinstance(shape, sapien.render.RenderShapeCylinder):
            mesh = trimesh.creation.cylinder(
                radius=shape.radius, height=2 * shape.half_length, sections=48
            )
            mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
            yield mesh, shape.material
        elif isinstance(shape, sapien.render.RenderShapeTriangleMesh):
            for piece in shape.parts:
                yield (
                    trimesh.Trimesh(piece.vertices * shape.scale, piece.triangles, process=False),
                    piece.material,
                )
        else:
            raise TypeError(type(shape))

    # Isolate only the custom tray, glass and pad links. Do not redistribute
    # proprietary instrument or arm meshes with these portable inspections.
    wash, coat = replay.base.stations
    report = replay.report
    slot = report["stock_slot"]
    glass = wash.objects["substrate"]
    first = report["stages"][0]["handling"]["grips"]["load_carrier"]["first_step"]
    finish = report["stages"][1]["steps"]
    theta = trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])
    license_path = bundled_asset_root() / "labware" / "pascal" / "LICENSE"
    license_text = license_path.read_text()

    def build(name, stage, step):
        replay.restore(stage, step)
        tray = coat.fixtures["target_rack"] if stage else wash.fixtures["source_rack"]
        reference = tray
        if name == "loaded_rack":
            reference = wash.objects["slide_rack"]
        elif name == "in_di_water":
            reference = wash.objects["di_beaker"]
        elif name.startswith("psd_"):
            reference = coat.chem["uv"]["links"]["base"]
        origin = reference.pose.sp.inv()
        scene = trimesh.Scene()
        scene.metadata.update(
            source="Sci-Sim", control_step=step + stage * replay.origin, units="metres"
        )

        def add(label, actor):
            body = actor._bodies[0].entity
            tf = theta @ (origin * body.pose).to_transformation_matrix()
            scene.graph.update(frame_to=label, matrix=tf)
            j = 0
            for component in body.components:
                if (
                    not isinstance(component, sapien.render.RenderBodyComponent)
                    or component.visibility <= 0
                ):
                    continue
                for shape in component.render_shapes:
                    matrix = shape.local_pose.to_transformation_matrix()
                    for mesh, material in parts(shape):
                        rgba = np.array(material.base_color)
                        mat = trimesh.visual.material.PBRMaterial(
                            baseColorFactor=rgba,
                            metallicFactor=float(material.metallic),
                            roughnessFactor=float(material.roughness),
                            alphaMode="BLEND" if rgba[3] < 0.999 else "OPAQUE",
                            doubleSided=True,
                        )
                        mesh.visual = trimesh.visual.TextureVisuals(material=mat)
                        key = f"{label}_{j:02d}"
                        scene.add_geometry(
                            mesh,
                            geom_name=key,
                            node_name=key,
                            parent_node_name=label,
                            transform=matrix,
                        )
                        j += 1
            if not j:
                raise ValueError(f"No geometry exported for {label}")

        if reference is tray:
            add("tray", tray)
        elif name.startswith("psd_"):
            for label, link in coat.chem["uv"]["links"].items():
                add("psd_" + label, link)
        else:
            add("disk_and_post", wash.objects["slide_rack"])
            if name == "in_di_water":
                add("borosil_500_di", wash.objects["di_beaker"])
        add("glass_C2_coated" if name == "finished" else "glass_" + slot, glass)
        if not stage and reference is tray:
            for key, other in wash.stock.items():
                add("glass_" + key, other)
        if name == "lift":
            frame = replay.trace["stages"][0]["frames"][step]
            assert frame["carrying"] == 1 and frame["edge_arm"] == 1
            robot = replay.base.agent.agents[1]
            add("pad_left", robot.finger1_link)
            add("pad_right", robot.finger2_link)
            scene.metadata.update(PASCAL_finger_license=license_text)

        def credits(tree):
            if name == "lift":
                tree["asset"]["copyright"] = "PASCAL 1 mm Finger - Copyright (c) 2020 rishi, MIT"

        data = trimesh.exchange.gltf.export_glb(scene, tree_postprocessor=credits)
        dst = out / (name + ".glb")
        dst.write_bytes(data)
        reread = trimesh.load_scene(dst)
        np.testing.assert_allclose(reread.extents, scene.extents, atol=2e-6)
        if name == "loaded_rack":
            np.testing.assert_allclose(reread.extents, [0.064, 0.180, 0.064], atol=0.00025)
        elif name == "stock" and wash.rack_uv:
            np.testing.assert_allclose(reread.extents[[0, 2]], [0.032, 0.086], atol=2e-5)
        elif name == "finished" or not wash.rack_uv:
            np.testing.assert_allclose(reread.extents[[0, 2]], [0.1651, 0.099], atol=2e-5)
        if not np.isfinite(reread.bounds).all():
            raise ValueError("nonfinite GLB geometry")
        return dst

    outputs = [build("stock", 0, 0), build("lift", 0, first + 8), build("finished", 1, finish)]
    if wash.rack_uv:

        def event(i, phase):
            return next(e["step"] for e in report["stages"][i]["events"] if e["phase"] == phase)

        outputs.extend(
            (
                build("loaded_rack", 0, event(0, "load_beaker")),
                build("in_di_water", 0, event(0, "load_cleaner")),
                build("psd_open", 1, event(1, "close_uv")),
                build("psd_running", 1, event(1, "uv_expose") + 65),
            )
        )
    with zipfile.ZipFile(
        out / ("rack_uv_models.zip" if wash.rack_uv else "tray_and_fingers.zip"),
        "w",
        compression=zipfile.ZIP_DEFLATED,
    ) as archive:
        for dst in outputs:
            archive.write(dst, dst.name)
        archive.write(license_path, "PASCAL_LICENSE.txt")
        if wash.rack_uv:
            archive.writestr(
                "MODELS.txt",
                "Local procedural approximations in metres, glTF Y up. Each is a recorded pose.\n"
                "loaded_rack.glb: one glass in a vertical groove, offset lift post.\n"
                "in_di_water.glb: the same rack inside a 500 mL beaker, 300 mL simulated DI water.\n"
                "psd_open.glb and psd_running.glb: Novascan PSD-UV4 reference, open and closed.\n"
                "Dimensions outside public specifications are estimates. No vendor CAD or source photo included.\n"
                "The UR7e, oven, bath and coater are excluded. See docs/RACK_UV.md.\n",
            )
        archive.writestr(
            "README.txt",
            f"Sci-Sim | 25 x 25 x 2 mm glass, recorded slot {slot}.\n"
            "Inspection views in metres. Y is up. Use a glTF 2.0 viewer.\n"
            "stock.glb: all 15 independent substrates. lift.glb: the moving gripper inserts and sample.\n"
            "finished.glb: cooled sample in the output tray. Film appearance signifies process state.\n"
            "PASCAL 1 mm Finger STL, MIT, see enclosed license. Output tray pitch based on storage_v4.\n"
            "https://github.com/fenning-research-group/PASCAL/tree/c4e8273edef5a81b116f31ac1637f1bedcf8220e\n"
            "The passive adapter and tray geometry are custom to this simulation.\n",
        )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    action = p.add_mutually_exclusive_group()
    action.add_argument("--part", choices=PARTS)
    action.add_argument("--transfers", action="store_true", help="Tracked 1x edge-handling views")
    p.add_argument("--preview", action="store_true")
    p.add_argument("--stills", action="store_true")
    p.add_argument("--models", action="store_true")
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    out = args.output or args.folder
    out.mkdir(exist_ok=True, parents=True)
    report = json.loads((args.folder / "report.json").read_text())
    if report.get("route") == "rack_uv" and not args.models:
        from render_rack_uv import (
            Run,
            carrying_shots,
            movie as rack_movie,
            review,
            stills as rack_stills,
            storyboard,
        )

        run = Run(args.folder, 280, 128) if args.preview and not args.stills else Run(args.folder)
        try:
            inspect(report, run.trace)
            if args.stills:
                rack_stills(run, out)
                return
            shots = carrying_shots(report) if args.transfers else storyboard(report)
            if args.part:
                groups = {
                    "wash": range(1, 5),
                    "oven": range(5, 7),
                    "load": range(7, 10),
                    "coat": range(10, 13),
                }
                shots = [shot for shot in shots if shot[0] in groups[args.part]]
            if args.preview:
                review(run, out, shots)
            else:
                rack_movie(run, out, shots, stem="grip_closeups" if args.transfers else args.part)
        finally:
            run.close()
        return
    with (args.folder / "trace.pkl").open("rb") as stream:
        trace = pickle.load(stream)
    if not inspect(report, trace)["same_scene"]:
        p.error("Expected a verified continuous, stride-1 trace")
    replay = Replay(report, trace)
    try:
        if args.models:
            export_models(replay, out)
        if args.stills:
            if report.get("route") == "rack_uv":
                from render_rack_uv import Run, stills as rack_stills

                run = Run(args.folder)
                try:
                    rack_stills(run, out)
                finally:
                    run.close()
            else:
                stills(replay, out)
        if args.stills or args.models:
            return
        if args.transfers:
            shots = transfers(report)
            if args.preview:
                contact_sheet(replay, shots, out / "transfers_review.jpg")
            else:
                movie(replay, shots, out / "grip_closeups.mp4")
            return
        shots = []
        for part in [args.part] if args.part else PARTS:
            group = sequence(part, report["stages"][int(part != "wash")])
            if args.preview:
                contact_sheet(replay, group, out / (part + "_review.jpg"))
            else:
                shots.extend(group)
        if shots:
            movie(replay, shots, out / ((args.part or "full_chain") + ".mp4"))
    finally:
        replay.close()


if __name__ == "__main__":
    main()
