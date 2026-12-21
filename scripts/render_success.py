"""Render a local, full-rate validate_expert trace. Refuse incomplete episodes."""

import argparse
import pickle
from functools import lru_cache
from pathlib import Path

import gymnasium as gym
import imageio.v2 as iio
import numpy as np
from mani_skill.utils import sapien_utils
from PIL import Image, ImageDraw, ImageFont

from sci_sim.config import TASK_IDS
from sci_sim.env import array
from sci_sim.instrument_feedback import update_feedback
from sci_sim.oven_replay import (
    OVEN_CAPTIONS,
    OVEN_VIEWS,
    PIPETTE_CAPTIONS,
    PIPETTE_VIEWS,
    RACK_ACTIONS,
    rack_view,
)
from sci_sim.task_state import Facts, TaskState

TITLES = {
    "mix_transfer": ("混匀与转移", "Vortex-Genie 2"),
    "thermal_cycler": ("热循环仪", "Bio-Rad C1000"),
    "centrifuge": ("离心机", "Eppendorf 5430"),
    "slide_cleaning": ("超声清洗", "Elmasonic S60H"),
    "spin_coating": ("旋涂", "Ossila Standard V3"),
    "fpga_test": ("FPGA 载板测试", "Power  /  JTAG"),
}

ACTIONS = {
    "ready": "机械臂就位",
    "pick_sample": "夹取样品管",
    "contact_mixer": "接触混匀头",
    "transfer_sample": "移入目标架并释放",
    "release_lever": "解锁压杆",
    "raise_lid": "沿铰链抬盖",
    "load_plate": "放入反应板",
    "lower_lid": "合盖并压紧",
    "lock_lever": "锁定压杆",
    "tighten": "旋紧旋钮",
    "start": "按下启动键",
    "unlock": "按键解锁",
    "load_sample": "装入样品管",
    "load_balance": "对位放入配平管",
    "insert_chip": "放置芯片载板",
    "insert_power_plug": "插入电源接头",
    "insert_jtag_plug": "插入 JTAG 接头",
    "press_power": "接通电源",
    "press_program": "配置 FPGA",
    "press_test": "启动功能测试",
    "power_off": "测试通过后断电",
    "park_cover": "移开槽盖",
    "load_carrier": "将玻片放入篮筐",
    "load_bath": "将篮筐放入槽内",
    "replace_cover": "放回槽盖",
    "start_cleaning": "按下清洗启动键",
    "return_basket": "取回篮筐",
    "retrieve_carrier": "将玻片放到输出托盘",
    "load_substrate": "放置方形基片",
    **OVEN_CAPTIONS,
    **PIPETTE_CAPTIONS,
    "aspirate_sample": "手动按压柱塞并取液",
    "dispense_sample": "在玻片上方模拟滴液",
    "transfer_to_plate": "移至热台",
    "dry_film": "湿膜在热台上脱溶",
    "anneal_film": "模拟退火",
    "cool_film": "在输出托盘冷却",
    "return_pipette": "放回移液器",
    "configure_program": "核对预选程序",
    "start_spin": "按下旋涂启动键",
    "reopen_lid": "停转后开盖",
    "retrieve_substrate": "将基片放到输出托盘",
}

# Camera placements are in the single-table world frame. Cut only on a change of action.
WIDE = ([1.08, 0.96, 1.92], [0, -0.17, 1.13], 0.84)
VIEWS = {
    "mix_transfer": {
        "default": ([0.01, 0.53, 1.25], [-0.22, -0.155, 0.92], 0.59),
        "contact_mixer": ([0.48, -0.69, 1.29], [-0.09, -0.17, 0.95], 0.59),
        "transfer_sample": ([0.68, 0.42, 1.31], [0.18, -0.16, 0.92], 0.68),
    },
    "thermal_cycler": {
        "default": ([0.39, -0.35, 1.52], [0, -0.105, 1.05], 0.78),
        "load_plate": ([0.31, -0.43, 1.61], [-0.12, -0.12, 0.99], 0.66),
        "tighten": ([0.41, -0.55, 1.58], [0, -0.13, 1.09], 0.54),
        "start": ([0.29, -0.56, 1.28], [-0.055, -0.30, 0.973], 0.71),
    },
    "centrifuge": {
        "default": ([-0.72, -0.84, 1.72], [0.04, -0.1, 1.10], 0.66),
        "load_sample": ([0.16, -0.49, 1.96], [-0.17, -0.12, 1.02], 0.75),
        "load_balance": ([0.21, -0.51, 1.87], [-0.16, -0.08, 1.02], 0.78),
        "start": ([-0.16, -0.52, 1.22], [0.1, -0.27, 0.985], 0.77),
    },
    "fpga_test": {
        "default": ([0.01, -0.49, 1.64], [0.1, -0.10, 0.85], 0.77),
        "insert_chip": ([-0.26, 0.48, 1.55], [-0.14, -0.14, 0.89], 0.66),
        "insert_power_plug": ([0.67, 0.35, 1.47], [0.17, -0.09, 0.88], 0.66),
        "insert_jtag_plug": ([0.17, 0.50, 1.57], [0.17, -0.09, 0.88], 0.65),
    },
    "slide_cleaning": {
        "default": ([-0.34, 0.66, 1.65], [-0.19, -0.17, 0.985], 0.67),
        "load_carrier": ([0.97, -0.47, 1.39], [0.46, -0.20, 0.89], 0.61),
        "load_bath": ([0.38, 0.59, 1.69], [0.22, -0.11, 1.00], 0.68),
        "start_cleaning": ([0.55, -0.82, 1.16], [0.0, -0.22, 0.92], 0.64),
        "return_basket": ([0.38, 0.59, 1.69], [0.22, -0.11, 1.00], 0.68),
        "retrieve_carrier": ([1.02, -0.48, 1.44], [0.38, -0.22, 0.88], 0.59),
    },
    "spin_coating": {
        **OVEN_VIEWS,
        **PIPETTE_VIEWS,
        "default": ([1.03, -0.53, 1.36], [0.51, -0.15, 0.94], 0.55),
        "load_substrate": ([0.564, 0.353, 1.615], [0.304, -0.077, 0.945], 0.63),
        "aspirate_sample": ([0.68, -0.48, 1.25], [0.26, -0.31, 0.89], 0.52),
        "transfer_to_plate": ([0.58, -0.61, 1.43], [0.401, -0.12, 0.89], 0.52),
        "dry_film": ([0.43, -0.33, 1.07], [0.285, -0.012, 0.845], 0.49),
        "anneal_film": ([0.43, -0.33, 1.07], [0.285, -0.012, 0.845], 0.49),
        "cool_film": ([0.72, -0.55, 1.06], [0.607, -0.347, 0.79], 0.43),
        "dispense_sample": ([1.04, -0.264, 1.43], [0.40, -0.27, 0.916], 0.65),
        "return_pipette": ([1.04, -0.264, 1.43], [0.40, -0.27, 0.916], 0.65),
        "configure_program": ([0.87, -0.53, 1.21], [0.53, -0.21, 0.89], 0.52),
        "start_spin": ([0.87, -0.53, 1.21], [0.51, -0.18, 0.90], 0.53),
        "retrieve_substrate": ([1.1, -0.215, 1.30], [0.552, -0.23, 0.921], 0.70),
    },
}


@lru_cache(None)
def font(size, bold=False):
    weight = "Bold" if bold else "Medium"
    return ImageFont.truetype(f"NotoSansCJK-{weight}.ttc", size, index=2)


def caption(canvas, task, frame, last, speed):
    draw = ImageDraw.Draw(canvas)
    title, model = TITLES[task]
    state, step = frame["task_state"], frame["step"]
    complete = state["success"]
    op = frame["operation"] or "ready"
    if frame.get("rack_uv"):
        title, model = (
            ("整杯清洗与烘干", "S60H / FD 56")
            if task == "slide_cleaning"
            else ("臭氧处理与旋涂", "PSD-UV4 / Ossila")
        )
        action = RACK_ACTIONS.get(op, ACTIONS.get(op, op))
    else:
        action = ACTIONS[op]
    if state["running"]:
        action = "运行计时" if task != "fpga_test" else "功能测试中"
    if complete:
        action = "仿真任务完成"
    color = "#74efbf" if complete else "#5fe3e0"
    draw.rectangle((0, 0, 1280, 63), fill="#0c2030")
    draw.text(
        (24, 31), f"{list(TITLES).index(task) + 1:02}", font=font(24, True), fill=color, anchor="lm"
    )
    draw.text((77, 30), title, font=font(27, True), fill="white", anchor="lm")
    start = 104 + draw.textlength(title, font=font(27, True))
    draw.text((start, 31), model, font=font(20), fill="#aeccde", anchor="lm")
    draw.text((1254, 30), action, font=font(25, True), fill=color, anchor="rm")
    draw.rectangle((0, 678, 1280, 719), fill="#0c2030")
    draw.rectangle((0, 675, int(1279 * step / last), 678), fill=color)
    draw.text(
        (24, 697),
        "SCI-SIM    /    UR7e    +    2F-85",
        font=font(16, True),
        fill="#c2dbe8",
        anchor="lm",
    )
    timing = f"仿真时间   {step / 20:05.1f} s     /     {speed}×"
    draw.text((1254, 697), timing, font=font(17), fill="#c2dbe8", anchor="rm")
    if complete:
        draw.text((640, 697), "SUCCESS", font=font(17, True), fill=color, anchor="mm")


def render(trace, output, preview):
    task, frames = trace["task"], trace["frames"]
    last = frames[-1]["step"]
    if (
        not trace["success"]
        or not frames[-1]["task_state"]["success"]
        or frames[-1]["phase"] != "complete"
        or trace["control_hz"] != 20
        or any(f["step"] != i or f["task_state"]["failed"] for i, f in enumerate(frames))
    ):
        raise ValueError("A successful full-rate --trace --stride 1 recording is required")
    speed = 2 if task == "mix_transfer" else 3
    indices = list(range(0, last, speed)) + [last]
    sample = set(np.linspace(0, len(indices) - 1, 16, dtype=int))
    output.mkdir(parents=True, exist_ok=True)
    dest = output / (task + ".mp4")
    env = gym.make(
        TASK_IDS[task],
        lab_config={"rack_uv": trace.get("rack_uv", False)},
        obs_mode="state_dict",
        render_mode="rgb_array",
        human_render_camera_configs={"overview": {"width": 1280, "height": 720}},
    )
    env.reset(seed=trace["seed"])
    base = env.unwrapped
    cam = base.scene.human_render_cameras["overview"].camera
    sheet = Image.new("RGB", (1600, 900))
    writer = None
    try:
        if not preview:
            writer = iio.get_writer(
                dest,
                fps=20,
                codec="libx264",
                macro_block_size=2,
                quality=None,
                output_params=["-crf", "16", "-threads", "3", "-movflags", "+faststart"],
            )
        for i, index in enumerate(indices):
            if preview and i not in sample:
                continue
            frame = frames[index]
            if trace.get("rack_uv"):
                frame = dict(frame, rack_uv=True)
            base.set_state_dict(frame["state"])
            state = TaskState(**frame["task_state"])
            if task == "spin_coating":
                base.station.coating_visual.sync(state.film_phase)
                if trace.get("rack_uv"):
                    base.station.chem["uv"]["lights"].sync(
                        state.uv_armed and not state.uv_switched_off,
                        state.uv_minutes,
                        state.uv_running,
                    )
            if base.station.appearance.screen is not None:
                update_feedback(base.station, state, Facts())
            views = VIEWS[task]
            eye, target, fov = (
                WIDE
                if index < min(90, last // 10)
                else views.get(frame["operation"], views["default"])
            )
            if trace.get("rack_uv"):
                eye, target, fov = rack_view(task, frame["operation"], (eye, target, fov))
            if task == "centrifuge" and frame["operation"] in ("load_sample", "load_balance"):
                obj = base.station.objects[frame["operation"][5:]].pose.sp
                if obj.p[0] > -0.09 and obj.p[1] > -0.22 and obj.p[2] < 1.18:
                    eye, target, fov = [0.41, -0.34, 1.37], [0.055, -0.08, 0.972], 0.61
            cam.set_local_pose(sapien_utils.look_at(eye, target).sp)
            cam.set_fovy(fov)
            canvas = Image.fromarray(array(env.render())[0])
            caption(canvas, task, frame, last, speed)
            if i in sample:
                j = sorted(sample).index(i)
                sheet.paste(canvas.resize((400, 225)), (400 * (j % 4), 225 * (j // 4)))
            if writer:
                rgb = np.asarray(canvas)
                for _ in range(20 if index == last else 10 if not i else 1):
                    writer.append_data(rgb)
                if i % 100 == 0:
                    print(task, i, len(indices), flush=True)
        sheet.save(output / (task + "_stages.jpg"), quality=93)
    finally:
        if writer:
            writer.close()
        env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--preview", action="store_true")
    args = parser.parse_args()
    with args.trace.open("rb") as f:
        # Only read trusted snapshots generated locally by validate_expert.py.
        render(pickle.load(f), args.output, args.preview)
