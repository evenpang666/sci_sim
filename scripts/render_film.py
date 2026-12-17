"""Replay a trusted, local film trace (connected or separate benches) into a movie and glass inspections.

Frame sampling and inspection holds make the movie unsuitable for timing measurements.
The renderer restores recorded physics states and visualizes their recorded phases.
"""

import argparse
import pickle
from functools import lru_cache
from itertools import pairwise
from pathlib import Path

import gymnasium as gym
import imageio.v2 as iio
import numpy as np
from mani_skill.utils import sapien_utils
from PIL import Image, ImageDraw, ImageFont

from sci_sim.config import TASK_IDS, LabConfig
from sci_sim.env import array
from sci_sim.film_visual import capture_film
from sci_sim.oven_replay import (
    OVEN_CAPTIONS,
    OVEN_VIEWS,
    PIPETTE_CAPTIONS,
    PIPETTE_VIEWS,
    RACK_ACTIONS,
    rack_view,
)

WIDTH, HEIGHT, TOP, SCENE_H = 960, 540, 62, 432
FPS = 10
INK, TEAL, LIGHT = "#0b1e2c", "#63e0bf", "#b9cfdb"
STAGES = {"slide_cleaning": "01   玻片清洗", "spin_coating": "02   钙钛矿薄膜制备"}
ACTIONS = {
    "ready": "机械臂就位",
    "park_cover": "移开清洗槽盖",
    "load_carrier": "从满盘夹取玻片，放入清洗篮",
    "clear_cassette": "放稳玻片后，清洗臂撤离交接区",
    "load_bath": "将篮筐放入清洗槽",
    "replace_cover": "盖好清洗槽盖",
    "start_cleaning": "按键启动清洗",
    "clean": "清洗计时",
    "return_basket": "取回清洗篮",
    "retrieve_carrier": "将清洗后的玻片放到托盘",
    **OVEN_CAPTIONS,
    **PIPETTE_CAPTIONS,
    "raise_lid": "打开旋涂仪",
    "load_substrate": "将玻片装上转盘",
    "aspirate_sample": "双臂配合按压柱塞，浸入液面后释放",
    "dispense_sample": "在玻片中心滴液",
    "return_pipette": "放回移液器",
    "configure_program": "核对预选程序",
    "lower_lid": "关闭旋涂仪上盖",
    "start_spin": "按键启动旋涂",
    "spin": "玻片随转盘旋转",
    "reopen_lid": "停转后开盖",
    "transfer_to_plate": "将湿膜玻片移至热台",
    "dry_film": "湿膜在热台上脱溶",
    "anneal_film": "热台退火",
    "retrieve_substrate": "将镀膜玻片移至输出托盘",
    "cool_film": "镀膜玻片在托盘上冷却",
}
SURFACES = {
    "bare": "裸玻片",
    "dosed": "前驱液滴",
    "wet": "旋涂湿膜",
    "dry": "干燥中间态",
    "annealed": "退火后薄膜",
}

# Eye, target and vertical FOV in the single-station world frame.
BATH = ([0.38, 0.59, 1.69], [0.22, -0.11, 1.00], 0.68)
COATER = ([1.03, -0.53, 1.36], [0.51, -0.15, 0.94], 0.55)
PIPETTE = ([1.04, -0.264, 1.43], [0.40, -0.27, 0.916], 0.65)
PLATE = ([0.43, -0.33, 1.07], [0.285, -0.012, 0.845], 0.49)
VIEWS = {
    "slide_cleaning": ([-0.34, 0.66, 1.65], [-0.19, -0.17, 0.985], 0.67),
    "load_carrier": ([0.97, -0.47, 1.39], [0.46, -0.20, 0.89], 0.61),
    "load_bath": BATH,
    "clear_cassette": ([1.11, -0.703, 1.385], [0.632, -0.303, 0.923], 0.86),
    "clean": BATH,
    "start_cleaning": ([0.55, -0.82, 1.16], [0, -0.22, 0.92], 0.64),
    "return_basket": BATH,
    "retrieve_carrier": ([1.02, -0.48, 1.44], [0.38, -0.22, 0.88], 0.59),
    "spin_coating": COATER,
    **OVEN_VIEWS,
    **PIPETTE_VIEWS,
    "load_substrate": ([0.564, 0.353, 1.615], [0.304, -0.077, 0.945], 0.63),
    "aspirate_sample": ([0.02, -0.51, 1.19], [0.26, -0.31, 0.89], 0.70),
    "dispense_sample": PIPETTE,
    "return_pipette": PIPETTE,
    "configure_program": ([0.87, -0.53, 1.21], [0.53, -0.21, 0.89], 0.52),
    "start_spin": ([0.87, -0.53, 1.21], [0.51, -0.18, 0.90], 0.53),
    "transfer_to_plate": ([0.15, -0.60, 1.27], [0.40, -0.13, 0.91], 0.64),
    "dry_film": PLATE,
    "anneal_film": PLATE,
    "retrieve_substrate": ([0.10, -0.48, 1.36], [0.445, -0.22, 0.89], 0.65),
    "cool_film": ([0.72, -0.55, 1.06], [0.607, -0.347, 0.79], 0.43),
}


def operation(frame):
    # The tray's cooling timer can finish while the robot is still retracting.
    if frame.get("task_phase") in ("clean", "spin", "dry_film", "anneal_film", "cool_film"):
        return frame["task_phase"]
    return frame["operation"] or "ready"


def sample_frames(frames, budget):
    """Preserve both endpoints of each operation/phase, even for brief transitions."""
    keep = {0, len(frames) - 1}
    for i, (a, b) in enumerate(pairwise(frames)):
        if operation(a) != operation(b) or a["phase"] != b["phase"]:
            keep.update((i, i + 1))
    remaining = sorted(set(range(len(frames))) - keep)
    count = min(len(remaining), max(0, budget - len(keep)))
    keep.update(remaining[i] for i in np.linspace(0, len(remaining) - 1, count, dtype=int))
    return [frames[i] for i in sorted(keep)]


def inspection_indices(frames):
    """Show the drop before closing the lid, and wet film before the next grasp."""
    preferred = {
        "bare": (),  # First frame after the scene change.
        "dosed": ("dispense_sample", "return_pipette"),
        "wet": ("reopen_lid",),
    }
    indices = {}
    for i, frame in enumerate(frames):
        phase = frame["phase"]
        if phase not in indices or phase not in preferred or frame["operation"] in preferred[phase]:
            indices[phase] = i
    return set(indices.values())


@lru_cache(None)
def font(size, bold=False):
    weight = "Bold" if bold else "Medium"
    return ImageFont.truetype(f"NotoSansCJK-{weight}.ttc", size, index=2)


def compose(rgb, task, frame, *, inspection=False, handoff=False, passed=False, connected=False):
    canvas = Image.new("RGB", (WIDTH, HEIGHT), INK)
    canvas.paste(Image.fromarray(rgb), (WIDTH - rgb.shape[1], TOP))
    draw = ImageDraw.Draw(canvas)
    op = operation(frame)
    action = (
        "冷却完成，玻片已放稳" if passed else ACTIONS.get(op, op.replace("_", " ").capitalize())
    )
    if frame.get("rack_uv") and not passed:
        action = RACK_ACTIONS.get(op, action)
    phase = SURFACES[frame["phase"]]
    if op in ("close_dryer", "dry_substrate") and frame.get("oven"):
        oven = frame["oven"]
        phase = (
            f"模拟箱温 {oven['temperature_c']:.1f} °C    "
            f"保温 {oven['dwell_s']:.1f} / {oven['required_s']:.1f} s"
        )
    draw.text((24, 30), STAGES[task], font=font(23, True), fill=TEAL, anchor="lm")
    draw.text((WIDTH - 24, 30), action, font=font(23, True), fill="white", anchor="rm")
    if inspection:
        draw.rectangle((0, TOP, WIDTH - rgb.shape[1] - 1, TOP + SCENE_H - 1), fill="#143448")
        draw.text((26, 151), "玻片表面特写", font=font(15, True), fill=TEAL)
        draw.text((24, 187), phase, font=font(34, True), fill="white")
        draw.text((26, 250), "25 × 25 mm 玻片", font=font(21), fill=LIGHT)
        draw.text((26, 287), "钙钛矿成膜仿真", font=font(21), fill=LIGHT)
        if handoff and connected:
            draw.text((26, 365), "双工位共用 C2 槽", font=font(17, True), fill=TEAL)
            draw.text((26, 397), "同一块玻片在盘中等待取走", font=font(17), fill=LIGHT)
            draw.text((26, 424), "保持场景与物理状态连续", font=font(17), fill=LIGHT)
        elif handoff:
            draw.text((26, 365), "跨场景交接", font=font(17, True), fill=TEAL)
            draw.text((26, 397), "保留玻片相对于托盘的位姿", font=font(17), fill=LIGHT)
            draw.text((26, 424), "未模拟两个工位之间的搬运", font=font(17), fill=LIGHT)
        elif passed:
            draw.text((26, 403), "流程验收通过", font=font(19, True), fill=TEAL)
    else:
        label_w = draw.textlength(phase, font=font(18, True))
        draw.rectangle((17, TOP + 14, 43 + label_w, TOP + 51), fill=INK)
        draw.text((30, TOP + 32), phase, font=font(18, True), fill="white", anchor="lm")
    draw.text(
        (24, HEIGHT - 24),
        "SCI-SIM   /   仿真轨迹采样回放   /   膜层颜色和厚度仅作工艺阶段示意",
        font=font(16),
        fill=LIGHT,
        anchor="lm",
    )
    draw.text(
        (WIDTH - 24, HEIGHT - 24),
        f"第 {frame['step']} 步",
        font=font(16, True),
        fill=LIGHT,
        anchor="rm",
    )
    return np.asarray(canvas)


def save_inspections(inspections, output):
    """Show only observed phases in chronological order, never fill in missing ones."""
    sheet = Image.new("RGB", (320 * len(inspections), 426), INK)
    draw = ImageDraw.Draw(sheet)
    draw.text((22, 20), "玻片表面变化", font=font(20, True), fill=TEAL)
    for n, (frame, rgb) in enumerate(inspections):
        x = 320 * n
        img = Image.fromarray(rgb).resize((316, 237), Image.Resampling.LANCZOS)
        sheet.paste(img, (x + 2, 62))
        draw.text((x + 22, 314), SURFACES[frame["phase"]], font=font(22, True), fill="white")
        draw.text((x + 22, 351), f"第 {frame['step']} 步", font=font(17), fill=LIGHT)
    caption = (
        "画面来自仿真轨迹。膜层的颜色与厚度用于区分工艺阶段，未经过材料标定。"
        if len(inspections) > 1
        else "膜层外观仅作示意。"
    )
    draw.text((22, 392), caption, font=font(15), fill=LIGHT)
    if len(inspections) > 1:
        draw.text(
            (sheet.width - 22, 22),
            "钙钛矿成膜仿真   /   25 × 25 mm 玻片",
            font=font(17),
            fill=LIGHT,
            anchor="ra",
        )
    sheet.save(output / "stages.png")


def render_stage(
    task,
    frames,
    seed,
    writer,
    output,
    passed,
    *,
    connected=False,
    stock_slot="C2",
    obstacles="none",
    rack_uv=False,
):
    kwargs = {
        "render_backend": "cpu",
        "render_mode": "rgb_array",
        "human_render_camera_configs": {"overview": {"width": WIDTH, "height": SCENE_H}},
    }
    if connected:
        from sci_sim.film import make_line

        env = make_line(film_obstacles=obstacles, rack_uv=rack_uv, **kwargs)
    else:
        env = gym.make(
            TASK_IDS[task], obs_mode="state_dict", lab_config=LabConfig(rack_uv=rack_uv), **kwargs
        )
    try:
        env.reset(seed=seed, options={"stock_slot": stock_slot})
        base = env.unwrapped
        station = next(s for s in base.stations if s.task == task)
        cam = base.scene.human_render_cameras["overview"].camera
        closeups = inspection_indices(frames) if task == "spin_coating" else set()
        inspections = []
        for i, frame in enumerate(frames):
            if i % 25 == 0:
                print(f"{task}: {i}/{len(frames)} sampled frames", flush=True)
            if rack_uv:
                frame = dict(frame, rack_uv=True)
            base.set_state_dict(frame["state"])
            if rack_uv and task == "spin_coating":
                uv = frame.get("uv", {})
                station.chem["uv"]["lights"].sync(
                    "uv_power" in uv.get("signals", ()),
                    uv.get("minutes", 0),
                    "uv_running" in uv.get("events", ()),
                )
            if task == "spin_coating":
                station.coating_visual.sync(frame["phase"])
            final = i == len(frames) - 1
            endpoint = passed and final and frame["phase"] == "annealed"
            op = "cool_film" if endpoint else operation(frame)
            eye, target, fov = VIEWS.get(op, VIEWS[task])
            if op == "retrieve_carrier" and connected:
                eye, target, fov = [1.01, -0.64, 1.51], [0.614, -0.22, 0.915], 0.70
            if rack_uv:
                eye, target, fov = rack_view(task, op, (eye, target, fov))
            cam.set_local_pose(sapien_utils.look_at(station.world(eye), station.world(target)).sp)
            cam.set_fovy(fov)
            rgb = array(env.render())[0]
            canvas = compose(rgb, task, frame, passed=endpoint)
            for _ in range(FPS if i == 0 or endpoint else 1):
                writer.append_data(canvas)
            if i in closeups or (final and task == "spin_coating"):
                rgb = capture_film(
                    base.scene, station.objects["substrate"], width=576, height=SCENE_H
                )
                if i in closeups:
                    inspections.append((frame, rgb))
                canvas = compose(
                    rgb,
                    task,
                    frame,
                    inspection=True,
                    handoff=i == 0 and frame["phase"] == "bare",
                    connected=connected,
                    passed=endpoint,
                )
                if final:
                    Image.fromarray(canvas).save(output / "final.png")
                    save_inspections(inspections, output)
                for _ in range((3 if final else 2 if i == 0 else 1) * FPS):
                    writer.append_data(canvas)
    finally:
        env.close()


def render(trace, output, max_frames=200):
    stages = trace["stages"]
    if [s["task"] for s in stages] != list(STAGES) or any(not s["frames"] for s in stages):
        raise ValueError("Expected cleaning and coating stages, each with recorded frames")
    total = sum(len(stage["frames"]) for stage in stages)
    output.mkdir(parents=True, exist_ok=True)
    with iio.get_writer(
        output / "film.mp4",
        fps=FPS,
        codec="libx264",
        macro_block_size=2,
        quality=None,
        output_params=["-crf", "17", "-threads", "3", "-movflags", "+faststart"],
    ) as writer:
        for stage in stages:
            budget = round(max_frames * len(stage["frames"]) / total)
            frames = sample_frames(stage["frames"], budget)
            render_stage(
                stage["task"],
                frames,
                trace["seed"],
                writer,
                output,
                trace.get("success") is True,
                connected=trace.get("connected", False),
                rack_uv=trace.get("route") == "rack_uv",
                stock_slot=trace.get("stock_slot", "C2"),
                obstacles=trace.get("obstacles", "none"),
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", type=Path, required=True, help="Trusted local pickle only")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-frames", type=int, default=200, help="Soft budget for action frames")
    args = parser.parse_args()
    with args.trace.open("rb") as f:
        render(pickle.load(f), args.output, args.max_frames)
