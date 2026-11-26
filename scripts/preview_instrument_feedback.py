"""Render diagnostic off/run/fault/reset views and a contact-driven mixer clip.

States are injected for visual QA, NOT successful robot episodes. The production
callbacks use measured contacts and task interlocks; this script never saves a
benchmark demonstration. Robots and the stand are hidden only in these previews.
"""

import argparse
import json
from pathlib import Path

import gymnasium as gym
import imageio.v3 as iio
import sapien
from mani_skill.utils import sapien_utils
from PIL import Image, ImageDraw

from sci_sim import env as _registered
from sci_sim.config import TASK_IDS, LabConfig
from sci_sim.instrument_feedback import update_feedback
from sci_sim.task_state import Facts, TaskState


def hide(obj):
    for body in obj._bodies:
        render = body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
        if render:
            render.visibility = 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs/asset_review"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    thumbnails, report = [], []
    for task, uid in TASK_IDS.items():
        env = gym.make(
            uid,
            lab_config=LabConfig(width=80, height=60, randomize=False).to_dict(),
            render_mode="rgb_array",
            human_render_camera_configs={"width": 960, "height": 600},
        )
        try:
            env.reset(seed=42)
            base, s = env.unwrapped, env.unwrapped.station
            for agent in base.agent.agents:
                for link in agent.robot.get_links():
                    hide(link)
            hide(s.furniture[1])
            center = s.instrument_point([0, 0, 0.12])
            delta = [0.35, -0.56, 0.32]
            if task == "mix_transfer":
                delta = [0.19, -0.32, 0.18]
            elif task in ("slide_cleaning", "spin_coating"):
                center += [0.17, 0, 0.08 if task == "slide_cleaning" else 0]
                delta = [0.33, -0.78, 0.42]
            elif task == "fpga_test":
                center += [0.10, 0.06, -0.02]
                delta = [0.33, -0.55, 0.48]
            base._human_render_cameras["overview"].camera.set_local_pose(
                sapien_utils.look_at(center + delta, center).sp
            )
            row = []
            for mode in ("off", "run", "fault", "reset"):
                state = TaskState(
                    task,
                    running=mode == "run",
                    powered=mode == "run",
                    configured=mode == "run",
                    run_dwell=1 if mode == "run" else 0,
                    flash_running=mode == "run",
                    flash_dwell=1 if mode == "run" else 0,
                    failed=mode == "fault",
                )
                update_feedback(
                    s,
                    state,
                    Facts(grasped=True, on_mixer=mode == "run"),
                    0.05,
                    reset=mode == "reset",
                )
                if task == "fpga_test":
                    from sci_sim.fpga_test import update_visuals

                    update_visuals(s, state)
                elif task == "spin_coating":
                    from sci_sim.flash_evaporation import update_flash_visual

                    update_flash_visual(s, state)
                frame = _registered.array(env.render())[0]
                iio.imwrite(args.output / f"{task}_{mode}.png", frame)
                if mode in ("off", "run"):
                    tile = Image.fromarray(frame).resize((480, 300))
                    label = Image.new("RGB", (480, 330), "#18232d")
                    label.paste(tile, (0, 30))
                    ImageDraw.Draw(label).text(
                        (12, 8), f"{task} / {mode.upper()} / visual diagnostic", fill="white"
                    )
                    row.append(label)
            thumbnails.extend(row)
            if task == "mix_transfer":
                frames = []
                for i in range(60):
                    active = 10 <= i < 50
                    update_feedback(s, TaskState(task), Facts(grasped=True, on_mixer=active), 0.05)
                    frames.append(_registered.array(env.render())[0])
                iio.imwrite(args.output / "mixer_contact_feedback.gif", frames, duration=50, loop=0)
            report.append({"task": task, "diagnostic_only": True, "metadata": s.asset_metadata})
            print(task, "rendered off/run/fault/reset", flush=True)
        finally:
            env.close()
    sheet = Image.new("RGB", (960, 330 * len(TASK_IDS)), "#18232d")
    for i, tile in enumerate(thumbnails):
        sheet.paste(tile, ((i % 2) * 480, (i // 2) * 330))
    sheet.save(args.output / "all_instruments.png")
    (args.output / "appearance_manifest.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
