"""Render saved physical states (no planning or task success is inferred here)."""
import argparse
import pickle
import numpy as np
import imageio.v2 as iio
from pathlib import Path
from PIL import Image, ImageDraw
import gymnasium as gym
from sci_sim.config import TASK_IDS
from sci_sim.env import array
from mani_skill.utils import sapien_utils

parser = argparse.ArgumentParser()
parser.add_argument('trace', type=Path)
args = parser.parse_args()
with args.trace.open('rb') as f:
    trace = pickle.load(f)  # Only load snapshots generated locally by validate_expert.py.
camera_pose = (sapien_utils.look_at([.85, .65, 1.65], [.08, -.10, 1.0])
               if trace['task'] == 'spin_coating' else
               sapien_utils.look_at([1.4, -1.2, 1.9], [.15, -.06, 1.0])
               if trace['task'] == 'slide_cleaning' else
               sapien_utils.look_at([.90, .55, 1.80], [0, -.12, 1.05]))
env = gym.make(
    TASK_IDS[trace["task"]],
    obs_mode="state_dict",
    render_mode="rgb_array",
    lab_config={"rack_uv": trace.get("rack_uv", False)},
    human_render_camera_configs={
        "overview": {
            "width": 960,
            "height": 720,
            "pose": camera_pose,
            **({"fov": 0.90} if trace["task"] == "slide_cleaning" else {}),
        }
    },
)
env.reset(seed=trace['seed'])
base = env.unwrapped
writer = iio.get_writer(args.trace.with_suffix('.mp4'), fps=5, quality=7,
                        macro_block_size=2) if len(trace['frames']) > 1 else None
key_indices = set(np.linspace(0, len(trace['frames'])-1, 9, dtype=int))
thumbnails = []
for index, frame in enumerate(trace['frames']):
    base.set_state_dict(frame['state'])
    if trace.get("rack_uv") and trace["task"] == "spin_coating":
        state = frame["task_state"]
        base.station.coating_visual.sync(state["film_phase"])
        base.station.chem["uv"]["lights"].sync(
            state["uv_armed"] and not state["uv_switched_off"],
            state["uv_minutes"],
            state["uv_running"],
        )
    rgb = array(env.render())
    rgb = rgb[0] if rgb.ndim == 4 else rgb
    canvas = Image.fromarray(rgb)
    draw = ImageDraw.Draw(canvas)
    draw.rectangle((0, 0, 960, 30), fill=(20, 25, 30))
    draw.text((12, 8), f"{trace['task']} | {frame['phase']} | step {frame['step']} | seed {trace['seed']}", fill='white')
    rgb = np.array(canvas)
    if index in key_indices:
        thumbnails.append(canvas.resize((480, 360)))
    if index == len(trace['frames'])-1:
        iio.imwrite(args.trace.with_suffix('.png'), rgb)
    if writer:
        writer.append_data(rgb)
if writer:
    writer.close()
sheet = Image.new('RGB', (1440, 360*((len(thumbnails)+2)//3)))
for i, thumbnail in enumerate(thumbnails):
    sheet.paste(thumbnail, ((i%3)*480, (i//3)*360))
sheet.save(args.trace.with_name(args.trace.stem+'_stages.png'))
env.close()
