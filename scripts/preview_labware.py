"""Close-up views of the actual scene labware; robot visibility only is changed."""

from pathlib import Path

import gymnasium as gym
import numpy as np
from mani_skill.utils import sapien_utils
from PIL import Image, ImageDraw
from preview_instrument_feedback import hide

from sci_sim import env as _registered
from sci_sim.config import TASK_IDS, LabConfig


def main():
    output = Path("outputs/labware_review")
    output.mkdir(parents=True, exist_ok=True)
    tiles = []
    for task, views in (
        (
            "mix_transfer",
            [
                ("source_rack", [0, 0, 0.026], [0.12, -0.19, 0.15], "Six-place microtube rack"),
                (
                    "source_rack",
                    [-0.036, -0.018, 0.036],
                    [0.042, -0.064, 0.033],
                    "Conical screw-cap microtube / 44 mm",
                ),
                ("beaker", [0, 0, 0.035], [0.10, -0.15, 0.10], "100 mL beaker / 50 x 70 mm"),
            ],
        ),
        (
            "elmasonic_cleaning",
            [
                ("source_rack", [0, 0, 0.018], [0.13, -0.22, 0.15], "Graspable slide carrier"),
                ("instrument", [0, 0, 0.14], [0.20, -0.27, 0.18], "Elmasonic basket and ultrasonic bath"),
            ],
        ),
        (
            "ossila_coating",
            [
                ("source_rack", [0, 0, 0.008], [0.12, -0.18, 0.12], "25 mm square substrate"),
                ("instrument", [0, -0.30, 0.012], [0.13, -0.20, 0.14], "Dispensing pipette"),
            ],
        ),
    ):
        env = gym.make(
            TASK_IDS[task],
            lab_config=LabConfig(width=80, height=60, randomize=False).to_dict(),
            render_mode="rgb_array",
            human_render_camera_configs={"width": 800, "height": 640},
        )
        try:
            env.reset(seed=42)
            base, station = env.unwrapped, env.unwrapped.station
            for agent in base.agent.agents:
                for link in agent.robot.get_links():
                    hide(link)
            hide(station.furniture[1])
            for key, offset, delta, label in views:
                center = (station.world(np.asarray(station.layout["instrument"]) + offset)
                          if key == "instrument" else
                          station.world(np.asarray(station.layout[key]) + offset))
                base._human_render_cameras["overview"].camera.set_local_pose(
                    sapien_utils.look_at(center + np.asarray(delta) * 0.7, center).sp
                )
                frame = _registered.array(env.render())[0]
                Image.fromarray(frame).save(output / f"{task}_{key}_{len(tiles)}.png")
                tile = Image.new("RGB", (640, 544), "#18232d")
                tile.paste(Image.fromarray(frame).resize((640, 512)), (0, 32))
                ImageDraw.Draw(tile).text((12, 10), label, fill="white")
                tiles.append(tile)
        finally:
            env.close()
    sheet = Image.new("RGB", (1280, 1632), "#18232d")
    for i, tile in enumerate(tiles):
        sheet.paste(tile, ((i % 2) * 640, (i // 2) * 544))
    sheet.save(output / "labware_overview.png")
    print(output / "labware_overview.png")


if __name__ == "__main__":
    main()
