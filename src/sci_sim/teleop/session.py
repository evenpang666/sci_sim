"""Interactive Xbox session loop."""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import sapien

from .collision_view import CollisionVolumeView
from .diagnostics import CollisionTracker, compact_status
from .eef_controller import EEFController
from .input import XboxInput
from .mapping import InputMapper
from .recorder import TeleopRecorder


def _copy_pose(pose: sapien.Pose) -> sapien.Pose:
    return sapien.Pose(np.asarray(pose.p).copy(), np.asarray(pose.q).copy())


def _session_metadata(base, *, task: str, robot: str, seed: int) -> dict:
    """Keep outcome configuration and the sampled layout with their seeds."""
    return {
        "task": task,
        "robot": robot,
        "seed": seed,
        "layout_seed": base.layout_seed,
        "config": base.lab_config.to_dict(),
        "initial_layout": base.initial_layout,
        "asset_metadata": base.station.asset_metadata,
        "stations": [
            {"task": station.task, "asset_metadata": station.asset_metadata}
            for station in base.stations
        ],
    }


def run_xbox(
    env,
    *,
    robot: str,
    task: str,
    seed: int,
    arm: int = 0,
    frame: str = "station",
    collision_policy: str = "report",
    record: Path | None = None,
    device_index: int = 0,
) -> dict:
    """Run one interactive session and return a JSON-friendly summary."""
    if collision_policy not in ("report", "stop", "ignore"):
        raise ValueError("collision_policy must be report, stop, or ignore")
    base = env.unwrapped
    source = XboxInput(device_index)
    controller = EEFController(env, frame=frame, active_arm=base.active_index * 2 + arm)
    mapper = InputMapper(arm_count=controller.arm_count, active_arm=controller.active_arm)
    collisions = CollisionTracker()
    recorder = TeleopRecorder(record)
    collision_view = CollisionVolumeView(base.scene)
    markers: dict[int, list[sapien.Pose]] = {i: [] for i in range(controller.arm_count)}
    started = time.monotonic()
    last_tick = started
    last_status = started
    steps = 0
    stop_reason = "viewer_closed"
    viewer = None
    try:
        viewer = base.render_human()
        # Start with both film benches in view instead of the default viewer
        # camera aimed at the world origin. Users can still orbit freely.
        if base.film_line and viewer is not None:
            viewer.set_camera_pose(base._human_render_cameras["overview"].camera.global_pose[0].sp)
        print(
            "Xbox teleop ready: A=paused/normal/precision, "
            "X=previous arm, Y=next arm, RS or C=cycle views, "
            "Esc or Back+Start=pause. Close the viewer to exit.",
            flush=True,
        )
        print(f"Selected arm: {controller.arm_label}", flush=True)
        while viewer is None or not viewer.closed:
            tick_start = time.monotonic()
            dt = float(np.clip(tick_start - last_tick, 1e-4, 0.1))
            last_tick = tick_start
            raw = source.poll()
            command = mapper.update(raw, dt)
            if command.quit_requested:
                stop_reason = "window_closed"
                break

            if command.collision_view_toggle:
                mode = collision_view.toggle()
                print(
                    f"\ncollision volume view: {mode.value} "
                    f"({collision_view.shape_count} shapes)",
                    flush=True,
                )

            if command.active_arm != controller.active_arm:
                controller.set_active_arm(command.active_arm)
                print(f"\nSelected arm: {controller.arm_label}", flush=True)
            arm_markers = markers[controller.active_arm]
            if command.mark:
                marker = controller.target_frame_pose()
                arm_markers.append(_copy_pose(marker))
                recorder.add_waypoint(controller, base)
                print(f"\nwaypoint {len(arm_markers)} saved for {controller.arm_label}", flush=True)
            if command.rewind and arm_markers:
                controller.set_target_frame_pose(arm_markers[-1])
                print(f"\nreturning to waypoint {len(arm_markers)}", flush=True)

            controller.update(command, dt)
            _, _, _, _, _ = env.step(controller.action())
            steps += 1

            events = collisions.update(base)
            collision_view.update()
            if collision_policy != "ignore":
                for event in events:
                    recorder.add_collision(event, controller, base)
                    print(
                        f"\n{event.severity} collision: {event.body_a} <-> {event.body_b} "
                        f"force={event.force:.3f}",
                        flush=True,
                    )
                if collision_policy == "stop" and any(event.severity == "high" for event in events):
                    mapper.force_pause()

            now = time.monotonic()
            if now - last_status >= 0.25:
                status = compact_status(controller, events, base)
                print(f"\r{status} {collision_view.status()}   ", end="", flush=True)
                last_status = now
            base.render_human()
            sleep_for = 1.0 / max(1, base.lab_config.fps) - (time.monotonic() - tick_start)
            if sleep_for > 0:
                time.sleep(sleep_for)
    except KeyboardInterrupt:
        stop_reason = "keyboard_interrupt"
    finally:
        collision_view.close()
        source.close()
        recorder.close({
            **_session_metadata(base, task=task, robot=robot, seed=seed),
            "frame": frame,
            "collision_policy": collision_policy,
            "steps": steps,
            "stop_reason": stop_reason,
            "task_state": base.task_state.to_dict(),
            "controller": controller.status_dict(),
        })
        print()
    return {
        **_session_metadata(base, task=task, robot=robot, seed=seed),
        "steps": steps,
        "stop_reason": stop_reason,
        "waypoints": sum(len(items) for items in markers.values()),
        "task_state": base.task_state.to_dict(),
    }
