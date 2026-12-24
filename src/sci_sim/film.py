"""Validate a single 25 mm sample on adjacent benches or independent ManiSkill scenes."""

from __future__ import annotations

import csv
import hashlib
import json
import pickle
import traceback
from copy import deepcopy
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Handoff:
    """Verified pose in the transfer tray. On the integrated line it is read-only evidence."""

    sample_id: str
    position_m: tuple[float, ...]
    quaternion_wxyz: tuple[float, ...]

    @classmethod
    def from_wash(cls, sample_id, state, facts, relative):
        if facts.rack_route:
            from .rack_evidence import verified_wash

            treatment = verified_wash(state, facts)
        else:
            treatment = state.has_basket_returned
        if not (
            state.task == "slide_cleaning"
            and state.success
            and state.has_cleaned
            and treatment
            and facts.substrate_target
            and facts.released
            and facts.stable
            and facts.grippers_clear
        ):
            raise ValueError("Unverified cleaning or glass still in gripper")
        from .substrate_tray import fits_pocket

        if not fits_pocket(relative):
            raise ValueError("Clean glass outside transfer cassette tolerance")
        return cls(sample_id, tuple(map(float, relative.p)), tuple(map(float, relative.q)))


def _play_commands(expert, program):
    """Reissue the four PD setpoints, never the recorded state or success bit.

    The recorded operation and expected carrying arm are used only by the
    reporting and contact checks. Every robot, object and interlock still
    evolves under the usual simulator step, including early termination.
    """
    start = 2 * expert.base.active_index
    for index, command in enumerate(program, 1):
        action = command["action"]
        if set(action) != set(expert.keys) or command["carrying"] not in (None, 0, 1):
            raise ValueError("Incorrect arm set in film commands")
        expert.operation = command["operation"]
        expert.carrying_glass = command["carrying"]
        for i, key in enumerate(expert.keys):
            u = np.asarray(action[key], dtype=np.float32)
            if u.shape != expert.stationary[key].shape or not np.isfinite(u).all():
                raise ValueError(f"Invalid setpoint for {key}")
            if start <= i < start + 2:
                expert.targets[i - start] = u[:-1]
                expert.grippers[i - start] = u[-1]
            else:
                expert.stationary[key] = u
        if index % 500 == 0:
            print(f"replay {expert.base.task_name} step={index} {expert.operation}", flush=True)
        expert.step()
    raise RuntimeError("Recorded commands exhausted before task completion")


def _run_stage(
    task,
    seed,
    record,
    frames,
    stride,
    handoff=None,
    line=None,
    *,
    commands=None,
    playback=None,
    rack_uv=True,
):
    import gymnasium as gym

    from . import env as _env  # noqa: F401 - register the environment
    from .config import OVEN_RACK_TRAVEL, TASK_IDS, SPIN_MAX_STEPS, LabConfig
    from .planning import DualArmExpert, EpisodeComplete
    from .substrate_tray import DEFAULT_SLOT, PITCH_X, PITCH_Y, SIDE, SLOTS, THICKNESS

    if task == "spin_coating" and (not handoff or handoff.sample_id != record["sample_id"]):
        raise ValueError("Missing or mismatched clean glass")
    env = (
        line
        if line is not None
        else gym.make(
            TASK_IDS[task],
            obs_mode="state_dict",
            render_backend="none",
            lab_config=LabConfig(rack_uv=rack_uv, max_steps=SPIN_MAX_STEPS),
            max_episode_steps=SPIN_MAX_STEPS,
        )
    )
    try:
        base = env.unwrapped
        if line is not None and handoff:
            obs = base.begin_coating()
        else:
            options = {"clean_glass": handoff} if handoff else {"stock_slot": record["stock_slot"]}
            obs, _ = env.reset(seed=seed, options=options)
        station, state = base.station, base.task_state
        glass = station.objects["substrate"]
        expert = DualArmExpert(env, obs, seed=seed)
        events = record["events"] = []
        record["layout_m"] = {
            key: station.world(xyz).tolist() for key, xyz in station.layout.items()
        }
        record["origin_m"] = station.origin.tolist()
        record["entity"] = glass.name
        record["entity_id"] = int(glass._bodies[0].entity.per_scene_id)
        record["initial_control_step"] = int(base.elapsed_steps.item())
        record["control_hz"] = base.control_freq
        record["physics_hz"] = round(1 / base.scene.px.timestep)
        if station.rack_uv and task == "spin_coating":
            record["uv_geometry"] = station.asset_metadata["auxiliary_instrument"]
        if station.drying_oven is not None:
            record["oven_geometry"] = {
                "scale": station.drying_oven_metadata["scale"],
                "size_xyz_m": station.drying_oven_metadata["size_xyz_m"],
                "rack_travel_m": OVEN_RACK_TRAVEL,
                "access": "passive hinge and fixed rack",
            }
        handling = record["handling"] = {
            "glass_size_mm": [SIDE * 1000, SIDE * 1000, THICKNESS * 1000],
            "glass_collision_shapes": len(glass._bodies[0].collision_shapes),
            "tray_slots": list(SLOTS),
            "pitch_xy_mm": [PITCH_X * 1000, PITCH_Y * 1000],
            "input_slot": station.stock_slot,
            "output_slot": DEFAULT_SLOT,
            "other_slots": list((station.upstream or station).stock),
            "max_other_xy_mm": 0.0,
            "other_contact": False,
            "top_face_contact": False,
            "grips": {},
        }
        if station.rack_uv:
            from . import rack_evidence

            rack_evidence.setup(station, record)
            record["controllers"] = [
                {
                    "name": key,
                    "body": agent.robot.name,
                    "joints": [joint.name for joint in agent.robot.get_active_joints()],
                    "action": [*agent.arm_joint_names, "gripper_target"],
                }
                for key, agent in base.agent.agents_dict.items()
            ]
        record["input_position_m"] = glass.pose.sp.p.tolist()
        record["input_quaternion_wxyz"] = glass.pose.sp.q.tolist()
        peak_speed = 0.0
        max_follow = 0.0
        min_alignment = 1.0
        following_steps = 0
        phase_key = None

        def capture(_obs=None, action=None, *outcome, final=False):
            nonlocal peak_speed, max_follow, min_alignment, following_steps, phase_key
            f = base.last_facts if expert.steps else None
            if f and f.chuck_motion_valid:
                if state.running or state.has_spun:
                    min_alignment = min(min_alignment, f.chuck_alignment)
                    following_steps += int(f.substrate_following and f.substrate_on_chuck)
                peak_speed = max(peak_speed, f.chuck_speed)
                max_follow = max(max_follow, f.substrate_follow_error)
            operation = getattr(expert, "operation", "ready")
            arm = expert.carrying_glass
            if playback is not None and action is not None:
                requested = playback[expert.steps - 1]["action"]
                if any(
                    not np.array_equal(v, np.asarray(requested[k], dtype=np.float32))
                    for k, v in action.items()
                ):
                    raise RuntimeError("Replay action differs from the baseline")
                record["matched_commands"] = expert.steps
            if commands is not None and action is not None:
                commands.append(
                    {
                        "operation": operation,
                        "carrying": arm,
                        "action": {k: v.tolist() for k, v in action.items()},
                    }
                )
            key = operation, state.phase, state.film_phase, arm
            readings = {}
            if f:
                key += (f.edge_grasp, f.top_face_contact, f.stock_disturbed)
                readings.update(edge_arm=f.edge_arm, edge_force_n=f.edge_force_n, carrying=arm)
                handling["max_other_xy_mm"] = max(
                    handling["max_other_xy_mm"], f.stock_max_xy_m * 1000
                )
                handling["other_contact"] |= f.stock_contact
                handling["top_face_contact"] |= f.top_face_contact
                if arm is not None and not final:
                    pairs = base._edge_contacts.pairs(arm)
                    readings["edges_n"] = pairs
                    pos = glass.pose.sp.p.tolist()
                    entry = handling["grips"].setdefault(
                        operation,
                        {
                            "arm": arm,
                            "first_step": expert.steps,
                            "start_m": pos,
                            "peak_z_m": pos[2],
                            "min_edge_force_n": f.edge_force_n,
                            "carry_steps": 0,
                            "two_edge_steps": 0,
                            "two_edge_substeps": 0,
                        },
                    )
                    entry["last_step"] = expert.steps
                    entry["end_m"] = pos
                    entry["peak_z_m"] = max(entry["peak_z_m"], pos[2])
                    entry["min_edge_force_n"] = min(entry["min_edge_force_n"], f.edge_force_n)
                    entry["carry_steps"] += 1
                    entry["two_edge_substeps"] += sum(min(pair) > 0.02 for pair in pairs)
                    entry["two_edge_steps"] += int(f.edge_grasp and f.edge_arm == arm)
            if station.rack_uv and f:
                key += rack_evidence.capture(base, operation, expert.steps, record, readings)
            if station.drying_oven is not None and f:
                oven = station.drying_oven_state
                readings["oven"] = {
                    "temperature_c": float(f.oven_temperature_c),
                    "setpoint_c": float(oven.setpoint_c),
                    "dwell_s": float(f.oven_dwell),
                    "required_s": float(oven.required_s),
                    "door_rad": float(f.oven_door_angle),
                    "door_contact": bool(f.oven_door_contact),
                    "heating_enabled": bool(f.oven_ready),
                    "supported": bool(f.oven_sample_loaded),
                    "running": bool(f.oven_running),
                    "complete": bool(f.oven_process_complete),
                    "failure": f.oven_failure_reason,
                }
            if f and task == "spin_coating":
                readings["plunger_m"] = float(f.plunger_m)
                key += (
                    f.oven_door_contact,
                    f.plunger_contact,
                    state.plunger_primed,
                    state.immersed_pressed,
                    state.first_stop,
                    state.has_dryer_loaded,
                    state.oven_cycle_seen,
                    state.input_dry,
                    state.dryer_reopened,
                    state.has_dryer_unloaded,
                    f.oven_rack_in,
                    f.oven_grasp_at_shelf,
                    f.oven_sample_loaded,
                    f.oven_door_closed,
                    f.oven_door_open,
                    f.substrate_held,
                )
            if key != phase_key or final:
                # Log the contacts used on this exact control step. Avoid a second
                # measure_facts() that could consume the panel's edge-triggered input.
                flags = (
                    []
                    if not f
                    else [k for k, v in asdict(f).items() if isinstance(v, (bool, np.bool_)) and v]
                )
                events.append(
                    {
                        "step": expert.steps,
                        "operation": operation,
                        "phase": state.phase,
                        "film": state.film_phase,
                        "position_m": glass.pose.sp.p.tolist(),
                        "facts": flags,
                        "dose_count": state.dose_count,
                        **readings,
                    }
                )
            if (
                frames is not None
                and (key != phase_key or final or expert.steps % stride == 0)
                and (not frames or frames[-1]["step"] != expert.steps)
            ):
                transition = {}
                if station.rack_uv and outcome:
                    reward, terminated, truncated, info = outcome
                    transition["outcome"] = {
                        "reward": float(reward.item()),
                        "terminated": bool(terminated.item()),
                        "truncated": bool(truncated.item()),
                        "success": bool(info["success"].item()),
                    }
                frames.append(
                    {
                        **transition,
                        "step": expert.steps,
                        "operation": operation,
                        "phase": state.film_phase,
                        "task_phase": state.phase,
                        **readings,
                        "state": deepcopy(base.get_state_dict()),
                    }
                )
            phase_key = key

        capture()
        expert.record = capture
        try:
            if playback is None:
                expert.run()
            else:
                _play_commands(expert, playback)
        except EpisodeComplete:
            pass
        finally:
            capture(final=True)
            relative = station.fixtures["target_rack"].pose.sp.inv() * glass.pose.sp
            record.update(
                steps=expert.steps,
                final_control_step=int(base.elapsed_steps.item()),
                state=state.to_dict(),
                output_position_m=glass.pose.sp.p.tolist(),
                output_quaternion_wxyz=glass.pose.sp.q.tolist(),
                output_xy_error_mm=float(np.linalg.norm(relative.p[:2]) * 1000),
                peak_chuck_rad_s=peak_speed,
                max_follow_error_m=max_follow,
                min_alignment_cos_half_angle=min_alignment,
                following_steps=following_steps,
            )
        expected = (
            ("load_carrier", "retrieve_carrier")
            if task == "slide_cleaning"
            else (
                *(("load_uv",) if station.rack_uv else ("load_dryer", "unload_dryer")),
                "handover",
                "load_substrate",
                "transfer_to_plate",
                "retrieve_substrate",
            )
        )
        if tuple(handling["grips"]) != expected or any(
            g["two_edge_steps"] != g["carry_steps"]
            or g["two_edge_substeps"] != g["carry_steps"] * base._sim_steps_per_control
            or g["peak_z_m"] - g["start_m"][2] < 0.02
            for g in handling["grips"].values()
        ):
            raise RuntimeError("Missing two-sided glass edge contact during transport")
        if task == "slide_cleaning":
            return Handoff.from_wash(record["sample_id"], state, base.last_facts, relative)
        f = base.last_facts
        if station.rack_uv:
            pretreated = rack_evidence.verified_uv(state, f)
        else:
            pretreated = (
                state.has_dryer_loaded
                and state.oven_cycle_seen
                and state.input_dry
                and state.input_dwell >= station.drying_oven_state.required_s
                and state.dryer_reopened
                and state.has_dryer_unloaded
                and not f.oven_failure_reason
            )
        if not (
            state.success
            and not state.failed
            and pretreated
            and state.has_spun
            and following_steps > 0
            and "vacuum" not in station.chem
            and state.has_spin_reopened
            and state.has_pipette_returned
            and state.film_phase == "annealed"
            and station.coating_visual.phase == "annealed"
            and state.source_doses == state.pipette_doses == 0
            and state.dose_count == 1
            and state.cool_dwell >= state.cool_required
            and f.substrate_target
            and f.face_up
            and f.stable
            and f.released
            and f.grippers_clear
            and f.rotor_stopped
        ):
            raise RuntimeError("Film endpoint not verified")
    finally:
        if line is None:
            env.close()


def make_line(*, render_backend="none", rack_uv=True, batch_size=1, **kwargs):
    """Create two neighbouring tables, four robots and one continuous physics scene."""
    import gymnasium as gym

    from . import env as _env  # noqa: F401
    from .config import SPIN_MAX_STEPS, TASK_IDS, LabConfig

    return gym.make(
        TASK_IDS["slide_cleaning"],
        obs_mode="state_dict",
        render_backend=render_backend,
        lab_config=LabConfig(layout="film_line", rack_uv=rack_uv, max_steps=batch_size * SPIN_MAX_STEPS),
        max_episode_steps=2 * batch_size * SPIN_MAX_STEPS,
        **kwargs,
    )


def run_film(
    seed: int,
    output: Path,
    stride: int = 10,
    trace: bool = True,
    stock_slot: str = "C2",
    *,
    connected: bool = True,
    save_actions: bool = False,
    obstacles: str = "none",
    replay_actions: Path | None = None,
    replay_from_coating: bool = False,
    rack_uv: bool | None = None,
) -> bool:
    """Save failure diagnostics as well as positive results. Never skip a failed stage."""
    from .film_obstacles import PRESETS

    if obstacles not in PRESETS or (obstacles != "none" and not connected):
        raise ValueError("Obstacle presets require a connected film line")
    if (save_actions or replay_actions is not None) and not connected:
        raise ValueError("Recording and replay require a connected film line")
    if replay_from_coating and replay_actions is None:
        raise ValueError("Coating replay requires a full command tape")
    if save_actions and replay_actions is not None:
        raise ValueError("Cannot record and replay together")
    if stride < 1:
        raise ValueError("stride must be positive")
    from .substrate_tray import SLOTS

    if stock_slot not in SLOTS:
        raise ValueError(f"Unknown slot {stock_slot}. Select A1 through E3.")
    output.mkdir(parents=True, exist_ok=True)
    sample_id = f"glass-{seed}"
    report = {
        "seed": seed,
        "sample_id": sample_id,
        "stock_slot": stock_slot,
        "success": False,
        "stages": [],
        "connected": connected,
        "boundary": (
            "One scene, same glass and transfer tray, no reset between benches"
            if connected
            else "Logical cassette handoff between two independent scenes"
        ),
        "material_model": "Fixed-shelf oven, manual piston, one preset dose, preset contact plate. Timed film phases. No plasma, PVD or material measurement.",
    }
    replay = {"seed": seed, "stock_slot": stock_slot, "connected": connected, "stages": []}
    program = {}
    if replay_actions is not None:
        content = replay_actions.read_bytes()
        tape = json.loads(content)
        if tape["seed"] != seed or tape["stock_slot"] != stock_slot:
            raise ValueError("Recorded seed or input slot mismatch")
        program = tape["stages"]
        if set(program) != {"slide_cleaning", "spin_coating"} or not all(
            isinstance(seq, list) and seq for seq in program.values()
        ):
            raise ValueError("Expected both stages of connected film commands")
        report["command_sha256"] = hashlib.sha256(content).hexdigest()
        report["execution"] = "open_loop"
        if replay_from_coating:
            # The ordinary wash must pass its physical checks, without a reset
            # or a pose correction at handoff. Reissue only the second stage.
            program = {"spin_coating": program["spin_coating"]}
            report["execution"] = "open_loop_after_wash"
    elif save_actions or obstacles != "none":
        report["execution"] = "original_planner"
    if replay_actions is not None:
        tape_route = tape.get("route", "legacy")
        if tape_route not in ("rack_uv", "legacy"):
            raise ValueError("Unknown command tape route")
        if rack_uv is not None and rack_uv != (tape_route == "rack_uv"):
            raise ValueError("Requested route differs from command tape")
        rack_uv = tape_route == "rack_uv"
    if rack_uv is None:
        rack_uv = True
    report["route"] = replay["route"] = "rack_uv" if rack_uv else "legacy"
    if rack_uv:
        report["material_model"] = (
            "Vertical glass in free rack; 300 mL DI water as rigid payload; separate coupling bath. "
            "Timed ultrasound, drying, interlocked UV/ozone, spin and thermal film proxies. "
            "No gas, fluid, photochemistry or physical film quality prediction."
        )
    actions = {}
    handoff = line = None
    try:
        if connected:
            line = make_line(rack_uv=rack_uv, film_obstacles=obstacles)
            monitor = line.unwrapped.disturbances
            if monitor is not None:
                def announce(event, tick, item, body, arm):
                    step = (tick - 1) // monitor.ratio + 1
                    print(
                        f"labware {event} item={item} step={step} tick={tick} body={body} arm={arm}",
                        flush=True,
                    )

                monitor.on_event = announce
        for task in ("slide_cleaning", "spin_coating"):
            entry = {
                "task": task,
                "sample_id": sample_id,
                "stock_slot": stock_slot if handoff is None else "C2",
            }
            report["stages"].append(entry)
            frames = [] if trace else None
            replay["stages"].append({"task": task, "frames": frames})
            if save_actions:
                actions[task] = []
            handoff = _run_stage(
                task,
                seed,
                entry,
                frames,
                stride,
                handoff,
                line,
                commands=actions.get(task),
                playback=program.get(task),
                rack_uv=rack_uv,
            )
            if handoff:
                report["handoff"] = asdict(handoff)
            print(task, entry["steps"], entry["state"]["phase"], flush=True)
        if connected:
            wash, coat = report["stages"]
            if (
                wash["final_control_step"] != coat["initial_control_step"]
                or wash["entity_id"] != coat["entity_id"]
                or wash["output_position_m"] != coat["input_position_m"]
                or wash["output_quaternion_wxyz"] != coat["input_quaternion_wxyz"]
            ):
                raise RuntimeError("Discontinuous transfer across the shared tray")
        report["success"] = True
    except Exception:  # noqa: BLE001 - keep diagnostics and return a failing CLI status
        report["error"] = traceback.format_exc()
        print(report["error"], flush=True)
    finally:
        if line is not None:
            monitor = line.unwrapped.disturbances
            if monitor is not None:
                summary = monitor.summary()
                report["obstacles"] = summary
                report["undisturbed_success"] = bool(
                    report["success"] and not summary["contacts"] and not summary["tipped"]
                )
                replay["obstacles"] = obstacles
                with (output / "obstacles.csv").open("w", newline="") as f:
                    writer = csv.writer(f)
                    writer.writerow(
                        ("step", "item", "x_m", "y_m", "z_m", "qw", "qx", "qy", "qz", "tilt_deg")
                    )
                    writer.writerows(monitor.history)
            line.close()
        (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        if save_actions and report["success"]:
            (output / "commands.json").write_text(
                json.dumps(
                    {
                        "seed": seed,
                        "stock_slot": stock_slot,
                        "route": report["route"],
                        "stages": actions,
                    },
                    allow_nan=False,
                    separators=(",", ":"),
                )
            )
        if trace:
            replay["success"] = report["success"]
            with (output / "trace.pkl").open("wb") as file:
                pickle.dump(replay, file, protocol=pickle.HIGHEST_PROTOCOL)
    return report["success"]
