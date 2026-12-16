"""Validate a single 25 mm sample on adjacent benches or independent ManiSkill scenes."""

from __future__ import annotations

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
        if not (
            state.task == "slide_cleaning"
            and state.success
            and state.has_cleaned
            and state.has_basket_returned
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


def _run_stage(task, seed, record, frames, stride, handoff=None, line=None):
    import gymnasium as gym

    from . import env as _env  # noqa: F401 - register the environment
    from .config import OVEN_RACK_TRAVEL, TASK_IDS
    from .planning import DualArmExpert, EpisodeComplete
    from .substrate_tray import DEFAULT_SLOT, PITCH_X, PITCH_Y, SIDE, SLOTS, THICKNESS

    if task == "spin_coating" and (not handoff or handoff.sample_id != record["sample_id"]):
        raise ValueError("Missing or mismatched clean glass")
    env = (
        line
        if line is not None
        else gym.make(TASK_IDS[task], obs_mode="state_dict", render_backend="none")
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
        if task == "spin_coating":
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
        record["input_position_m"] = glass.pose.sp.p.tolist()
        record["input_quaternion_wxyz"] = glass.pose.sp.q.tolist()
        peak_speed = 0.0
        max_follow = 0.0
        min_alignment = 1.0
        following_steps = 0
        phase_key = None

        def capture(*_, final=False):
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
            if task == "spin_coating" and f:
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
                frames.append(
                    {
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
            expert.run()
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
                "load_dryer",
                "unload_dryer",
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
        if not (
            state.success
            and not state.failed
            and state.has_dryer_loaded
            and state.oven_cycle_seen
            and state.input_dry
            and state.input_dwell >= station.drying_oven_state.required_s
            and state.dryer_reopened
            and state.has_dryer_unloaded
            and not f.oven_failure_reason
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


def make_line(*, render_backend="none", **kwargs):
    """Create two neighbouring tables, four robots and one continuous physics scene."""
    import gymnasium as gym

    from . import env as _env  # noqa: F401
    from .config import SPIN_MAX_STEPS, TASK_IDS, LabConfig

    return gym.make(
        TASK_IDS["slide_cleaning"],
        obs_mode="state_dict",
        render_backend=render_backend,
        lab_config=LabConfig(layout="film_line", max_steps=SPIN_MAX_STEPS),
        max_episode_steps=8000 + SPIN_MAX_STEPS,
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
) -> bool:
    """Save failure diagnostics as well as positive results. Never skip a failed stage."""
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
    handoff = line = None
    try:
        if connected:
            line = make_line()
        for task in ("slide_cleaning", "spin_coating"):
            entry = {
                "task": task,
                "sample_id": sample_id,
                "stock_slot": stock_slot if handoff is None else "C2",
            }
            report["stages"].append(entry)
            frames = [] if trace else None
            replay["stages"].append({"task": task, "frames": frames})
            handoff = _run_stage(task, seed, entry, frames, stride, handoff, line)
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
            line.close()
        (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        if trace:
            replay["success"] = report["success"]
            with (output / "trace.pkl").open("wb") as file:
                pickle.dump(replay, file, protocol=pickle.HIGHEST_PROTOCOL)
    return report["success"]
