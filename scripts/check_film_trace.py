"""Audit every step of a locally generated stride-1 film trace.

Only load trusted pickle data. For JSON-only inspection use check_film.py.
"""

import argparse
import json
import math
import pickle
from pathlib import Path

import numpy as np
from check_film import audit, require


def same_boundary_state(after, before):
    """All bodies and joint states, including both inactive arms, must match exactly."""
    return after.keys() == before.keys() and all(
        after[group].keys() == before[group].keys()
        and all(np.array_equal(after[group][k], before[group][k]) for k in after[group])
        for group in after
    )


def transfer_metrics(path, pairs, first):
    """Read orientation from wxyz body poses, independently of the gripper tool."""
    path = path.astype(np.float64)
    q = path[:, 3:7]
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    # Project the upper-face normal onto world Z. Yaw is a rotation in the
    # table plane and must not be interpreted as spilling or flipping a sample.
    up = 1 - 2 * (x * x + y * y)
    require(np.all(up > 0), "carried substrate turned face down")
    tilt = np.degrees(np.arccos(np.clip(up, -1, 1)))
    yaw = np.degrees(np.arctan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z)))
    weakest = int(pairs.min(axis=2).argmin())
    shift, substep = divmod(weakest, pairs.shape[1])
    return {
        "start_control_step": first,
        "end_control_step": first + len(path) - 1,
        "yaw_initial_deg": round(float(yaw[0]), 4),
        "yaw_final_deg": round(float(yaw[-1]), 4),
        "max_tilt_from_horizontal_deg": round(float(tilt.max()), 5),
        "max_tilt_step": first + int(tilt.argmax()),
        "lift_from_start_mm": round(float(path[:, 2].max() - path[0, 2]) * 1000, 3),
        "path_length_mm": round(
            float(np.linalg.norm(np.diff(path[:, :3], axis=0), axis=1).sum()) * 1000, 3
        ),
        "min_force_N": float(pairs.min()),
        "min_force_step": first + shift,
        "min_force_substep": substep + 1,
        "max_force_N": float(pairs.max()),
        "two_sides_samples": pairs.size // 2,
    }


def inspect(report, trace):
    summary = audit(report)
    require(trace["success"] and trace["seed"] == report["seed"], "run identity")
    require(trace["stock_slot"] == report["stock_slot"], "wrong input slot")
    connected = bool(report.get("connected"))
    require(bool(trace.get("connected")) == connected, "different physical layout")
    if connected:
        wash, coat = trace["stages"]
        require(
            same_boundary_state(wash["frames"][-1]["state"], coat["frames"][0]["state"]),
            "actors changed at the handoff",
        )
    motions = {}
    total = 0
    max_step = 0.0
    max_blank = 0.0
    peak_normal_force = 0.0
    min_normal_force = float("inf")
    for st, recorded in zip(report["stages"], trace["stages"], strict=True):
        require(recorded["task"] == st["task"], "phase identity")
        frames = recorded["frames"]
        require([f["step"] for f in frames] == list(range(st["steps"] + 1)), "missing steps")
        actors = frames[0]["state"]["actors"]
        (key,) = [name for name in actors if name.endswith("_substrate")]
        require(key == st.get("entity", key), "different substrate actor")
        glass = np.asarray([f["state"]["actors"][key][0].numpy() for f in frames])
        require(glass.shape[1] == 13 and np.isfinite(glass).all(), "invalid body state")
        require(
            np.allclose(glass[0, :3], st["input_position_m"], atol=1e-7)
            and np.allclose(glass[-1, :3], st["output_position_m"], atol=1e-7),
            "endpoints",
        )
        delta = np.diff(glass[:, :3], axis=0)
        # A discontinuous step is detectable even when its endpoints are legal.
        jump = np.linalg.norm(delta, axis=1)
        max_step = max(max_step, float(jump.max()))
        require(jump.max() < 0.025, "discontinuous glass translation")
        require(np.max(abs(np.linalg.norm(glass[:, 3:7], axis=1) - 1)) < 1e-5, "glass rotation")
        spare_keys = sorted(k for k in actors if "_blank_" in k)
        expected = st["handling"]["other_slots"]
        require(len(spare_keys) == len(expected), "blank count")
        for k in spare_keys:
            pose = np.asarray([f["state"]["actors"][k][0, :7].numpy() for f in frames])
            d = np.linalg.norm(pose[:, :3] - pose[0, :3], axis=1)
            require(
                float(d.max()) <= 0.00025 and np.min(np.abs(pose[:, 3:7] @ pose[0, 3:7])) > 0.9999,
                "disturbed neighbour",
            )
            max_blank = max(max_blank, float(d.max()))
        grips = st["handling"]["grips"]
        carry = np.zeros(len(frames), dtype=bool)
        for op, grip in grips.items():
            begin, end = grip["first_step"], grip["last_step"] + 1
            carry[begin:end] = True
            require(
                np.allclose(glass[begin, :3], grip["start_m"], atol=1e-7)
                and np.allclose(glass[end - 1, :3], grip["end_m"], atol=1e-7)
                and abs(float(glass[begin:end, 2].max()) - grip["peak_z_m"]) < 1e-7,
                f"{op}: different trajectory",
            )
            samples = frames[begin:end]
            require(
                all(
                    f["operation"] == op
                    and f.get("carrying") == f.get("edge_arm") == grip["arm"]
                    and f["edge_force_n"] > 0.02
                    for f in samples
                ),
                f"{op}: unverified grip",
            )
            values = [f["edge_force_n"] for f in samples]
            pairs = np.asarray([f["edges_n"] for f in samples])
            ratio = st["physics_hz"] // st["control_hz"]
            require(
                pairs.shape == (len(samples), ratio, 2)
                and np.isfinite(pairs).all()
                and np.all(pairs > 0.02)
                and np.array_equal(pairs.min(axis=(1, 2)), values),
                f"{op}: broken substep contact or missing finger",
            )
            require(math.isclose(min(values), grip["min_edge_force_n"]), f"{op}: contact load")
            min_normal_force = min(min_normal_force, min(values))
            peak_normal_force = max(peak_normal_force, float(pairs.min(axis=2).max()))
            motions[op] = transfer_metrics(
                glass[begin:end], pairs, st["initial_control_step"] + begin
            )
            total += len(samples)
        require(
            [i for i, f in enumerate(frames) if f.get("carrying") is not None]
            == np.flatnonzero(carry).tolist(),
            "unreported transfer",
        )
        require(all(f["task_phase"] == "complete" for f in frames[-1:]), "incomplete stage")
    require(total == summary["edge_steps"], "contact total")
    return {
        **summary,
        "same_scene": connected,
        "total_control_steps": sum(st["steps"] for st in report["stages"]),
        "transport_actions": len(motions),
        "transfers": motions,
        "max_glass_motion_per_tick_mm": max_step * 1000,
        "max_other_motion_from_start_mm": max_blank * 1000,
        "weaker_edge_load_range_n": [min_normal_force, peak_normal_force],
    }


def export_forces(report, trace, path):
    """One line per transported physics sample, independent of video frame rate."""
    import csv

    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "control_step",
                "substep",
                "time_s",
                "task",
                "operation",
                "local_arm",
                "negative_x_edge_N",
                "positive_x_edge_N",
            )
        )
        start = 0
        for stage in trace["stages"]:
            for frame in stage["frames"]:
                if frame.get("carrying") is None:
                    continue
                step = start + frame["step"]
                for k, (minus, plus) in enumerate(frame["edges_n"], 1):
                    writer.writerow(
                        (
                            step,
                            k,
                            f"{(step - 1) / 20 + k / 240:.8f}",
                            stage["task"],
                            frame["operation"],
                            frame["carrying"],
                            minus,
                            plus,
                        )
                    )
            start += stage["frames"][-1]["step"]


def challenges(report, trace):
    """After a positive audit, check that evidence removed in memory is rejected."""
    from copy import deepcopy

    failures = {}

    def rejected(label, fn, *args):
        try:
            fn(*args)
        except ValueError as exc:
            failures[label] = str(exc)
        else:
            raise AssertionError(f"{label} was accepted")

    require(report["connected"], "challenge suite requires the continuous line")
    for name, stage, key, value in (
        ("extra_collider", 0, "glass_collision_shapes", 3),
        ("disturbed_neighbour", 0, "max_other_xy_mm", 0.3),
        ("contact_with_neighbour", 1, "other_contact", True),
        ("finger_on_upper_face", 1, "top_face_contact", True),
        ("wrong_source_slot", 0, "input_slot", "unassigned"),
    ):
        bad = deepcopy(report)
        bad["stages"][stage]["handling"][key] = value
        rejected(name, audit, bad)
    bad = deepcopy(report)
    bad["stages"][1]["entity_id"] += 1
    rejected("different_glass", audit, bad)
    for name, key, value in (
        ("wrong_arm", "arm", 1),
        ("pickup_away_from_shelf", "start_m", [0.05, 0.1, 0.8]),
        ("no_lift", "peak_z_m", 0.0),
        ("unaccounted_substep", "two_edge_substeps", 0),
    ):
        bad = deepcopy(report)
        bad["stages"][1]["handling"]["grips"]["unload_dryer"][key] = value
        rejected(name, audit, bad)
    for flag in (
        "button_contact",
        "oven_door_contact",
        "oven_grasp_at_shelf",
        "plunger_contact",
        "substrate_following",
        "on_anneal_plate",
        "rotor_stopped",
    ):
        bad = deepcopy(report)
        for st in bad["stages"]:
            for e in st["events"]:
                if flag in e["facts"]:
                    e["facts"].remove(flag)
        rejected("no_" + flag, audit, bad)
    bad = deepcopy(report)
    bad["stages"][1]["state"]["cool_dwell"] = 0.0
    rejected("no_cooling", audit, bad)

    # Replace only the affected trace frame, without touching the input data.
    def altered(j, i):
        stages = [{**st, "frames": st["frames"].copy()} for st in trace["stages"]]
        frame = deepcopy(stages[j]["frames"][i])
        stages[j]["frames"][i] = frame
        return {**trace, "stages": stages}, frame

    i = report["stages"][0]["handling"]["grips"]["load_carrier"]["first_step"] + 3
    bad, frame = altered(0, i)
    frame["edges_n"][5] = (frame["edges_n"][5][0], 0.0)
    rejected("one_finger_missing_for_1_over_240_s", inspect, report, bad)
    bad, frame = altered(0, i)
    frame["state"]["actors"][report["stages"][0]["entity"]][0, 0] += 0.05
    rejected("glass_teleport", inspect, report, bad)
    wet = report["stages"][1]["handling"]["grips"]["transfer_to_plate"]
    bad, frame = altered(1, (wet["first_step"] + wet["last_step"]) // 2)
    pose = frame["state"]["actors"][report["stages"][1]["entity"]]
    pose[0, 3:7] = 0
    pose[0, 4] = 1  # Normalised 180-degree X rotation, translation untouched.
    rejected("wet_film_upside_down", inspect, report, bad)
    bad, frame = altered(0, i)
    other = next(key for key in frame["state"]["actors"] if "_blank_" in key)
    frame["state"]["actors"][other][0, 1] += 0.001
    rejected("neighbour_motion_in_trace", inspect, report, bad)
    bad, frame = altered(1, 0)
    joints = frame["state"]["articulations"]
    robot = max(joints.values(), key=lambda v: v.numel())
    robot[0, 13] += 0.01
    rejected("joint_reset_at_boundary", inspect, report, bad)
    bad, _ = altered(0, i)
    bad["stages"][0]["frames"].pop(i)
    rejected("missing_step", inspect, report, bad)
    return {"rejected": len(failures), "cases": failures}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, help="Own local film output with report.json and trace.pkl")
    p.add_argument(
        "--csv",
        action="store_true",
        help="Write edges.csv and per-transfer pose statistics in transfers.json",
    )
    p.add_argument("--challenges", action="store_true", help="Check corrupted data in memory")
    opts = p.parse_args()
    report = json.loads((opts.folder / "report.json").read_text())
    with (opts.folder / "trace.pkl").open("rb") as file:
        trace = pickle.load(file)
    result = inspect(report, trace)
    if opts.csv:
        export_forces(report, trace, opts.folder / "edges.csv")
        payload = {
            "scope": (
                "While carrying, body poses at 20 Hz and paired forces at 240 Hz. "
                "Yaw about world Z. Tilt is the angle between the upper surface normal "
                "and world +Z. Values are simulated, not hardware specifications."
            ),
            "slot": report["stock_slot"],
            "transfers": result["transfers"],
        }
        (opts.folder / "transfers.json").write_text(
            json.dumps(payload, indent=2, allow_nan=False) + "\n"
        )
    if opts.challenges:
        result["negative_controls"] = challenges(report, trace)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
